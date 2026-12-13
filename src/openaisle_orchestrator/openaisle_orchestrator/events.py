"""Telemetry events and run bookkeeping.

Domain code calls :meth:`EventSink.emit` while it works; events are buffered
in memory and written in one batch by :meth:`EventSink.flush`, outside the
control transaction, so analytics never blocks robot control. Event IDs are
stable (callers may pass one) and inserts ignore duplicates, so replaying an
event is harmless.
"""

from __future__ import annotations

import sqlite3
import threading
import uuid

from .database import dumps, transaction, utc_now

EVENT_COLUMNS = ("event_id", "run_id", "event_type", "t", "created_at", "robot_id", "task_id", "task_type",
                 "order_id", "sku_id", "location_id", "aisle_id", "grasp_type", "pick_id", "attempt_id",
                 "attempt_no", "outcome", "failure_reason", "state", "value", "map_version", "payload_json")


def new_id(prefix: str) -> str:
    return f"{prefix}-{uuid.uuid4().hex[:16]}"


class EventSink:
    def __init__(self, conn: sqlite3.Connection, run_id: str | None = None):
        self.conn = conn
        self.run_id = run_id
        self.map_version: str | None = None
        self._buffer: list[tuple] = []
        self._lock = threading.Lock()

    def emit(self, event_type: str, t: float, *, event_id: str | None = None, payload: dict | None = None,
             **fields) -> str:
        unknown = set(fields) - set(EVENT_COLUMNS)
        if unknown:
            raise ValueError(f"unknown telemetry fields: {sorted(unknown)}")
        event_id = event_id or new_id("ev")
        row = {"event_id": event_id, "run_id": fields.pop("run_id", None) or self.run_id or "unassigned",
               "event_type": event_type, "t": float(t), "created_at": utc_now(),
               "map_version": fields.pop("map_version", None) or self.map_version,
               "payload_json": dumps(payload) if payload else None, **fields}
        with self._lock:
            self._buffer.append(tuple(row.get(column) for column in EVENT_COLUMNS))
        return event_id

    def pending(self) -> int:
        return len(self._buffer)

    def flush(self) -> int:
        with self._lock:
            rows, self._buffer = self._buffer, []
        if not rows:
            return 0
        placeholders = ", ".join("?" for _ in EVENT_COLUMNS)
        with transaction(self.conn):
            self.conn.executemany(
                f"INSERT OR IGNORE INTO telemetry_events ({', '.join(EVENT_COLUMNS)}) VALUES ({placeholders})", rows)
        return len(rows)


def start_run(conn: sqlite3.Connection, *, clock_source: str, t: float, note: str | None = None) -> str:
    """Begin a new analytics run (a fresh clock epoch) and make it current."""
    store = conn.execute("SELECT store_id, profile, config_sha256 FROM stores").fetchone()
    if store is None:
        raise RuntimeError("database has no store; seed it first")
    with transaction(conn):
        epoch = conn.execute("SELECT COUNT(*) FROM runs").fetchone()[0]
        run_id = f"run-{utc_now()[:19].replace(':', '').replace('-', '')}-{uuid.uuid4().hex[:6]}"
        previous = conn.execute("SELECT current_run_id FROM system_state WHERE id = 1").fetchone()
        if previous and previous[0]:
            conn.execute("UPDATE runs SET ended_at = ? WHERE run_id = ? AND ended_at IS NULL", (utc_now(), previous[0]))
        conn.execute("INSERT INTO runs (run_id, store_id, config_sha256, profile, clock_source, clock_epoch, "
                     "started_t, started_at, note) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)",
                     (run_id, store["store_id"], store["config_sha256"], store["profile"], clock_source, epoch, t,
                      utc_now(), note))
        conn.execute("UPDATE system_state SET current_run_id = ?, clock_source = ?, clock_t = ? WHERE id = 1",
                     (run_id, clock_source, t))
    return run_id


def current_run(conn: sqlite3.Connection) -> str | None:
    row = conn.execute("SELECT current_run_id FROM system_state WHERE id = 1").fetchone()
    return row[0] if row else None
