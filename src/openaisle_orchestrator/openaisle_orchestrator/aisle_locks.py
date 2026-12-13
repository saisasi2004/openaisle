"""Single-lane aisle reservations.

Rules (specification sections 5.2 and 16.5):

* Acquisition is atomic (``BEGIN IMMEDIATE``) and records owner, token and
  lease expiry on the run clock.
* The owner renews the lease while it occupies the aisle and releases it on
  exit; renewal and release require the owner's token.
* A lease that expires is **not** freed. It becomes
  ``EXPIRED_PENDING_CLEARANCE`` because a disconnected robot may still be in
  the aisle. Only clearance verification frees it: the owner reconnecting
  with a fresh localised pose outside the aisle polygon, or an authorised
  operator confirming the aisle is clear. The owner itself may reclaim it.
* Operators may grant an emergency ``OVERRIDE`` to a specific robot; every
  manual action is audited.
"""

from __future__ import annotations

import json
import secrets
import sqlite3

from .database import audit, raise_alert, transaction, utc_now
from .events import EventSink


def point_in_polygon(x: float, y: float, polygon: list[list[float]]) -> bool:
    inside = False
    for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


class AisleLockManager:
    def __init__(self, conn: sqlite3.Connection, events: EventSink | None = None, *, lease_s: float = 20.0,
                 pose_fresh_s: float = 2.0):
        self.conn = conn
        self.events = events
        self.lease_s = lease_s
        self.pose_fresh_s = pose_fresh_s
        self._polygons: dict[str, list] | None = None

    @property
    def polygons(self) -> dict[str, list]:
        if self._polygons is None:
            self._polygons = {row["aisle_id"]: json.loads(row["polygon_json"])
                              for row in self.conn.execute("SELECT aisle_id, polygon_json FROM aisles")}
        return self._polygons

    def lockable(self, aisle_id: str) -> bool:
        row = self.conn.execute("SELECT lockable FROM aisles WHERE aisle_id = ?", (aisle_id,)).fetchone()
        return bool(row and row["lockable"])

    def aisle_at(self, x: float, y: float) -> str | None:
        for aisle_id, polygon in self.polygons.items():
            if point_in_polygon(x, y, polygon):
                return aisle_id
        return None

    def _log(self, aisle_id: str, robot_id: str | None, event: str, t: float | None, detail: str = "") -> None:
        self.conn.execute("INSERT INTO aisle_lock_events (aisle_id, robot_id, event, t, created_at, detail) "
                          "VALUES (?, ?, ?, ?, ?, ?)", (aisle_id, robot_id, event, t, utc_now(), detail))
        if self.events is not None and t is not None:
            self.events.emit(f"AISLE_{event}", t, aisle_id=aisle_id, robot_id=robot_id, state=event,
                             payload={"detail": detail} if detail else None)

    def acquire(self, aisle_id: str, robot_id: str, t: float, *, retry: bool = False) -> dict:
        """Try to reserve ``aisle_id`` for ``robot_id``. Never blocks.

        ``retry`` marks a repeat request from a robot already waiting, so the
        request/deny pair is logged once per wait rather than on every poll.
        """
        with transaction(self.conn):
            if not retry:
                self._log(aisle_id, robot_id, "REQUEST", t)
            row = self.conn.execute("SELECT * FROM aisle_locks WHERE aisle_id = ?", (aisle_id,)).fetchone()
            if row is None:
                token = secrets.token_hex(8)
                self.conn.execute(
                    "INSERT INTO aisle_locks (aisle_id, state, locked_by_robot_id, lock_token, locked_t, renewed_t, "
                    "lease_expires_t, locked_at) VALUES (?, 'HELD', ?, ?, ?, ?, ?, ?)",
                    (aisle_id, robot_id, token, t, t, t + self.lease_s, utc_now()))
                self._log(aisle_id, robot_id, "ACQUIRE", t)
                return {"granted": True, "token": token, "lease_expires_t": t + self.lease_s, "reason": "acquired"}
            owner = row["locked_by_robot_id"]
            if owner == robot_id:
                state = "OVERRIDE" if row["state"] == "OVERRIDE" else "HELD"
                self.conn.execute("UPDATE aisle_locks SET state = ?, renewed_t = ?, lease_expires_t = ? "
                                  "WHERE aisle_id = ?", (state, t, t + self.lease_s, aisle_id))
                event = "REINSTATE" if row["state"] == "EXPIRED_PENDING_CLEARANCE" else "RENEW"
                self._log(aisle_id, robot_id, event, t)
                return {"granted": True, "token": row["lock_token"], "lease_expires_t": t + self.lease_s,
                        "reason": "reinstated" if event == "REINSTATE" else "already held"}
            if row["state"] in ("HELD", "OVERRIDE") and row["lease_expires_t"] < t:
                self._expire(row, t)
                row = self.conn.execute("SELECT * FROM aisle_locks WHERE aisle_id = ?", (aisle_id,)).fetchone()
            if row["state"] == "EXPIRED_PENDING_CLEARANCE":
                reason = f"lease held by {owner} expired; waiting for clearance verification"
            else:
                reason = f"occupied by {owner}"
            if not retry:
                self._log(aisle_id, robot_id, "DENY", t, reason)
            return {"granted": False, "token": None, "reason": reason, "owner": owner, "state": row["state"]}

    def renew(self, aisle_id: str, robot_id: str, token: str, t: float) -> bool:
        with transaction(self.conn):
            cursor = self.conn.execute(
                "UPDATE aisle_locks SET renewed_t = ?, lease_expires_t = ? WHERE aisle_id = ? AND "
                "locked_by_robot_id = ? AND lock_token = ? AND state IN ('HELD', 'OVERRIDE')",
                (t, t + self.lease_s, aisle_id, robot_id, token))
            return cursor.rowcount == 1

    def release(self, aisle_id: str, robot_id: str, token: str | None, t: float) -> bool:
        with transaction(self.conn):
            cursor = self.conn.execute(
                "DELETE FROM aisle_locks WHERE aisle_id = ? AND locked_by_robot_id = ? AND "
                "(lock_token = ? OR ? IS NULL)", (aisle_id, robot_id, token, token))
            if cursor.rowcount:
                self._log(aisle_id, robot_id, "RELEASE", t)
            return cursor.rowcount == 1

    def _expire(self, row: sqlite3.Row, t: float) -> None:
        self.conn.execute("UPDATE aisle_locks SET state = 'EXPIRED_PENDING_CLEARANCE' WHERE aisle_id = ?",
                          (row["aisle_id"],))
        self._log(row["aisle_id"], row["locked_by_robot_id"], "EXPIRE", t)
        raise_alert(self.conn, "WARNING", "aisle_lock",
                    f"Lease on {row['aisle_id']} held by {row['locked_by_robot_id']} expired; the aisle stays "
                    "reserved until clearance is verified", robot_id=row["locked_by_robot_id"], t=t,
                    dedupe_key=f"lease-expired-{row['aisle_id']}")

    def expire_stale(self, t: float) -> list[str]:
        with transaction(self.conn):
            rows = self.conn.execute("SELECT * FROM aisle_locks WHERE state IN ('HELD', 'OVERRIDE') AND "
                                     "lease_expires_t < ?", (t,)).fetchall()
            for row in rows:
                self._expire(row, t)
        return [row["aisle_id"] for row in rows]

    def verify_clearance_from_pose(self, robot_id: str, x: float, y: float, pose_t: float, localized: bool,
                                   t: float) -> list[str]:
        """Clear expired leases of ``robot_id`` when it reports a fresh pose outside them."""
        if not localized or t - pose_t > self.pose_fresh_s:
            return []
        cleared = []
        with transaction(self.conn):
            rows = self.conn.execute("SELECT * FROM aisle_locks WHERE locked_by_robot_id = ? AND "
                                     "state = 'EXPIRED_PENDING_CLEARANCE'", (robot_id,)).fetchall()
            for row in rows:
                if not point_in_polygon(x, y, self.polygons[row["aisle_id"]]):
                    self.conn.execute("DELETE FROM aisle_locks WHERE aisle_id = ?", (row["aisle_id"],))
                    self._log(row["aisle_id"], robot_id, "CLEAR", t, f"owner localised outside at ({x:.2f}, {y:.2f})")
                    cleared.append(row["aisle_id"])
        return cleared

    def reconcile_owner(self, robot_id: str, x: float, y: float, pose_t: float, localized: bool,
                        t: float) -> dict[str, str | None]:
        """Settle expired leases of a robot that is reporting again.

        Returns {aisle: token} for leases reinstated because the robot is
        inside the aisle, and {aisle: None} for leases cleared because it is
        outside. Stale or unlocalised poses settle nothing.
        """
        if not localized or t - pose_t > self.pose_fresh_s:
            return {}
        settled: dict[str, str | None] = {}
        rows = self.conn.execute("SELECT aisle_id FROM aisle_locks WHERE locked_by_robot_id = ? AND "
                                 "state = 'EXPIRED_PENDING_CLEARANCE'", (robot_id,)).fetchall()
        for row in rows:
            aisle = row["aisle_id"]
            if point_in_polygon(x, y, self.polygons[aisle]):
                settled[aisle] = self.acquire(aisle, robot_id, t)["token"]
            else:
                settled.update(dict.fromkeys(self.verify_clearance_from_pose(robot_id, x, y, pose_t, localized, t)))
        return settled

    def operator_clear(self, aisle_id: str, operator: str, note: str, t: float | None = None) -> bool:
        if not note.strip():
            raise ValueError("a clearance note describing how the aisle was verified is required")
        with transaction(self.conn):
            row = self.conn.execute("SELECT * FROM aisle_locks WHERE aisle_id = ?", (aisle_id,)).fetchone()
            if row is None:
                return False
            self.conn.execute("DELETE FROM aisle_locks WHERE aisle_id = ?", (aisle_id,))
            self._log(aisle_id, row["locked_by_robot_id"], "CLEAR", t, f"operator {operator}: {note}")
            audit(self.conn, operator, "aisle_clearance", aisle_id, {"previous_owner": row["locked_by_robot_id"],
                                                                     "state": row["state"], "note": note})
        return True

    def override(self, aisle_id: str, robot_id: str, operator: str, note: str, t: float) -> dict:
        """Emergency access: grant the aisle to ``robot_id`` regardless of the current holder."""
        if not note.strip():
            raise ValueError("an override reason is required")
        with transaction(self.conn):
            previous = self.conn.execute("SELECT * FROM aisle_locks WHERE aisle_id = ?", (aisle_id,)).fetchone()
            token = secrets.token_hex(8)
            self.conn.execute("DELETE FROM aisle_locks WHERE aisle_id = ?", (aisle_id,))
            self.conn.execute(
                "INSERT INTO aisle_locks (aisle_id, state, locked_by_robot_id, lock_token, locked_t, renewed_t, "
                "lease_expires_t, locked_at, override_by, note) VALUES (?, 'OVERRIDE', ?, ?, ?, ?, ?, ?, ?, ?)",
                (aisle_id, robot_id, token, t, t, t + self.lease_s, utc_now(), operator, note))
            self._log(aisle_id, robot_id, "OVERRIDE", t, f"operator {operator}: {note}")
            audit(self.conn, operator, "aisle_override", aisle_id,
                  {"robot_id": robot_id, "previous": dict(previous) if previous else None, "note": note})
        return {"granted": True, "token": token}

    def held_by(self, robot_id: str) -> list[sqlite3.Row]:
        return self.conn.execute("SELECT * FROM aisle_locks WHERE locked_by_robot_id = ?", (robot_id,)).fetchall()

    def snapshot(self) -> list[dict]:
        rows = self.conn.execute(
            "SELECT a.aisle_id, a.kind, a.single_lane, a.lockable, l.state, l.locked_by_robot_id, l.lease_expires_t, "
            "l.locked_at, l.override_by FROM aisles a LEFT JOIN aisle_locks l ON l.aisle_id = a.aisle_id "
            "ORDER BY a.aisle_id")
        return [dict(row) for row in rows]
