"""CSV and JSON exports that honour the dashboard's active filters."""

from __future__ import annotations

import csv
import io
import json
import sqlite3

from . import metrics

EVENT_FIELDS = ("event_id", "run_id", "event_type", "t", "created_at", "robot_id", "task_id", "task_type",
                "order_id", "sku_id", "location_id", "aisle_id", "grasp_type", "pick_id", "attempt_id", "attempt_no",
                "outcome", "failure_reason", "state", "value", "map_version")


def real_time_factor(conn: sqlite3.Connection, run_id: str) -> float | None:
    """Simulated seconds per wall-clock second over the run so far."""
    row = conn.execute(
        "SELECT r.started_t, r.started_at, MAX(e.t) AS last_t, MAX(e.created_at) AS last_at FROM runs r "
        "LEFT JOIN telemetry_events e ON e.run_id = r.run_id WHERE r.run_id = ? GROUP BY r.run_id", (run_id,)).fetchone()
    if not row or row["last_t"] is None or row["started_t"] is None:
        return None
    wall = conn.execute("SELECT (julianday(?) - julianday(?)) * 86400.0", (row["last_at"], row["started_at"])).fetchone()[0]
    if not wall or wall <= 0:
        return None
    return round((row["last_t"] - row["started_t"]) / wall, 4)


def metric_rows(conn: sqlite3.Connection, filters: metrics.Filters, **fleet_kwargs) -> list[dict]:
    """Flatten the dashboard metrics into (section, key, field, value) rows."""
    rows: list[dict] = []

    def add(section, key, field, value):
        rows.append({"section": section, "key": key, "field": field, "value": value})

    ful = metrics.fulfillment(conn, filters)
    for group in ("pick_to_ready", "pick_to_ready_partial_orders", "created_to_ready"):
        for field, value in ful[group].items():
            add("fulfillment", group, field, value)
    add("fulfillment", "orders", "failed", ful["failed_orders"])
    add("fulfillment", "orders", "cancelled_excluded", ful["cancelled_orders_excluded"])
    thr = metrics.throughput(conn, filters)
    add("throughput", "fulfilled", "per_hour", thr["fulfilled_per_hour"])
    add("throughput", "handed_over", "per_hour", thr.get("handed_over_per_hour"))
    for entry in metrics.grasp_success(conn, filters)["by_sku_tool"]:
        key = f"{entry['sku_id']}|{entry['grasp_type']}"
        for field in ("attempts", "success", "failure", "unknown", "success_rate", "first_attempt_success_rate",
                      "eventual_success_rate"):
            add("grasp", key, field, entry[field])
    for robot in metrics.fleet(conn, filters, **fleet_kwargs)["robots"]:
        for field, value in robot.get("utilization_s", {}).items():
            add("utilization_s", robot["robot_id"], field, value)
        for field in ("travel_distance_m", "aisle_wait_s", "battery_consumed_pct", "tasks_completed"):
            add("robot", robot["robot_id"], field, robot.get(field))
    for aisle in metrics.aisles(conn, filters):
        for field in ("entries", "denials", "waits", "wait_s"):
            add("aisle", aisle["aisle_id"], field, aisle[field])
    inv = metrics.inventory(conn, filters)
    for stockout in inv["stockouts"]:
        add("stockout", stockout["sku_id"], "duration_s", stockout["duration_s"])
        add("stockout", stockout["sku_id"], "events", stockout["events"])
    for field, value in inv["replenishment"]["latency"].items():
        add("replenishment", "latency", field, value)
    add("replenishment", "tasks", "created", inv["replenishment"]["created"])
    add("replenishment", "tasks", "completed", inv["replenishment"]["completed"])
    add("simulation", "run", "real_time_factor", real_time_factor(conn, filters.run_id))
    return rows


def events(conn: sqlite3.Connection, filters: metrics.Filters, *, limit: int = 100000) -> list[dict]:
    where, args = filters.where()
    return [dict(row) for row in conn.execute(
        f"SELECT {', '.join(EVENT_FIELDS)} FROM telemetry_events WHERE {where} ORDER BY t, rowid LIMIT ?",
        (*args, limit))]


def export(conn: sqlite3.Connection, filters: metrics.Filters, *, fmt: str, dataset: str = "metrics",
           **fleet_kwargs) -> tuple[str, str]:
    """Return (media type, body) for the requested format and dataset."""
    if fmt not in ("csv", "json"):
        raise ValueError("format must be csv or json")
    if dataset not in ("metrics", "events"):
        raise ValueError("dataset must be metrics or events")
    data = metric_rows(conn, filters, **fleet_kwargs) if dataset == "metrics" else events(conn, filters)
    if fmt == "json":
        return "application/json", json.dumps({"filters": filters.as_dict(), "dataset": dataset, "rows": data},
                                              indent=2, default=str)
    buffer = io.StringIO()
    fields = ("section", "key", "field", "value") if dataset == "metrics" else EVENT_FIELDS
    writer = csv.DictWriter(buffer, fieldnames=fields)
    writer.writeheader()
    writer.writerows(data)
    header = "# filters: " + json.dumps(filters.as_dict(), sort_keys=True) + "\n"
    return "text/csv", header + buffer.getvalue()
