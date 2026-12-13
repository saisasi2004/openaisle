"""Store analytics computed from recorded telemetry (specification 18.1).

All metrics read ``telemetry_events`` and ``pose_samples`` for one run, on
that run's clock. Nothing is estimated or filled in: empty inputs give empty
results, rates with no attempts are ``None`` (shown as N/A), and time that
no robot state covers is reported as ``unknown``.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
from math import ceil, hypot
import sqlite3
from statistics import mean, median

STATE_CATEGORIES = {
    "PICKING": "picking", "PLACING": "picking", "NAVIGATING": "navigation", "DELIVERING": "navigation",
    "RESTOCKING": "restocking", "AUDITING": "auditing", "WAITING": "waiting", "IDLE": "idle",
    "CHARGING": "charging", "DOCKING": "charging", "OFFLINE": "offline", "MAPPING": "mapping",
    "FAULT": "fault", "ESTOPPED": "fault",
}
UTILIZATION_KEYS = ("picking", "navigation", "restocking", "auditing", "waiting", "idle", "charging", "mapping",
                    "fault", "offline", "unknown")


@dataclass
class Filters:
    run_id: str | None = None
    t_from: float | None = None
    t_to: float | None = None
    robot_id: str | None = None
    sku_id: str | None = None
    aisle_id: str | None = None
    grasp_type: str | None = None
    task_type: str | None = None
    applied: list[str] = field(default_factory=list)

    def resolve(self, conn: sqlite3.Connection) -> "Filters":
        if self.run_id is None:
            row = conn.execute("SELECT current_run_id FROM system_state WHERE id = 1").fetchone()
            self.run_id = row[0] if row else None
        self.applied = [name for name in ("run_id", "t_from", "t_to", "robot_id", "sku_id", "aisle_id", "grasp_type",
                                          "task_type") if getattr(self, name) is not None]
        return self

    def as_dict(self) -> dict:
        data = asdict(self)
        data.pop("applied")
        return {key: value for key, value in data.items() if value is not None}

    def where(self, *, columns: tuple[str, ...] = ("robot_id", "sku_id", "aisle_id", "grasp_type", "task_type"),
              prefix: str = "") -> tuple[str, list]:
        clauses = [f"{prefix}run_id = ?"]
        args: list = [self.run_id]
        if self.t_from is not None:
            clauses.append(f"{prefix}t >= ?")
            args.append(self.t_from)
        if self.t_to is not None:
            clauses.append(f"{prefix}t <= ?")
            args.append(self.t_to)
        for column in columns:
            value = getattr(self, column)
            if value is not None:
                clauses.append(f"{prefix}{column} = ?")
                args.append(value)
        return " AND ".join(clauses), args


def percentile(values: list[float], q: float) -> float | None:
    """Nearest-rank percentile (q in 0..100)."""
    if not values:
        return None
    ordered = sorted(values)
    rank = max(1, ceil(q / 100 * len(ordered)))
    return ordered[rank - 1]


def summary_stats(values: list[float]) -> dict:
    if not values:
        return {"count": 0, "mean_s": None, "median_s": None, "p95_s": None}
    return {"count": len(values), "mean_s": round(mean(values), 3), "median_s": round(median(values), 3),
            "p95_s": round(percentile(values, 95), 3)}


def rate(numerator: int, denominator: int) -> float | None:
    return None if denominator == 0 else round(numerator / denominator, 4)


def _events(conn: sqlite3.Connection, event_type: str, filters: Filters, columns=("robot_id", "sku_id", "aisle_id",
                                                                                   "grasp_type", "task_type")):
    where, args = filters.where(columns=columns)
    return conn.execute(f"SELECT * FROM telemetry_events WHERE event_type = ? AND {where} ORDER BY t, rowid",
                        (event_type, *args)).fetchall()


def window(conn: sqlite3.Connection, filters: Filters) -> tuple[float | None, float | None]:
    """Analysis window on the run clock: the filter bounds or the run's recorded span."""
    row = conn.execute("SELECT MIN(t), MAX(t) FROM telemetry_events WHERE run_id = ?", (filters.run_id,)).fetchone()
    run = conn.execute("SELECT started_t FROM runs WHERE run_id = ?", (filters.run_id,)).fetchone()
    start = filters.t_from if filters.t_from is not None else (run["started_t"] if run and run["started_t"] is not None
                                                               else row[0])
    end = filters.t_to if filters.t_to is not None else row[1]
    return start, end


def fulfillment(conn: sqlite3.Connection, filters: Filters) -> dict:
    """Pick-and-deliver durations and order outcomes."""
    rows = _events(conn, "ORDER_STATE", filters, columns=())
    orders: dict[int, dict] = {}
    for row in rows:
        record = orders.setdefault(row["order_id"], {})
        record.setdefault(row["state"], row["t"])
    if filters.sku_id or filters.robot_id:
        keep = _orders_matching(conn, filters)
        orders = {order_id: record for order_id, record in orders.items() if order_id in keep}
    partial_ids = {row[0] for row in conn.execute("SELECT order_id FROM orders WHERE partial = 1")}
    full, partial, created_to_ready = [], [], []
    failed = cancelled = 0
    for order_id, states in orders.items():
        if "CANCELLED" in states:
            cancelled += 1
            continue
        if "FAILED" in states and "READY_AT_COUNTER" not in states:
            failed += 1
            continue
        if "PICKING" in states and "READY_AT_COUNTER" in states:
            duration = states["READY_AT_COUNTER"] - states["PICKING"]
            (partial if order_id in partial_ids else full).append(duration)
            if "PENDING" in states:
                created_to_ready.append(states["READY_AT_COUNTER"] - states["PENDING"])
    return {
        "definition": "fulfillment start (first pick) to ready at the counter, complete orders only",
        "pick_to_ready": summary_stats(full),
        "pick_to_ready_partial_orders": summary_stats(partial),
        "created_to_ready": summary_stats(created_to_ready),
        "orders_seen": len(orders),
        "failed_orders": failed,
        "cancelled_orders_excluded": cancelled,
    }


def _orders_matching(conn: sqlite3.Connection, filters: Filters) -> set[int]:
    query = "SELECT DISTINCT o.order_id FROM orders o JOIN order_items i ON i.order_id = o.order_id WHERE 1 = 1"
    args = []
    if filters.sku_id:
        query += " AND i.sku_id = ?"
        args.append(filters.sku_id)
    if filters.robot_id:
        query += " AND o.assigned_robot_id = ?"
        args.append(filters.robot_id)
    return {row[0] for row in conn.execute(query, args)}


def throughput(conn: sqlite3.Connection, filters: Filters, bucket_s: float = 3600.0) -> dict:
    """Orders reaching the counter (fulfilled) and handed over, per bucket."""
    start, end = window(conn, filters)
    series = {"fulfilled": [], "handed_over": []}
    if start is None or end is None:
        return {"bucket_s": bucket_s, "series": series, "fulfilled_per_hour": None, "window_s": 0}
    buckets = max(1, ceil((end - start) / bucket_s)) if end > start else 1
    counts = {"READY_AT_COUNTER": [0] * buckets, "COMPLETED": [0] * buckets}
    keep = _orders_matching(conn, filters) if (filters.sku_id or filters.robot_id) else None
    for row in _events(conn, "ORDER_STATE", filters, columns=()):
        if row["state"] in counts and (keep is None or row["order_id"] in keep):
            index = min(buckets - 1, int((row["t"] - start) // bucket_s))
            counts[row["state"]][index] += 1
    for name, state in (("fulfilled", "READY_AT_COUNTER"), ("handed_over", "COMPLETED")):
        series[name] = [{"t_start": start + i * bucket_s, "count": count} for i, count in enumerate(counts[state])]
    span = end - start
    return {"bucket_s": bucket_s, "window_s": span, "series": series,
            "fulfilled_per_hour": round(sum(counts["READY_AT_COUNTER"]) * 3600.0 / span, 4) if span > 0 else None,
            "handed_over_per_hour": round(sum(counts["COMPLETED"]) * 3600.0 / span, 4) if span > 0 else None}


def grasp_success(conn: sqlite3.Connection, filters: Filters) -> dict:
    """Verified grasp success per SKU and tool; N/A when there were no attempts."""
    rows = _events(conn, "GRASP_ATTEMPT", filters, columns=("robot_id", "sku_id", "grasp_type", "task_type"))
    table: dict[tuple[str, str], dict] = {}
    products = conn.execute("SELECT sku_id, name, compatible_tools_json, grasp_type FROM products").fetchall()
    for product in products:
        if filters.sku_id and product["sku_id"] != filters.sku_id:
            continue
        for tool in json.loads(product["compatible_tools_json"]):
            if filters.grasp_type and tool != filters.grasp_type:
                continue
            table[(product["sku_id"], tool)] = {"sku_id": product["sku_id"], "name": product["name"], "grasp_type": tool,
                                                "default_tool": tool == product["grasp_type"], "success": 0,
                                                "failure": 0, "unknown": 0, "_picks": {}}
    for row in rows:
        key = (row["sku_id"], row["grasp_type"])
        entry = table.setdefault(key, {"sku_id": row["sku_id"], "name": row["sku_id"], "grasp_type": row["grasp_type"],
                                       "default_tool": False, "success": 0, "failure": 0, "unknown": 0, "_picks": {}})
        outcome = row["outcome"] if row["outcome"] in ("SUCCESS", "FAILURE") else "UNKNOWN"
        entry[outcome.lower()] += 1
        entry["_picks"].setdefault(row["pick_id"], []).append((row["attempt_no"] or 1, outcome))
    results = []
    for entry in table.values():
        picks = entry.pop("_picks")
        completed = entry["success"] + entry["failure"]
        first_done = [attempts for attempts in picks.values()
                      if any(no == 1 and outcome != "UNKNOWN" for no, outcome in attempts)]
        first_ok = sum(1 for attempts in first_done if (1, "SUCCESS") in attempts)
        resolved = [attempts for attempts in picks.values() if any(outcome != "UNKNOWN" for _, outcome in attempts)]
        eventual_ok = sum(1 for attempts in resolved if any(outcome == "SUCCESS" for _, outcome in attempts))
        entry.update(attempts=completed, success_rate=rate(entry["success"], completed), picks=len(picks),
                     first_attempt_success_rate=rate(first_ok, len(first_done)),
                     eventual_success_rate=rate(eventual_ok, len(resolved)))
        results.append(entry)
    results.sort(key=lambda item: (item["sku_id"], item["grasp_type"]))
    totals = {tool: {"attempts": sum(e["attempts"] for e in results if e["grasp_type"] == tool),
                     "success": sum(e["success"] for e in results if e["grasp_type"] == tool)}
              for tool in ("MECHANICAL_GRIP", "PNEUMATIC_SUCTION")}
    for value in totals.values():
        value["success_rate"] = rate(value["success"], value["attempts"])
    placements = _events(conn, "PLACEMENT", filters, columns=("robot_id", "sku_id", "grasp_type", "task_type"))
    verified = sum(1 for row in placements if row["outcome"] == "SUCCESS")
    return {"definition": "verified successful grasps / completed attempts (success + failure); unknown outcomes "
                          "are listed separately; tote placement is reported separately",
            "by_sku_tool": results, "by_tool": totals,
            "placement": {"attempts": len(placements), "verified": verified,
                          "verified_rate": rate(verified, len(placements))}}


def _intervals(conn: sqlite3.Connection, filters: Filters, start: float, end: float) -> dict[str, list]:
    # States that began before the window still cover its start, so only the end bound applies here.
    query = "SELECT robot_id, t, state FROM telemetry_events WHERE event_type = 'ROBOT_STATE' AND run_id = ? AND t <= ?"
    args: list = [filters.run_id, end]
    if filters.robot_id:
        query += " AND robot_id = ?"
        args.append(filters.robot_id)
    rows = conn.execute(query + " ORDER BY t, rowid", args).fetchall()
    by_robot: dict[str, list] = {}
    for row in rows:
        by_robot.setdefault(row["robot_id"], []).append((row["t"], row["state"]))
    intervals: dict[str, list] = {}
    for robot, changes in by_robot.items():
        spans = []
        for index, (t, state) in enumerate(changes):
            t_end = changes[index + 1][0] if index + 1 < len(changes) else end
            lo, hi = max(t, start), min(t_end, end)
            if hi > lo:
                spans.append((lo, hi, state))
        intervals[robot] = spans
    return intervals


def fleet(conn: sqlite3.Connection, filters: Filters, *, max_pose_gap_s: float = 2.0, max_speed_mps: float = 1.5) -> dict:
    """Per-robot utilisation, travel distance, waiting, battery use and task counts."""
    start, end = window(conn, filters)
    robots = [row["robot_id"] for row in conn.execute("SELECT robot_id FROM robots ORDER BY robot_id")
              if not filters.robot_id or row["robot_id"] == filters.robot_id]
    if start is None or end is None or end <= start:
        return {"window": {"t_from": start, "t_to": end, "duration_s": 0}, "robots": [
            {"robot_id": robot, "utilization_s": {key: 0.0 for key in UTILIZATION_KEYS}} for robot in robots]}
    duration = end - start
    intervals = _intervals(conn, filters, start, end)
    battery_rows = _events(conn, "BATTERY", Filters(run_id=filters.run_id, t_from=start, t_to=end,
                                                    robot_id=filters.robot_id), columns=("robot_id",))
    waits = _events(conn, "AISLE_WAIT", filters, columns=("robot_id", "aisle_id"))
    tasks = _events(conn, "TASK_STATE", filters, columns=("robot_id", "task_type"))
    result = []
    for robot in robots:
        used = {key: 0.0 for key in UTILIZATION_KEYS}
        for lo, hi, state in intervals.get(robot, []):
            used[STATE_CATEGORIES.get(state, "unknown")] += hi - lo
        used["unknown"] += max(0.0, duration - sum(used.values()))
        readings = [(row["t"], row["value"], row["state"]) for row in battery_rows if row["robot_id"] == robot]
        consumed = sum(max(0.0, a[1] - b[1]) for a, b in zip(readings, readings[1:]))
        sources = sorted({source for _, _, source in readings})
        result.append({
            "robot_id": robot,
            "utilization_s": {key: round(value, 3) for key, value in used.items()},
            "utilization_fraction": {key: round(value / duration, 4) for key, value in used.items()},
            "travel_distance_m": round(travel_distance(conn, filters.run_id, robot, start, end,
                                                       max_pose_gap_s=max_pose_gap_s, max_speed_mps=max_speed_mps), 3),
            "aisle_wait_s": round(sum(row["value"] or 0 for row in waits if row["robot_id"] == robot), 3),
            "aisle_waits": sum(1 for row in waits if row["robot_id"] == robot),
            "battery_consumed_pct": round(consumed, 3) if readings else None,
            "battery_source": sources,
            "battery_is_estimate": any(source != "BMS" for source in sources) if sources else None,
            "tasks_completed": sum(1 for row in tasks if row["robot_id"] == robot and row["state"] == "COMPLETED"),
            "tasks_partial_or_failed": sum(1 for row in tasks if row["robot_id"] == robot
                                           and row["state"] in ("PARTIAL", "FAILED")),
        })
    return {"window": {"t_from": start, "t_to": end, "duration_s": duration},
            "denominator": "window duration per robot; time without any recorded state is 'unknown'",
            "robots": result}


def travel_distance(conn: sqlite3.Connection, run_id: str, robot_id: str, start: float, end: float, *,
                    max_pose_gap_s: float, max_speed_mps: float) -> float:
    rows = conn.execute("SELECT t, x, y, valid FROM pose_samples WHERE run_id = ? AND robot_id = ? AND t BETWEEN ? "
                        "AND ? ORDER BY t", (run_id, robot_id, start, end)).fetchall()
    total = 0.0
    for a, b in zip(rows, rows[1:]):
        if not (a["valid"] and b["valid"]):
            continue
        dt = b["t"] - a["t"]
        step = hypot(b["x"] - a["x"], b["y"] - a["y"])
        if 0 < dt <= max_pose_gap_s and step <= max_speed_mps * dt + 0.05:
            total += step
    return total


def aisles(conn: sqlite3.Connection, filters: Filters) -> list[dict]:
    waits = _events(conn, "AISLE_WAIT", filters, columns=("robot_id", "aisle_id"))
    denies = _events(conn, "AISLE_DENY", filters, columns=("robot_id", "aisle_id"))
    acquires = _events(conn, "AISLE_ACQUIRE", filters, columns=("robot_id", "aisle_id"))
    names = sorted({row["aisle_id"] for row in conn.execute("SELECT aisle_id FROM aisles")
                    if not filters.aisle_id or row["aisle_id"] == filters.aisle_id})
    return [{"aisle_id": name,
             "entries": sum(1 for row in acquires if row["aisle_id"] == name),
             "denials": sum(1 for row in denies if row["aisle_id"] == name),
             "wait_s": round(sum(row["value"] or 0 for row in waits if row["aisle_id"] == name), 3),
             "waits": sum(1 for row in waits if row["aisle_id"] == name)} for name in names]


def inventory(conn: sqlite3.Connection, filters: Filters) -> dict:
    """Stockouts, replenishment frequency and latency, SKU popularity."""
    start, end = window(conn, filters)
    levels = _events(conn, "STOCK_LEVEL", Filters(run_id=filters.run_id, t_to=filters.t_to, sku_id=filters.sku_id),
                     columns=("sku_id",))
    series: dict[str, list[tuple[float, float]]] = {}
    for row in levels:
        series.setdefault(row["sku_id"], []).append((row["t"], row["value"]))
    stockouts: dict[str, dict] = {}
    for sku, points in series.items():
        zero_since = None
        for t, level in points:
            if level == 0 and zero_since is None:
                zero_since = t
            elif level > 0 and zero_since is not None:
                _add_stockout(stockouts, sku, zero_since, t, start, end)
                zero_since = None
        if zero_since is not None and end is not None:
            _add_stockout(stockouts, sku, zero_since, max(end, zero_since), start, end, open_ended=True)
    replenishment = _events(conn, "REPLENISHMENT_STATE", filters, columns=("robot_id", "sku_id"))
    created = {row["task_id"]: row["t"] for row in replenishment if row["state"] == "RESERVED"}
    finished = {row["task_id"]: (row["t"], row["state"]) for row in replenishment
                if row["state"] in ("COMPLETED", "PARTIAL", "FAILED", "CANCELLED", "RECONCILIATION_REQUIRED")}
    latencies = [finished[task][0] - created[task] for task in finished
                 if task in created and finished[task][1] == "COMPLETED"]
    placements = [row for row in _events(conn, "PLACEMENT", filters, columns=("robot_id", "sku_id"))
                  if row["outcome"] == "SUCCESS" and row["task_type"] == "FULFILLMENT"]
    popularity: dict[str, dict] = {}
    for row in placements:
        entry = popularity.setdefault(row["sku_id"], {"sku_id": row["sku_id"], "units": 0, "orders": set()})
        entry["units"] += 1
        entry["orders"].add(row["order_id"])
    ranked = sorted(({"sku_id": e["sku_id"], "units": e["units"], "orders": len(e["orders"])}
                     for e in popularity.values()), key=lambda e: (-e["units"], e["sku_id"]))
    span = (end - start) if start is not None and end is not None and end > start else None
    return {
        "stockouts": [{"sku_id": sku, **{k: round(v, 3) if isinstance(v, float) else v for k, v in data.items()}}
                      for sku, data in sorted(stockouts.items())],
        "replenishment": {"created": len(created),
                          "completed": sum(1 for _, state in finished.values() if state == "COMPLETED"),
                          "not_completed": sum(1 for _, state in finished.values() if state != "COMPLETED"),
                          "per_hour": round(len(created) * 3600 / span, 4) if span else None,
                          "latency": summary_stats(latencies)},
        "sku_popularity": ranked,
    }


def _add_stockout(stockouts: dict, sku: str, t0: float, t1: float, start, end, *, open_ended: bool = False) -> None:
    """Add the part of the zero-stock interval [t0, t1] inside the window."""
    lo = max(t0, start) if start is not None else t0
    hi = min(t1, end) if end is not None else t1
    if hi > lo or (open_ended and hi == lo and (start is None or t0 >= start)):
        entry = stockouts.setdefault(sku, {"events": 0, "duration_s": 0.0, "ongoing": False})
        entry["events"] += 1
        entry["duration_s"] += max(0.0, hi - lo)
        entry["ongoing"] = entry["ongoing"] or open_ended


def summary(conn: sqlite3.Connection, filters: Filters, **fleet_kwargs) -> dict:
    start, end = window(conn, filters)
    ful = fulfillment(conn, filters)
    grasp = grasp_success(conn, filters)
    thr = throughput(conn, filters)
    inv = inventory(conn, filters)
    fl = fleet(conn, filters, **fleet_kwargs)
    last = conn.execute("SELECT MAX(created_at) FROM telemetry_events WHERE run_id = ?", (filters.run_id,)).fetchone()[0]
    return {
        "run_id": filters.run_id,
        "window": {"t_from": start, "t_to": end},
        "data_freshness": {"last_event_at": last},
        "orders_ready": ful["pick_to_ready"]["count"] + ful["pick_to_ready_partial_orders"]["count"],
        "mean_pick_to_ready_s": ful["pick_to_ready"]["mean_s"],
        "fulfilled_per_hour": thr["fulfilled_per_hour"],
        "grasp_success_rate": {tool: data["success_rate"] for tool, data in grasp["by_tool"].items()},
        "placement_verified_rate": grasp["placement"]["verified_rate"],
        "stockout_skus": len(inv["stockouts"]),
        "replenishment_completed": inv["replenishment"]["completed"],
        "travel_distance_m": round(sum(robot.get("travel_distance_m", 0) for robot in fl["robots"]), 3),
    }
