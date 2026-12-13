"""The authoritative task state machine for an OpenAisle store.

The engine is the only component that commands robots. It turns orders,
replenishment tasks, audits, charging and mapping into step plans stored in
the ``tasks`` table, advances them on every :meth:`TaskEngine.tick`, and
starts robot actions through a :class:`RobotAdapter`. In production the
adapter is the ROS 2 bridge in ``orchestrator_node``; tests use an explicitly
labelled scripted adapter. Action results arrive asynchronously through
:meth:`TaskEngine.submit_result` and are applied on the next tick.

Navigation legs follow the corridor graph. Before a leg enters a lockable
single-lane aisle the engine reserves it; if that fails the robot drives to
the aisle's staging pose on its side and waits. Reservations are renewed on
every tick while the robot is online and released once it reports arriving
outside the aisle.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from math import atan2
import queue
import sqlite3
from typing import Protocol

from openaisle_layout.nav_graph import NavGraph

from .aisle_locks import AisleLockManager
from .batch_planner import choose_tool, order_stops, pick_lines, select_orders, tour_length
from .battery_policy import BatteryPolicy
from .database import OPERATING_MODES, audit, dumps, raise_alert, transaction, utc_now
from .events import EventSink, new_id
from .fleet import FleetRegistry
from .inventory_manager import InventoryError, InventoryManager
from .order_manager import OrderManager
from .replenishment_scheduler import ReplenishmentScheduler
from .stock_reconciliation import StockReconciliation

ACTIONS = ("navigate", "pick", "place", "observe", "dock", "undock", "explore")
WORK_MODES = {
    "IDLE": set(),
    "EXPLORE_MAPPING": {"MAPPING", "CHARGE"},
    "FULFILLMENT_ACTIVE": {"FULFILLMENT", "REPLENISHMENT", "CHARGE"},
    "NIGHT_SHIFT": {"FULFILLMENT", "REPLENISHMENT", "AUDIT", "CHARGE"},
    "EMERGENCY_STOP": set(),
}
RETRYABLE_PICK = {"GRASP_FAILED", "MARKER_NOT_FOUND", "POSE_UNCERTAIN", "PLANNING_FAILED", "UNKNOWN"}
TERMINAL_TASK = ("COMPLETED", "PARTIAL", "FAILED", "CANCELLED")


class RobotAdapter(Protocol):
    """How the engine reaches robots. Implementations must not block."""

    def start(self, robot_id: str, action: str, request: dict, action_id: str) -> None: ...

    def cancel(self, robot_id: str, action_id: str) -> None: ...

    def stop_all(self) -> None: ...


@dataclass
class EngineSettings:
    max_grasp_attempts: int = 2
    max_observe_attempts: int = 2
    replenishment_starvation_s: float = 600.0
    handover_timeout_s: float = 600.0
    aisle_retry_s: float = 1.0
    audit_batch_size: int = 12
    audit_interval_s: float = 1800.0
    # During fulfilment at most this share of the fleet takes routine restocking, so robots stay free
    # for customer orders. Urgent (stock-out) or starving replenishment ignores the cap.
    restocking_fleet_share: float = 0.5


def set_mode(conn: sqlite3.Connection, mode: str, *, actor: str, reason: str = "") -> dict:
    """Change the operating mode. Leaving EMERGENCY_STOP needs an explicit reason."""
    if mode not in OPERATING_MODES:
        raise ValueError(f"mode must be one of {OPERATING_MODES}")
    with transaction(conn):
        current = conn.execute("SELECT operating_mode FROM system_state WHERE id = 1").fetchone()[0]
        if current == "EMERGENCY_STOP" and mode != "EMERGENCY_STOP" and not reason.strip():
            raise ValueError("leaving EMERGENCY_STOP requires a reason confirming the area is safe")
        conn.execute("UPDATE system_state SET operating_mode = ?, mode_changed_at = ?, mode_changed_by = ?, "
                     "mode_reason = ? WHERE id = 1", (mode, utc_now(), actor, reason))
        audit(conn, actor, "set_mode", mode, {"from": current, "reason": reason})
    return {"previous": current, "mode": mode}


def issue_command(conn: sqlite3.Connection, command: str, payload: dict, *, actor: str) -> int:
    with transaction(conn):
        audit(conn, actor, f"command:{command}", payload.get("task_id") or payload.get("robot_id"), payload)
        return conn.execute("INSERT INTO commands (command, payload_json, issued_by, created_at) VALUES (?, ?, ?, ?)",
                            (command, dumps(payload), actor, utc_now())).lastrowid


class TaskEngine:
    def __init__(self, conn: sqlite3.Connection, manifest: dict, config_data: dict, hardware: dict,
                 adapter: RobotAdapter, *, events: EventSink | None = None, settings: EngineSettings | None = None):
        self.conn = conn
        self.manifest = manifest
        self.config = config_data
        self.hardware = hardware
        self.adapter = adapter
        self.events = events or EventSink(conn)
        self.settings = settings or EngineSettings()
        inventory_cfg = config_data["inventory"]
        tote_units = hardware["tote"]["max_units_per_slot"]
        self.inventory = InventoryManager(conn, self.events)
        self.orders = OrderManager(conn, self.inventory, self.events, max_lines=inventory_cfg["order_max_lines"],
                                   max_units_per_line=inventory_cfg["order_max_units_per_line"],
                                   max_units_per_order=tote_units)
        self.locks = AisleLockManager(conn, self.events, lease_s=config_data["store"]["aisles"]["lease_s"])
        self.fleet = FleetRegistry(conn, self.events, heartbeat_timeout_s=config_data["fleet"]["heartbeat_timeout_s"])
        self.battery = BatteryPolicy.from_config(config_data, hardware)
        self.replenishment = ReplenishmentScheduler(conn, self.inventory, self.events, max_units_per_trip=tote_units)
        self.reconciliation = StockReconciliation(
            conn, self.inventory, self.events,
            auto_update_confidence=config_data["perception"]["audit_auto_update_confidence"])
        self.graph = NavGraph(manifest["nav_graph"])
        self.node_poses = self._node_poses(manifest)
        gripper = config_data["fleet"]["dual_gripper"]
        self.enabled_tools = {tool for tool, flag in (("MECHANICAL_GRIP", gripper["mechanical_enabled"]),
                                                      ("PNEUMATIC_SUCTION", gripper["suction_enabled"])) if flag}
        self.tote_slots = sorted(hardware["tote"]["slots"])[: config_data["fleet"]["order_slots_per_robot"]]
        self._results: queue.Queue = queue.Queue()
        self._inflight: dict[str, dict] = {}
        self._tokens: dict[tuple[str, str], str] = {}
        self._waiting: dict[str, dict] = {}
        self._last_mode: str | None = None
        self._stock_levels: dict[str, int] = {}
        self._last_audit_t: float | None = None
        self.last_t = 0.0

    # ------------------------------------------------------------------ setup
    @staticmethod
    def _node_poses(manifest: dict) -> dict[str, dict]:
        poses = {}
        for cubby in manifest["cubbies"]:
            poses[cubby["standoff_node"]] = cubby["standoff_pose"]
        for station in manifest["stations"]:
            if "approach_pose" in station:
                poses[f"approach_{station['id']}"] = station["approach_pose"]
            if "dock_pose" in station:
                poses[f"dock_{station['id']}"] = station["dock_pose"]
            for bin_ in station.get("bins", []):
                if "approach_pose" in bin_:
                    poses[f"approach_{bin_['id']}"] = bin_["approach_pose"]
        for aisle in manifest["aisles"]:
            for side, stage in aisle["staging"].items():
                poses[f"stage_{aisle['id']}_{side}"] = stage
        return poses

    def home_node(self, robot: sqlite3.Row) -> str:
        return f"dock_{robot['home_station']}" if robot["home_station"] else self.graph.nearest(0, 0)

    def robot_node(self, robot: sqlite3.Row) -> str:
        if robot["current_node"]:
            return robot["current_node"]
        if robot["pose_x"] is not None and robot["localized"]:
            return self.graph.nearest(robot["pose_x"], robot["pose_y"])
        return self.home_node(robot)

    # ------------------------------------------------------------- interfaces
    def submit_result(self, action_id: str, result: dict) -> None:
        """Thread-safe: called by the adapter when an action finishes."""
        self._results.put((action_id, result))

    def on_robot_status(self, robot_id: str, report: dict, t: float) -> None:
        info = self.fleet.on_status(robot_id, report, t)
        pose = report.get("pose") or {}
        if pose.get("x") is not None:
            settled = self.locks.reconcile_owner(robot_id, pose["x"], pose["y"], pose.get("t", t),
                                                 bool(report.get("localized")), t)
            for aisle, token in settled.items():
                if token:
                    self._tokens[(robot_id, aisle)] = token
                else:
                    self._tokens.pop((robot_id, aisle), None)
        if info["reconnected"]:
            robot = self.fleet.get(robot_id)
            if robot["current_task_id"]:
                self._set_status(robot_id, "WAITING", t)
            self.events.emit("ROBOT_ONLINE", t, robot_id=robot_id)

    # ------------------------------------------------------------------- tick
    def tick(self, t: float) -> None:
        self.last_t = t
        self.conn.execute("UPDATE system_state SET clock_t = ?, orchestrator_heartbeat_at = ? WHERE id = 1",
                          (t, utc_now()))
        for robot_id in self.fleet.check_timeouts(t):
            self._robot_lost(robot_id, t)
        self.locks.expire_stale(t)
        self._renew_locks(t)
        self._stamp_new_orders(t)
        mode = self.mode()
        if mode != self._last_mode:
            self._mode_changed(self._last_mode, mode, t)
            self._last_mode = mode
        self._process_commands(t)
        self._drain_results(t)
        if mode != "EMERGENCY_STOP":
            if self.config["facilities"]["restocking"]["automatic_replenishment"] and mode in (
                    "FULFILLMENT_ACTIVE", "NIGHT_SHIFT"):
                self.replenishment.scan(t, trigger="NIGHT_SHIFT" if mode == "NIGHT_SHIFT" else "AUTOMATIC")
            self._schedule(mode, t)
            for row in self.conn.execute("SELECT task_id FROM tasks WHERE state IN ('ACTIVE', 'WAITING') "
                                         "ORDER BY created_t, task_id").fetchall():
                self._advance(self._task(row["task_id"]), t)
        self._emit_stock_levels(t)
        self.events.flush()

    def _emit_stock_levels(self, t: float) -> None:
        """Record sellable shelf stock per SKU whenever it changes (for stockout analytics)."""
        for sku, level in self.inventory.sellable().items():
            if self._stock_levels.get(sku) != level:
                self._stock_levels[sku] = level
                self.events.emit("STOCK_LEVEL", t, sku_id=sku, value=level)

    def mode(self) -> str:
        return self.conn.execute("SELECT operating_mode FROM system_state WHERE id = 1").fetchone()[0]

    def _mode_changed(self, previous: str | None, mode: str, t: float) -> None:
        self.events.emit("MODE_CHANGE", t, state=mode, payload={"previous": previous})
        if mode == "EMERGENCY_STOP":
            self.adapter.stop_all()
            for action in list(self._inflight.values()):
                self._finish_inflight(action, {"outcome": "CANCELLED", "failure_reason": "EMERGENCY_STOP"}, t)
            for robot in self.fleet.all():
                if robot["status"] != "OFFLINE":
                    self._set_status(robot["robot_id"], "ESTOPPED", t)
            raise_alert(self.conn, "CRITICAL", "safety", "Software emergency stop engaged. This is not a "
                        "safety-rated stop; physical equipment needs a hardware e-stop circuit.", t=t)
        elif previous == "EMERGENCY_STOP":
            for robot in self.fleet.all():
                if robot["status"] == "ESTOPPED":
                    self._set_status(robot["robot_id"], "WAITING" if robot["current_task_id"] else "IDLE", t)

    def _stamp_new_orders(self, t: float) -> None:
        rows = self.conn.execute("SELECT order_id, status FROM orders WHERE created_t IS NULL").fetchall()
        for row in rows:
            self.conn.execute("UPDATE orders SET created_t = ? WHERE order_id = ?", (t, row["order_id"]))
            self.conn.execute("UPDATE order_status_history SET t = ? WHERE order_id = ? AND t IS NULL",
                              (t, row["order_id"]))
            for state in ("PENDING", "ALLOCATED"):
                self.events.emit("ORDER_STATE", t, event_id=f"order-{row['order_id']}-{state}",
                                 order_id=row["order_id"], state=state)

    def _renew_locks(self, t: float) -> None:
        for (robot_id, aisle), token in list(self._tokens.items()):
            robot = self.fleet.get(robot_id)
            if robot["status"] == "OFFLINE":
                continue
            if not self.locks.renew(aisle, robot_id, token, t):
                self._tokens.pop((robot_id, aisle), None)

    # --------------------------------------------------------------- commands
    def _process_commands(self, t: float) -> None:
        for command in self.conn.execute("SELECT * FROM commands WHERE state = 'PENDING' ORDER BY command_id").fetchall():
            payload = json.loads(command["payload_json"])
            try:
                result = self._apply_command(command["command"], payload, command["issued_by"], t)
                state = "DONE"
            except (KeyError, ValueError, InventoryError) as error:
                result, state = str(error), "REJECTED"
            self.conn.execute("UPDATE commands SET state = ?, result = ?, processed_at = ? WHERE command_id = ?",
                              (state, result, utc_now(), command["command_id"]))

    def _apply_command(self, command: str, payload: dict, actor: str, t: float) -> str:
        if command == "abort_task":
            return self.abort_task(payload["task_id"], actor=actor, t=t)
        if command == "resume_task":
            task = self._task(payload["task_id"])
            if task["state"] != "WAITING":
                raise ValueError("only waiting tasks can be resumed")
            self._update_task(task["task_id"], state="ACTIVE", failure_reason=None)
            return "resumed"
        if command == "release_handover":
            task = self._task(payload["task_id"])
            step = task["plan"]["steps"][task["step_index"]]
            if step["op"] != "handover":
                raise ValueError("task is not waiting at the handover counter")
            for order_id in step["orders"]:
                order = self.conn.execute("SELECT status FROM orders WHERE order_id = ?", (order_id,)).fetchone()
                if order["status"] == "READY_AT_COUNTER":
                    try:
                        self.orders.unload_to_bay(order_id, actor=actor, t=t)
                    except ValueError:
                        pass
            return "tote unloaded to dispatch bay"
        if command == "start_mapping":
            return self._create_task("MAPPING", payload["robot_id"], [
                {"op": "explore", "max_duration_s": payload.get("max_duration_s", 1800)},
                {"op": "goto", "node": self.home_node(self.fleet.get(payload["robot_id"]))},
            ], t, priority=40)
        if command == "request_audit":
            locations = payload.get("locations") or [row[0] for row in self.conn.execute(
                "SELECT location_id FROM slot_policies ORDER BY location_id")]
            robot_id = payload.get("robot_id") or self._any_robot()
            return self._create_audit(robot_id, locations, t)
        if command == "dock_robot":
            return self._create_charge(payload["robot_id"], t, reason="operator request")
        raise ValueError(f"unknown command {command}")

    def _any_robot(self) -> str:
        return self.fleet.all()[0]["robot_id"]

    # ------------------------------------------------------------- scheduling
    def _schedule(self, mode: str, t: float) -> None:
        allowed = WORK_MODES[mode]
        if not allowed:
            return
        for robot in self.fleet.all():
            ready, _ = FleetRegistry.ready(robot)
            if not ready or robot["current_task_id"]:
                continue
            queued = self.conn.execute("SELECT task_id FROM tasks WHERE robot_id = ? AND state = 'QUEUED' "
                                       "ORDER BY priority DESC, created_t LIMIT 1", (robot["robot_id"],)).fetchone()
            if queued:
                self._activate(queued["task_id"], robot["robot_id"], t)
                continue
            if "CHARGE" in allowed and self.battery.needs_charge(robot["battery_pct"]):
                self._create_charge(robot["robot_id"], t, reason="battery low")
                continue
            if not self.battery.accepts_work(robot["battery_pct"]):
                continue
            self._assign_work(robot, allowed, t)

    def _assign_work(self, robot: sqlite3.Row, allowed: set, t: float) -> None:
        replenish = None
        if "REPLENISHMENT" in allowed:
            replenish = self.conn.execute(
                "SELECT t.task_id, t.created_t, t.priority FROM tasks t WHERE t.task_type = 'REPLENISHMENT' AND "
                "t.state = 'QUEUED' AND t.robot_id IS NULL ORDER BY t.priority DESC, t.created_t LIMIT 1").fetchone()
        starving = replenish is not None and (
            replenish["priority"] >= 30 or (replenish["created_t"] is not None
                                            and t - replenish["created_t"] > self.settings.replenishment_starvation_s))
        has_orders = "FULFILLMENT" in allowed and self.conn.execute(
            "SELECT 1 FROM orders WHERE status = 'ALLOCATED' LIMIT 1").fetchone() is not None
        if has_orders and not starving and self._best_robot_for_orders() == robot["robot_id"]:
            if self._plan_fulfillment(robot, t):
                return
        if replenish is not None and not starving and "AUDIT" not in allowed:  # AUDIT is allowed at night only
            restocking = self.conn.execute(
                "SELECT COUNT(*) FROM robots r JOIN tasks k ON k.task_id = r.current_task_id "
                "WHERE k.task_type = 'REPLENISHMENT'").fetchone()[0]
            if restocking >= max(1, math.floor(len(self.fleet.all()) * self.settings.restocking_fleet_share)):
                replenish = None
        if replenish is not None:
            self._plan_replenishment(robot, replenish["task_id"], t)
            return
        if "AUDIT" in allowed and (self._last_audit_t is None
                                   or t - self._last_audit_t > self.settings.audit_interval_s):
            self._last_audit_t = t
            locations = [row[0] for row in self.conn.execute(
                "SELECT location_id FROM slot_policies ORDER BY location_id")]
            if locations:
                self._create_audit(robot["robot_id"], locations[: self.settings.audit_batch_size], t)

    def _best_robot_for_orders(self) -> str | None:
        first = self.conn.execute(
            "SELECT l.standoff_node FROM orders o JOIN order_items i ON i.order_id = o.order_id "
            "JOIN order_allocations a ON a.order_item_id = i.id JOIN storage_locations l ON l.location_id = a.location_id "
            "WHERE o.status = 'ALLOCATED' ORDER BY o.priority DESC, o.order_id LIMIT 1").fetchone()
        candidates = [robot for robot in self.fleet.all() if FleetRegistry.ready(robot)[0]
                      and not robot["current_task_id"] and self.battery.accepts_work(robot["battery_pct"])]
        if not candidates or first is None:
            return None
        return min(candidates, key=lambda robot: (self.graph.cost(self.robot_node(robot), first["standoff_node"]),
                                                  -(robot["battery_pct"] or 0), robot["robot_id"]))["robot_id"]

    def _create_task(self, task_type: str, robot_id: str, steps: list[dict], t: float, *, priority: int = 0,
                     task_id: str | None = None, extra: dict | None = None) -> str:
        task_id = task_id or new_id(task_type.lower()[:4])
        plan = {"steps": [{**step, "status": "PENDING", "attempts": 0} for step in steps], **(extra or {})}
        now = utc_now()
        self.conn.execute(
            "INSERT INTO tasks (task_id, task_type, robot_id, state, priority, plan_json, created_t, created_at, "
            "updated_at) VALUES (?, ?, ?, 'QUEUED', ?, ?, ?, ?, ?) ON CONFLICT (task_id) DO UPDATE SET "
            "robot_id = excluded.robot_id, plan_json = excluded.plan_json, updated_at = excluded.updated_at",
            (task_id, task_type, robot_id, priority, dumps(plan), t, now, now))
        self.events.emit("TASK_STATE", t, task_id=task_id, task_type=task_type, robot_id=robot_id, state="QUEUED")
        robot = self.fleet.get(robot_id)
        if FleetRegistry.ready(robot)[0] and not robot["current_task_id"]:
            self._activate(task_id, robot_id, t)
        return task_id

    def _activate(self, task_id: str, robot_id: str, t: float) -> None:
        with transaction(self.conn):
            self.conn.execute("UPDATE tasks SET state = 'ACTIVE', robot_id = ?, started_t = COALESCE(started_t, ?), "
                              "updated_at = ? WHERE task_id = ?", (robot_id, t, utc_now(), task_id))
            self.conn.execute("UPDATE robots SET current_task_id = ? WHERE robot_id = ?", (task_id, robot_id))
        task = self._task(task_id)
        self.events.emit("TASK_STATE", t, task_id=task_id, task_type=task["task_type"], robot_id=robot_id,
                         state="ACTIVE")

    def _create_charge(self, robot_id: str, t: float, *, reason: str) -> str:
        robot = self.fleet.get(robot_id)
        dock = self.home_node(robot)
        station = robot["home_station"]
        steps = [{"op": "goto", "node": f"approach_{station}"} if station else {"op": "goto", "node": dock},
                 {"op": "dock", "station": station, "node": dock},
                 {"op": "charge"},
                 {"op": "undock", "node": f"approach_{station}" if station else dock}]
        if not self.config["facilities"]["charging"]["enabled"]:
            raise ValueError("charging is disabled in this configuration")
        return self._create_task("CHARGE", robot_id, steps, t, priority=50, extra={"reason": reason})

    def _create_audit(self, robot_id: str, locations: list[str], t: float) -> str:
        rows = {row["location_id"]: row for row in self.conn.execute(
            f"SELECT location_id, standoff_node, marker_id FROM storage_locations WHERE location_id IN "
            f"({','.join('?' * len(locations))})", locations)}
        robot = self.fleet.get(robot_id)
        tour = order_stops(self.graph, self.robot_node(robot), [rows[loc]["standoff_node"] for loc in rows])
        steps = []
        for node in tour:
            steps.append({"op": "goto", "node": node})
            for location in sorted(loc for loc in rows if rows[loc]["standoff_node"] == node):
                steps.append({"op": "audit", "location_id": location, "marker_id": rows[location]["marker_id"]})
        steps.append({"op": "goto", "node": self.home_node(robot)})
        return self._create_task("AUDIT", robot_id, steps, t, priority=5)

    def _plan_fulfillment(self, robot: sqlite3.Row, t: float) -> bool:
        orders = select_orders(self.conn, len(self.tote_slots))
        if not orders:
            return False
        lines = pick_lines(self.conn, [order["order_id"] for order in orders])
        start = self.robot_node(robot)
        bay = self._free_dispatch_bay(start)
        if bay is None:
            raise_alert(self.conn, "WARNING", "dispatch", "No dispatch bay is free; fulfilment is waiting",
                        t=t, dedupe_key="no-dispatch-bay")
            return False
        tour = order_stops(self.graph, start, [line["standoff_node"] for line in lines])
        distance = tour_length(self.graph, start, tour, bay["node"])
        manipulations = 2 * sum(line["quantity"] for line in lines)
        if not self.battery.can_complete(robot["battery_pct"], distance, manipulations,
                                         self.graph.cost(bay["node"], self.home_node(robot))):
            self._create_charge(robot["robot_id"], t, reason="insufficient energy for the next batch")
            return True
        task_id = new_id("ful")
        compartments = dict(zip((order["order_id"] for order in orders), self.tote_slots))
        steps: list[dict] = []
        unpickable = []
        for node in tour:
            stop_lines = sorted((line for line in lines if line["standoff_node"] == node),
                                key=lambda line: (line["tier"], line["allocation_id"]))
            stop_steps = []
            for line in stop_lines:
                tool = choose_tool(line, self.enabled_tools)
                if tool is None:
                    unpickable.append(line)
                    continue
                for unit in range(line["quantity"]):
                    pick_id = f"{task_id}-a{line['allocation_id']}-u{unit + 1}"
                    common = {"allocation_id": line["allocation_id"], "order_id": line["order_id"],
                              "sku_id": line["sku_id"], "pick_id": pick_id, "tool": tool}
                    stop_steps.append({"op": "pick", "source": line["location_id"], "source_kind": "SHELF",
                                       "marker_id": line["marker_id"], "grip_force": line["grip_force"], **common})
                    stop_steps.append({"op": "place", "target_kind": "TOTE",
                                       "target": f"TOTE:{robot['robot_id']}:{compartments[line['order_id']]}",
                                       "compartment": compartments[line["order_id"]], **common})
            if stop_steps:
                steps.append({"op": "goto", "node": node})
                steps.extend(stop_steps)
        steps.append({"op": "goto", "node": bay["node"], "purpose": "deliver"})
        steps.append({"op": "handover", "dispatch_bay": bay["location_id"],
                      "orders": [order["order_id"] for order in orders]})
        with transaction(self.conn):
            for line in unpickable:
                self.orders.allocation_failed(line["allocation_id"], "no enabled tool can reach this slot")
            for order in orders:
                self.orders.transition(order["order_id"], "BATCHED", t=t, reason=f"batched into {task_id}",
                                       assigned_robot_id=robot["robot_id"],
                                       assigned_crate_slot=compartments[order["order_id"]], batch_task_id=task_id,
                                       dispatch_bay=bay["location_id"])
            self._create_task("FULFILLMENT", robot["robot_id"], steps, t, priority=20, task_id=task_id,
                              extra={"orders": [order["order_id"] for order in orders], "distance_m": round(distance, 2)})
        return True

    def _free_dispatch_bay(self, start: str) -> dict | None:
        busy = {row[0] for row in self.conn.execute(
            "SELECT dispatch_bay FROM orders WHERE status IN ('BATCHED', 'PICKING', 'READY_AT_COUNTER') "
            "AND dispatch_bay IS NOT NULL")}
        busy |= {row[0] for row in self.conn.execute(
            "SELECT location_id FROM inventory_balances b JOIN storage_locations l USING (location_id) "
            "WHERE l.location_type = 'DISPATCH_BAY' AND b.on_hand > 0")}
        bays = [row for row in self.conn.execute("SELECT location_id, station_id FROM storage_locations WHERE "
                                                 "location_type = 'DISPATCH_BAY' AND enabled = 1")
                if row["location_id"] not in busy]
        if not bays:
            return None
        best = min(bays, key=lambda row: (self.graph.cost(start, f"approach_{row['station_id']}"), row["location_id"]))
        return {"location_id": best["location_id"], "node": f"approach_{best['station_id']}"}

    def _plan_replenishment(self, robot: sqlite3.Row, task_id: str, t: float) -> None:
        rt = self.conn.execute("SELECT * FROM replenishment_tasks WHERE task_id = ?", (task_id,)).fetchone()
        source = self.inventory.location(rt["source_location"])
        destination = self.inventory.location(rt["destination_location"])
        product = self.conn.execute("SELECT * FROM products WHERE sku_id = ?", (rt["sku_id"],)).fetchone()
        line = {"grasp_type": product["grasp_type"], "compatible_tools_json": product["compatible_tools_json"],
                "reachable_tools_json": destination["reachable_tools_json"]}
        tool = choose_tool(line, self.enabled_tools)
        if tool is None:
            with transaction(self.conn):
                self.replenishment.release_remaining(task_id)
                self.replenishment.transition(task_id, "FAILED", t=t, failure_reason="no enabled tool reaches the slot")
                self._update_task(task_id, state="FAILED", failure_reason="no enabled tool reaches the slot")
            return
        compartment = self.tote_slots[0]
        tote = f"TOTE:{robot['robot_id']}:{compartment}"
        common = {"sku_id": rt["sku_id"], "tool": tool, "grip_force": product["grip_force"],
                  "replenishment_task": task_id}
        steps: list[dict] = [{"op": "goto", "node": source["approach_node"]}]
        for unit in range(rt["requested_qty"]):
            pick_id = f"{task_id}-src-u{unit + 1}"
            steps.append({"op": "pick", "source": rt["source_location"], "source_kind": "BIN",
                          "marker_id": source["marker_id"], "pick_id": pick_id, **common})
            steps.append({"op": "place", "target_kind": "TOTE", "target": tote, "compartment": compartment,
                          "pick_id": pick_id, **common})
        steps.append({"op": "goto", "node": destination["standoff_node"]})
        steps.append({"op": "observe", "location_id": rt["destination_location"], "marker_id": destination["marker_id"],
                      "mode": "VERIFY_FREE_SPACE", "replenishment_task": task_id})
        for unit in range(rt["requested_qty"]):
            pick_id = f"{task_id}-dst-u{unit + 1}"
            steps.append({"op": "pick", "source": tote, "source_kind": "TOTE", "compartment": compartment,
                          "marker_id": None, "pick_id": pick_id, **common})
            steps.append({"op": "place", "target_kind": "SHELF", "target": rt["destination_location"],
                          "marker_id": destination["marker_id"], "pick_id": pick_id, **common})
        steps.append({"op": "finish_replenishment", "replenishment_task": task_id})
        distance = (self.graph.cost(self.robot_node(robot), source["approach_node"])
                    + self.graph.cost(source["approach_node"], destination["standoff_node"]))
        if not self.battery.can_complete(robot["battery_pct"], distance, 4 * rt["requested_qty"],
                                         self.graph.cost(destination["standoff_node"], self.home_node(robot))):
            self._create_charge(robot["robot_id"], t, reason="insufficient energy for replenishment")
            return
        with transaction(self.conn):
            self.conn.execute("UPDATE replenishment_tasks SET robot_id = ?, updated_at = ? WHERE task_id = ?",
                              (robot["robot_id"], utc_now(), task_id))
            self._create_task("REPLENISHMENT", robot["robot_id"], steps, t, priority=rt["priority"], task_id=task_id,
                              extra={"tote": tote})

    # --------------------------------------------------------------- advancing
    def _task(self, task_id: str) -> dict:
        row = self.conn.execute("SELECT * FROM tasks WHERE task_id = ?", (task_id,)).fetchone()
        if row is None:
            raise KeyError(f"unknown task {task_id}")
        task = dict(row)
        task["plan"] = json.loads(task["plan_json"])
        return task

    def _update_task(self, task_id: str, **fields) -> None:
        if "plan" in fields:
            fields["plan_json"] = dumps(fields.pop("plan"))
        fields["updated_at"] = utc_now()
        assignments = ", ".join(f"{key} = ?" for key in fields)
        self.conn.execute(f"UPDATE tasks SET {assignments} WHERE task_id = ?", (*fields.values(), task_id))

    def _set_status(self, robot_id: str, status: str, t: float) -> None:
        robot = self.fleet.get(robot_id)
        if robot["status"] in ("OFFLINE", "ESTOPPED") and status not in ("IDLE", "WAITING", "OFFLINE"):
            return
        if robot["status"] != status:
            self.fleet.set_status(robot_id, status, t)

    def _advance(self, task: dict, t: float) -> None:
        robot_id = task["robot_id"]
        robot = self.fleet.get(robot_id)
        if robot_id in self._inflight or robot["status"] in ("OFFLINE", "ESTOPPED"):
            return
        if task["state"] == "WAITING" and task["failure_reason"]:
            return  # paused for an operator decision
        steps = task["plan"]["steps"]
        index = task["step_index"]
        while index < len(steps) and steps[index]["status"] in ("DONE", "SKIPPED", "FAILED"):
            index += 1
        if index != task["step_index"]:
            self._update_task(task["task_id"], step_index=index)
            task["step_index"] = index
        if index >= len(steps):
            self._complete_task(task, t)
            return
        step = steps[index]
        handler = getattr(self, f"_step_{step['op']}")
        handler(task, step, robot, t)

    def _save_step(self, task: dict, step: dict) -> None:
        task["plan"]["steps"][task["step_index"]] = step
        self._update_task(task["task_id"], plan=task["plan"])

    def _start_action(self, task: dict, step: dict, robot: sqlite3.Row, action: str, request: dict, t: float,
                      status: str) -> None:
        action_id = new_id(action[:3])
        step["status"] = "ACTIVE"
        step["attempts"] = step.get("attempts", 0) + 1
        step["action_id"] = action_id
        self._save_step(task, step)
        self.conn.execute("INSERT INTO task_attempts (attempt_id, task_id, robot_id, step, action, attempt_no, "
                          "started_t, request_json) VALUES (?, ?, ?, ?, ?, ?, ?, ?)",
                          (action_id, task["task_id"], robot["robot_id"], task["step_index"], action, step["attempts"],
                           t, dumps(request)))
        if task["state"] != "ACTIVE":
            self._update_task(task["task_id"], state="ACTIVE", failure_reason=None)
        self._inflight[robot["robot_id"]] = {"action_id": action_id, "action": action, "task_id": task["task_id"],
                                             "robot_id": robot["robot_id"], "step_index": task["step_index"],
                                             "started_t": t, "request": request}
        self._set_status(robot["robot_id"], status, t)
        self.adapter.start(robot["robot_id"], action, {**request, "task_id": task["task_id"]}, action_id)

    def _drain_results(self, t: float) -> None:
        while True:
            try:
                action_id, result = self._results.get_nowait()
            except queue.Empty:
                return
            inflight = next((item for item in self._inflight.values() if item["action_id"] == action_id), None)
            if inflight is None:
                self.conn.execute("UPDATE task_attempts SET result_json = COALESCE(result_json, ?) WHERE attempt_id = ?",
                                  (dumps({"late": True, **result}), action_id))
                continue
            self._finish_inflight(inflight, result, t)

    def _finish_inflight(self, inflight: dict, result: dict, t: float) -> None:
        self._inflight.pop(inflight["robot_id"], None)
        outcome = result.get("outcome", "UNKNOWN")
        if outcome not in ("SUCCESS", "FAILURE", "UNKNOWN", "CANCELLED"):
            outcome = "UNKNOWN"
        self.conn.execute("UPDATE task_attempts SET outcome = ?, failure_reason = ?, finished_t = ?, result_json = ? "
                          "WHERE attempt_id = ?", (outcome, result.get("failure_reason"), t, dumps(result),
                                                   inflight["action_id"]))
        task = self._task(inflight["task_id"])
        if task["state"] in TERMINAL_TASK:
            return
        task["step_index"] = inflight["step_index"]
        step = task["plan"]["steps"][inflight["step_index"]]
        handler = getattr(self, f"_result_{step['op']}", None)
        if outcome == "CANCELLED":
            step["status"] = "PENDING"
            step["attempts"] = max(0, step.get("attempts", 1) - 1)
            self._save_step(task, step)
            return
        robot = self.fleet.get(inflight["robot_id"])
        handler(task, step, robot, {**result, "outcome": outcome}, t)

    # ---------------------------------------------------------- navigation steps
    def _pose_for(self, node: str, next_node: str | None) -> dict:
        if node in self.node_poses:
            return dict(self.node_poses[node])
        here = self.graph.nodes[node]
        yaw = 0.0
        if next_node:
            there = self.graph.nodes[next_node]
            yaw = atan2(there["y"] - here["y"], there["x"] - here["x"])
        return {"x": here["x"], "y": here["y"], "yaw": round(yaw, 6)}

    def _step_goto(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        robot_id = robot["robot_id"]
        start = self.robot_node(robot)
        target = step["node"]
        if start == target:
            step["status"] = "DONE"
            self._save_step(task, step)
            self._release_outside(robot_id, target, t)
            return
        path = self.graph.path(start, target)
        if not path:
            self._pause(task, robot_id, f"no corridor path from {start} to {target}", t)
            return
        goal_index = len(path) - 1
        denied = None
        current_aisle = self.graph.nodes[start]["aisle"]
        for index, node in enumerate(path):
            aisle = self.graph.nodes[node]["aisle"]
            if not aisle or aisle == current_aisle or (robot_id, aisle) in self._tokens or not self.locks.lockable(aisle):
                continue
            waiting = self._waiting.get(robot_id)
            if waiting and waiting["aisle"] == aisle and t - waiting["last_try_t"] < self.settings.aisle_retry_s:
                denied = (index, aisle, None)
                break
            result = self.locks.acquire(aisle, robot_id, t, retry=bool(waiting and waiting["aisle"] == aisle))
            if result["granted"]:
                self._tokens[(robot_id, aisle)] = result["token"]
                if waiting and waiting["aisle"] == aisle:
                    self.events.emit("AISLE_WAIT", t, robot_id=robot_id, aisle_id=aisle, task_id=task["task_id"],
                                     value=t - waiting["since_t"])
                    self._waiting.pop(robot_id, None)
                current_aisle = aisle
                continue
            if not waiting or waiting["aisle"] != aisle:
                self._waiting[robot_id] = {"aisle": aisle, "since_t": t, "last_try_t": t}
            else:
                waiting["last_try_t"] = t
            denied = (index, aisle, result["reason"])
            break
        if denied:
            index, aisle, _ = denied
            side = "front" if "front" in path[index - 1] else "rear"
            stage = f"stage_{aisle}_{side}"
            if start == stage:
                self._set_status(robot_id, "WAITING", t)
                return
            path = self.graph.path(start, stage)
            goal_index = len(path) - 1
        leg = path[: goal_index + 1]
        waypoints = [self._pose_for(node, leg[i + 1] if i + 1 < len(leg) else None) for i, node in enumerate(leg)]
        request = {"goal": waypoints[-1], "goal_node": leg[-1], "waypoints": waypoints[1:-1], "path": leg,
                   "final": leg[-1] == target}
        status = "DELIVERING" if step.get("purpose") == "deliver" else "NAVIGATING"
        self._start_action(task, step, robot, "navigate", request, t, status)

    def _result_goto(self, task: dict, step: dict, robot: sqlite3.Row, result: dict, t: float) -> None:
        robot_id = robot["robot_id"]
        request = json.loads(self.conn.execute("SELECT request_json FROM task_attempts WHERE attempt_id = ?",
                                               (step["action_id"],)).fetchone()[0])
        self.events.emit("NAV_RESULT", t, robot_id=robot_id, task_id=task["task_id"], task_type=task["task_type"],
                         outcome=result["outcome"], failure_reason=result.get("failure_reason"),
                         value=result.get("distance_m"), payload={"goal": request["goal_node"]})
        if result["outcome"] == "SUCCESS":
            self.conn.execute("UPDATE robots SET current_node = ? WHERE robot_id = ?", (request["goal_node"], robot_id))
            self._release_outside(robot_id, request["goal_node"], t)
            step["status"] = "DONE" if request["final"] else "PENDING"
            self._save_step(task, step)
            if not request["final"]:
                self._set_status(robot_id, "WAITING", t)
            return
        if step["attempts"] < 3:
            step["status"] = "PENDING"
            self._save_step(task, step)
            return
        self._pause(task, robot_id, f"navigation failed: {result.get('failure_reason') or 'unknown'}", t)

    def _release_outside(self, robot_id: str, node: str, t: float) -> None:
        here = self.graph.nodes[node]["aisle"]
        for (owner, aisle), token in list(self._tokens.items()):
            if owner == robot_id and aisle != here:
                self.locks.release(aisle, robot_id, token, t)
                self._tokens.pop((owner, aisle), None)

    # -------------------------------------------------------- manipulation steps
    def _step_pick(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        if step.get("allocation_id"):
            allocation = self.conn.execute("SELECT state FROM order_allocations WHERE id = ?",
                                           (step["allocation_id"],)).fetchone()
            if allocation["state"] != "RESERVED":
                self._skip_pair(task, step)
                return
        if task["task_type"] == "FULFILLMENT":
            self._order_picking(step["order_id"], t)
        request = {key: step.get(key) for key in ("source", "source_kind", "marker_id", "sku_id", "tool", "grip_force",
                                                   "pick_id", "compartment")}
        product = self.conn.execute("SELECT shape, size_json, mass_kg FROM products WHERE sku_id = ?",
                                    (step["sku_id"],)).fetchone()
        request.update(attempt_no=step.get("attempts", 0) + 1, shape=product["shape"],
                       size_m=json.loads(product["size_json"]), mass_kg=product["mass_kg"])
        status = "RESTOCKING" if task["task_type"] == "REPLENISHMENT" else "PICKING"
        self._start_action(task, step, robot, "pick", request, t, status)

    def _order_picking(self, order_id: int, t: float) -> None:
        status = self.conn.execute("SELECT status FROM orders WHERE order_id = ?", (order_id,)).fetchone()[0]
        if status == "BATCHED":
            self.orders.transition(order_id, "PICKING", t=t, reason="first pick started")

    def _skip_pair(self, task: dict, step: dict) -> None:
        for other in task["plan"]["steps"]:
            if other.get("pick_id") == step["pick_id"] and other["status"] in ("PENDING", "ACTIVE"):
                other["status"] = "SKIPPED"
        self._update_task(task["task_id"], plan=task["plan"])

    def _result_pick(self, task: dict, step: dict, robot: sqlite3.Row, result: dict, t: float) -> None:
        robot_id = robot["robot_id"]
        reason = result.get("failure_reason")
        tool = result.get("tool") or step["tool"]
        grasp_attempted = result.get("grasp_attempted", result["outcome"] == "SUCCESS" or reason in (
            "GRASP_FAILED", "DROPPED"))
        source_kind = step["source_kind"]
        if grasp_attempted:
            self.events.emit("GRASP_ATTEMPT", t, robot_id=robot_id, task_id=task["task_id"], task_type=task["task_type"],
                             order_id=step.get("order_id"), sku_id=step["sku_id"], location_id=step["source"],
                             grasp_type=tool, pick_id=step["pick_id"], attempt_id=step["action_id"],
                             attempt_no=step["attempts"], outcome=result["outcome"], failure_reason=reason,
                             payload={"verification": result.get("verification"), "source_kind": source_kind})
        if result["outcome"] == "SUCCESS" and result.get("grasp_verified", True):
            gripper = f"GRIPPER:{robot_id}"
            try:
                self.inventory.move(event_id=f"pick-{step['pick_id']}", movement_type="PICK", sku_id=step["sku_id"],
                                    quantity=1, source=step["source"], destination=gripper,
                                    consume_reserved=source_kind in ("SHELF", "BIN"), task_id=task["task_id"],
                                    order_id=step.get("order_id"), actor=robot_id, t=t)
            except InventoryError as error:
                self.reconciliation.open_item("PICK_RECORD_MISMATCH", location_id=step["source"], sku_id=step["sku_id"],
                                              observed="picked", task_id=task["task_id"], robot_id=robot_id, t=t,
                                              detail={"error": str(error)})
                self._pause(task, robot_id, "picked an item the records do not hold; operator review", t)
                return
            if task["task_type"] == "REPLENISHMENT" and source_kind == "BIN":
                self._replenishment_state(task, "PICKING", t)
            step["status"] = "DONE"
            self._save_step(task, step)
            return

        if reason == "DROPPED":
            self._dropped(task, step, robot_id, t, during="pick")
            return
        if reason == "EMPTY_SLOT":
            expected = self.inventory.on_hand(step["source"], step["sku_id"]) if source_kind != "TOTE" else None
            self.reconciliation.open_item("PICK_EMPTY_SLOT", location_id=step["source"], sku_id=step["sku_id"],
                                          expected_qty=expected, observed="EMPTY", confidence=result.get("confidence"),
                                          task_id=task["task_id"], robot_id=robot_id, t=t)
            self._pick_abandoned(task, step, "item not found at the slot", t)
            return
        limit = (self.settings.max_observe_attempts if reason in ("MARKER_NOT_FOUND", "POSE_UNCERTAIN")
                 else self.settings.max_grasp_attempts)
        if (reason in RETRYABLE_PICK or result["outcome"] == "UNKNOWN") and step["attempts"] < limit:
            step["status"] = "PENDING"
            self._save_step(task, step)
            return
        self._pick_abandoned(task, step, f"pick failed: {reason or result['outcome']}", t)

    def _pick_abandoned(self, task: dict, step: dict, reason: str, t: float) -> None:
        step["status"] = "FAILED"
        step["failure_reason"] = reason
        self._save_step(task, step)
        self._skip_pair(task, step)
        if step.get("allocation_id"):
            self.orders.allocation_failed(step["allocation_id"], reason)
        if task["task_type"] == "REPLENISHMENT":
            self._replenishment_unit_failed(task, step, reason, t, lost=False, released=False)
        raise_alert(self.conn, "WARNING", "pick", f"{step['sku_id']} at {step['source']}: {reason}",
                    robot_id=task["robot_id"], task_id=task["task_id"], order_id=step.get("order_id"), t=t)

    def _dropped(self, task: dict, step: dict, robot_id: str, t: float, *, during: str) -> None:
        """Stop after a drop: the unit leaves the books pending reconciliation."""
        gripper = f"GRIPPER:{robot_id}"
        in_gripper = self.inventory.on_hand(gripper, step["sku_id"]) > 0
        if step.get("allocation_id"):
            self.orders.allocation_failed(step["allocation_id"], "item dropped")
        if task["task_type"] == "REPLENISHMENT":
            self._replenishment_unit_failed(task, step, "item dropped", t, lost=True, released=False)
        try:
            self.inventory.move(event_id=f"drop-{step['pick_id']}", movement_type="LOSS_PENDING_RECONCILIATION",
                                sku_id=step["sku_id"], quantity=1, source=gripper if in_gripper else step["source"],
                                destination=None, task_id=task["task_id"], actor=robot_id, t=t,
                                note=f"dropped during {during}; location unknown")
        except InventoryError:
            pass
        self.reconciliation.open_item("DROPPED_ITEM", location_id=step.get("source"), sku_id=step["sku_id"],
                                      observed=f"dropped during {during}", task_id=task["task_id"], robot_id=robot_id,
                                      t=t)
        step["status"] = "FAILED"
        step["failure_reason"] = "DROPPED"
        self._save_step(task, step)
        self._skip_pair(task, step)
        raise_alert(self.conn, "CRITICAL", "dropped_object",
                    f"{robot_id} dropped {step['sku_id']}; task stopped. Clear the item, then resume or abort.",
                    robot_id=robot_id, task_id=task["task_id"], t=t)
        self._pause(task, robot_id, "object dropped; waiting for operator", t)

    def _step_place(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        request = {key: step.get(key) for key in ("target_kind", "target", "compartment", "marker_id", "sku_id",
                                                   "tool", "pick_id")}
        if task["task_type"] == "REPLENISHMENT" and step["target_kind"] == "SHELF":
            self._replenishment_state(task, "PLACING", t)
        status = "RESTOCKING" if task["task_type"] == "REPLENISHMENT" else "PLACING"
        self._start_action(task, step, robot, "place", request, t, status)

    def _result_place(self, task: dict, step: dict, robot: sqlite3.Row, result: dict, t: float) -> None:
        robot_id = robot["robot_id"]
        verified = result["outcome"] == "SUCCESS" and bool(result.get("verified"))
        self.events.emit("PLACEMENT", t, robot_id=robot_id, task_id=task["task_id"], task_type=task["task_type"],
                         order_id=step.get("order_id"), sku_id=step["sku_id"], location_id=step["target"],
                         grasp_type=step["tool"], pick_id=step["pick_id"], attempt_id=step["action_id"],
                         attempt_no=step["attempts"], outcome="SUCCESS" if verified else result["outcome"],
                         failure_reason=result.get("failure_reason"),
                         payload={"target_kind": step["target_kind"], "verification": result.get("verification")})
        gripper = f"GRIPPER:{robot_id}"
        if verified:
            self.inventory.move(event_id=f"place-{step['pick_id']}", movement_type="PLACE", sku_id=step["sku_id"],
                                quantity=1, source=gripper, destination=step["target"], task_id=task["task_id"],
                                order_id=step.get("order_id"), actor=robot_id, t=t)
            if step.get("allocation_id"):
                self.orders.item_placed(step["allocation_id"])
            if task["task_type"] == "REPLENISHMENT":
                if step["target_kind"] == "TOTE":
                    self._replenishment_counts(task, in_transit=1)
                    self._replenishment_state(task, "IN_TRANSIT", t)
                else:
                    self.inventory.set_inbound(step["target"], step["sku_id"], -1)
                    self._replenishment_counts(task, in_transit=-1, completed=1)
                    self._replenishment_state(task, "VERIFYING", t)
            step["status"] = "DONE"
            self._save_step(task, step)
            return
        if result.get("item_in_gripper") and step["attempts"] < 2:
            step["status"] = "PENDING"
            self._save_step(task, step)
            return
        if result.get("item_in_gripper"):
            self.inventory.move(event_id=f"quarantine-{step['pick_id']}", movement_type="TRANSFER",
                                sku_id=step["sku_id"], quantity=1, source=gripper, destination="QUARANTINE_BIN",
                                task_id=task["task_id"], actor=robot_id, t=t,
                                note="placement failed; robot must deposit the item in quarantine")
            self.reconciliation.open_item("PLACEMENT_FAILED", location_id=step["target"], sku_id=step["sku_id"],
                                          observed="item retained", task_id=task["task_id"], robot_id=robot_id, t=t)
            self._pause(task, robot_id, "placement failed with the item still held; operator review", t)
            return
        self._dropped(task, step, robot_id, t, during="placement")

    # ------------------------------------------------------- replenishment steps
    def _replenishment_counts(self, task: dict, *, in_transit: int = 0, completed: int = 0, failed: int = 0) -> None:
        self.conn.execute("UPDATE replenishment_tasks SET in_transit_qty = MAX(0, in_transit_qty + ?), "
                          "completed_qty = completed_qty + ?, failed_qty = failed_qty + ?, updated_at = ? "
                          "WHERE task_id = ?", (in_transit, completed, failed, utc_now(), task["task_id"]))

    def _replenishment_state(self, task: dict, state: str, t: float) -> None:
        row = self.conn.execute("SELECT state FROM replenishment_tasks WHERE task_id = ?", (task["task_id"],)).fetchone()
        if row and row["state"] != state:
            self.replenishment.transition(task["task_id"], state, t=t)

    def _replenishment_unit_failed(self, task: dict, step: dict, reason: str, t: float, *, lost: bool,
                                   released: bool) -> None:
        """Account for one unit that will not reach the shelf.

        The unit's destination capacity is returned. A unit that failed at the
        source bin also returns its source reservation (unless the caller did)
        and cancels one tote-to-shelf transfer. A unit already in the tote stays
        in transit unless it was lost, and the task then ends in reconciliation.
        """
        row = self.conn.execute("SELECT destination_location FROM replenishment_tasks WHERE task_id = ?",
                                (task["task_id"],)).fetchone()
        self.inventory.set_inbound(row["destination_location"], step["sku_id"], -1)
        if step["source_kind"] == "BIN":
            self._replenishment_counts(task, failed=1)
            if not released:
                lot = self.conn.execute("SELECT lot FROM inventory_balances WHERE location_id = ? AND sku_id = ? "
                                        "AND reserved > 0 LIMIT 1", (step["source"], step["sku_id"])).fetchone()
                if lot:
                    self.inventory.release(step["source"], step["sku_id"], lot["lot"], 1)
            self._drop_last_destination_pair(task)
        else:
            self._replenishment_counts(task, in_transit=-1 if lost else 0, failed=1)

    def _drop_last_destination_pair(self, task: dict) -> None:
        """A source unit failed, so one tote-to-shelf transfer is no longer needed."""
        for step in reversed(task["plan"]["steps"]):
            if step["op"] == "pick" and step.get("source_kind") == "TOTE" and step["status"] == "PENDING":
                self._skip_pair(task, step)
                return

    def _step_observe(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        request = {key: step.get(key) for key in ("location_id", "marker_id", "mode")}
        status = "RESTOCKING" if task["task_type"] == "REPLENISHMENT" else "AUDITING"
        self._start_action(task, step, robot, "observe", request, t, status)

    def _result_observe(self, task: dict, step: dict, robot: sqlite3.Row, result: dict, t: float) -> None:
        if result["outcome"] != "SUCCESS" and step["attempts"] < self.settings.max_observe_attempts:
            step["status"] = "PENDING"
            self._save_step(task, step)
            return
        if step.get("mode") == "VERIFY_FREE_SPACE":
            free = result.get("free_positions")
            needed = sum(1 for other in task["plan"]["steps"] if other["op"] == "place"
                         and other.get("target_kind") == "SHELF" and other["status"] == "PENDING")
            if result["outcome"] != "SUCCESS" or free is None or free < 1:
                self.reconciliation.open_item("DESTINATION_OCCUPIED", location_id=step["location_id"],
                                              observed=f"free positions: {free}", task_id=task["task_id"],
                                              robot_id=robot["robot_id"], t=t)
                self._pause(task, robot["robot_id"], "destination slot has no free position; stock stays in the tote", t)
                return
            if free < needed:
                raise_alert(self.conn, "WARNING", "replenishment", f"{step['location_id']} has room for {free} of "
                            f"{needed} units; the rest stay in transit for review", task_id=task["task_id"], t=t)
        step["status"] = "DONE"
        step["observation"] = {key: result.get(key) for key in ("classification", "confidence", "free_positions")}
        self._save_step(task, step)

    def _step_finish_replenishment(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        task_id = step["replenishment_task"]
        with transaction(self.conn):
            row = self.conn.execute("SELECT * FROM replenishment_tasks WHERE task_id = ?", (task_id,)).fetchone()
            in_tote = self.inventory.on_hand(task["plan"]["tote"], row["sku_id"])
            if in_tote:
                state, reason = "RECONCILIATION_REQUIRED", f"{in_tote} units remain in transit in the tote"
                self.reconciliation.open_item("TRANSFER_INCOMPLETE", location_id=task["plan"]["tote"],
                                              sku_id=row["sku_id"], expected_qty=in_tote, task_id=task_id,
                                              robot_id=robot["robot_id"], t=t)
            elif row["completed_qty"] == row["requested_qty"]:
                state, reason = "COMPLETED", None
            elif row["completed_qty"]:
                state, reason = "PARTIAL", f"{row['completed_qty']} of {row['requested_qty']} placed"
            else:
                state, reason = "FAILED", "no units placed"
            self.replenishment.release_remaining(task_id)
            self.replenishment.transition(task_id, state, t=t, failure_reason=reason)
        step["status"] = "DONE"
        self._save_step(task, step)

    # ----------------------------------------------------------- other steps
    def _step_audit(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        request = {"location_id": step["location_id"], "marker_id": step["marker_id"], "mode": "VERIFY_STOCK"}
        self._start_action(task, step, robot, "observe", request, t, "AUDITING")

    def _result_audit(self, task: dict, step: dict, robot: sqlite3.Row, result: dict, t: float) -> None:
        classification = result.get("classification") if result["outcome"] == "SUCCESS" else "SENSOR_FAILURE"
        if classification not in ("EMPTY", "OCCUPIED", "UNCERTAIN", "SENSOR_FAILURE"):
            classification = "UNCERTAIN"
        action = self.reconciliation.apply_observation(
            location_id=step["location_id"], classification=classification,
            confidence=float(result.get("confidence") or 0.0), robot_id=robot["robot_id"], task_id=task["task_id"], t=t)
        step["status"] = "DONE"
        step["result"] = {"classification": classification, **action}
        self._save_step(task, step)

    def _step_handover(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        robot_id = robot["robot_id"]
        if step["status"] == "PENDING":
            with transaction(self.conn):
                for order_id in step["orders"]:
                    order = self.conn.execute("SELECT * FROM orders WHERE order_id = ?", (order_id,)).fetchone()
                    picked = self.conn.execute("SELECT COALESCE(SUM(picked_qty), 0) FROM order_items WHERE order_id = ?",
                                               (order_id,)).fetchone()[0]
                    if order["status"] in ("BATCHED", "PICKING") and picked == 0:
                        self.orders.release_allocations(order_id)
                        if order["status"] == "BATCHED":
                            self.orders.transition(order_id, "PICKING", t=t, reason="batch reached the counter")
                        self.orders.transition(order_id, "FAILED", t=t, reason="no items could be picked")
                    elif order["status"] in ("BATCHED", "PICKING"):
                        if order["status"] == "BATCHED":
                            self.orders.transition(order_id, "PICKING", t=t)
                        self.orders.release_allocations(order_id)
                        self.orders.transition(order_id, "READY_AT_COUNTER", t=t, reason=f"at {step['dispatch_bay']}")
                step["status"] = "ACTIVE"
                step["arrived_t"] = t
                self._save_step(task, step)
            self._set_status(robot_id, "WAITING", t)
            return
        waiting = []
        for order_id in step["orders"]:
            slot = self.conn.execute("SELECT assigned_crate_slot FROM orders WHERE order_id = ?",
                                     (order_id,)).fetchone()[0]
            if slot and self.inventory.on_hand(f"TOTE:{robot_id}:{slot}") > 0:
                waiting.append(order_id)
        if not waiting:
            step["status"] = "DONE"
            self._save_step(task, step)
        elif t - step.get("arrived_t", t) > self.settings.handover_timeout_s:
            raise_alert(self.conn, "WARNING", "handover", f"{robot_id} has waited at {step['dispatch_bay']} for "
                        f"{t - step['arrived_t']:.0f} s; unload the tote", robot_id=robot_id, task_id=task["task_id"],
                        t=t, dedupe_key=f"handover-{task['task_id']}")

    def _step_dock(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        self._start_action(task, step, robot, "dock", {"station": step["station"], "goal": self.node_poses.get(step["node"])},
                           t, "DOCKING")

    def _result_dock(self, task: dict, step: dict, robot: sqlite3.Row, result: dict, t: float) -> None:
        if result["outcome"] == "SUCCESS":
            self.conn.execute("UPDATE robots SET current_node = ? WHERE robot_id = ?", (step["node"], robot["robot_id"]))
            step["status"] = "DONE"
            self._save_step(task, step)
            self.events.emit("DOCKED", t, robot_id=robot["robot_id"], task_id=task["task_id"], state=step["station"])
        elif step["attempts"] < 3:
            step["status"] = "PENDING"
            self._save_step(task, step)
        else:
            self._pause(task, robot["robot_id"], f"docking failed: {result.get('failure_reason')}", t)

    def _step_charge(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        self._set_status(robot["robot_id"], "CHARGING", t)
        if not robot["charging"] and step.get("since_t") is None:
            step["since_t"] = t
            self._save_step(task, step)
        if robot["charging"] and self.battery.charged(robot["battery_pct"]):
            step["status"] = "DONE"
            self._save_step(task, step)
        elif not robot["charging"] and t - (step.get("since_t") or t) > 30:
            raise_alert(self.conn, "WARNING", "charging", f"{robot['robot_id']} is docked but not charging",
                        robot_id=robot["robot_id"], t=t, dedupe_key=f"not-charging-{robot['robot_id']}")

    def _step_undock(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        self._start_action(task, step, robot, "undock", {"goal": self.node_poses.get(step["node"])}, t, "DOCKING")

    def _result_undock(self, task: dict, step: dict, robot: sqlite3.Row, result: dict, t: float) -> None:
        if result["outcome"] == "SUCCESS":
            self.conn.execute("UPDATE robots SET current_node = ? WHERE robot_id = ?", (step["node"], robot["robot_id"]))
            step["status"] = "DONE"
            self._save_step(task, step)
        elif step["attempts"] < 3:
            step["status"] = "PENDING"
            self._save_step(task, step)
        else:
            self._pause(task, robot["robot_id"], "undocking failed", t)

    def _step_explore(self, task: dict, step: dict, robot: sqlite3.Row, t: float) -> None:
        self._start_action(task, step, robot, "explore", {"max_duration_s": step["max_duration_s"]}, t, "MAPPING")

    def _result_explore(self, task: dict, step: dict, robot: sqlite3.Row, result: dict, t: float) -> None:
        step["status"] = "DONE"
        step["result"] = {key: result.get(key) for key in ("coverage_m2", "frontiers_remaining", "unreachable_regions",
                                                            "markers_observed", "failure_reason")}
        self._save_step(task, step)
        if result.get("unreachable_regions"):
            raise_alert(self.conn, "INFO", "mapping", f"Exploration left {len(result['unreachable_regions'])} "
                        "unreachable or unsafe regions; review the map before approval", robot_id=robot["robot_id"], t=t)

    # ------------------------------------------------------------- completion
    def _pause(self, task: dict, robot_id: str, reason: str, t: float) -> None:
        self._update_task(task["task_id"], state="WAITING", failure_reason=reason)
        self._set_status(robot_id, "WAITING", t)
        raise_alert(self.conn, "WARNING", "task", f"{task['task_id']} paused: {reason}", robot_id=robot_id,
                    task_id=task["task_id"], t=t, dedupe_key=f"pause-{task['task_id']}-{reason}")
        self.events.emit("TASK_STATE", t, task_id=task["task_id"], task_type=task["task_type"], robot_id=robot_id,
                         state="WAITING", failure_reason=reason)

    def _complete_task(self, task: dict, t: float) -> None:
        steps = task["plan"]["steps"]
        failed = any(step["status"] == "FAILED" for step in steps)
        state = "PARTIAL" if failed else "COMPLETED"
        if task["task_type"] == "FULFILLMENT":
            partial = self.conn.execute(
                f"SELECT COUNT(*) FROM orders WHERE order_id IN ({','.join('?' * len(task['plan']['orders']))}) "
                f"AND (partial = 1 OR status = 'FAILED')", task["plan"]["orders"]).fetchone()[0]
            state = "PARTIAL" if partial else state
        with transaction(self.conn):
            self._update_task(task["task_id"], state=state, finished_t=t, step_index=len(steps))
            self.conn.execute("UPDATE robots SET current_task_id = NULL WHERE robot_id = ? AND current_task_id = ?",
                              (task["robot_id"], task["task_id"]))
        self._set_status(task["robot_id"], "IDLE", t)
        self.events.emit("TASK_STATE", t, task_id=task["task_id"], task_type=task["task_type"],
                         robot_id=task["robot_id"], state=state, value=t - (task["started_t"] or t))

    def abort_task(self, task_id: str, *, actor: str, t: float) -> str:
        """Skip the remaining work safely. Picked customer items still go to the counter."""
        task = self._task(task_id)
        if task["state"] in TERMINAL_TASK:
            raise ValueError(f"task is already {task['state']}")
        robot_id = task["robot_id"]
        inflight = self._inflight.get(robot_id) if robot_id else None
        if inflight and inflight["task_id"] == task_id:
            if inflight["action"] in ("pick", "place"):
                raise ValueError("a grasp or placement is in progress; abort after it finishes")
            self.adapter.cancel(robot_id, inflight["action_id"])
            self._finish_inflight(inflight, {"outcome": "CANCELLED", "failure_reason": "aborted"}, t)
            task = self._task(task_id)
        with transaction(self.conn):
            for step in task["plan"]["steps"]:
                if step["status"] not in ("PENDING", "ACTIVE"):
                    continue
                if step["op"] == "pick" and step.get("allocation_id"):
                    self.orders.allocation_failed(step["allocation_id"], f"task aborted by {actor}")
                if step["op"] in ("pick", "place", "observe", "audit", "explore", "charge"):
                    step["status"] = "SKIPPED"
            self._update_task(task_id, plan=task["plan"], state="ACTIVE", failure_reason=None)
            if task["task_type"] == "REPLENISHMENT":
                self.conn.execute("UPDATE replenishment_tasks SET failure_reason = ? WHERE task_id = ?",
                                  (f"aborted by {actor}", task_id))
            audit(self.conn, actor, "abort_task", task_id)
        if robot_id and self.fleet.get(robot_id)["status"] == "OFFLINE":
            return "aborted; the robot is offline, so its remaining steps run when it reconnects"
        return "aborted; remaining navigation and handover steps continue"

    def _robot_lost(self, robot_id: str, t: float) -> None:
        inflight = self._inflight.get(robot_id)
        if inflight:
            self._finish_inflight(inflight, {"outcome": "UNKNOWN", "failure_reason": "COMMUNICATION_LOST"}, t)
        robot = self.fleet.get(robot_id)
        if robot["current_task_id"]:
            self._update_task(robot["current_task_id"], state="WAITING")
