"""Autonomous shelf replenishment (specification section 16.4).

Quantity rule::

    need      = target - on_hand - inbound
    quantity  = clamp(min(need, robot-accessible reserve, free shelf capacity), >= 0)
    shortage  = what the reserve could not cover

Example from the specification: on hand 3, reorder point 4, target 10,
reserve 5, nothing inbound -> schedule 5 (not 7) and report a shortage of 2.

Creating a task atomically reserves the source units and the destination
capacity; a partial unique index rejects a second active task for the same
slot and SKU, so duplicate submissions return the existing task.
"""

from __future__ import annotations

import sqlite3

from .database import REPLENISHMENT_TERMINAL, raise_alert, transaction, utc_now
from .events import EventSink, new_id
from .inventory_manager import InventoryManager

TRIGGER_PRIORITY = {"PRIORITY": 30, "MANUAL": 20, "NIGHT_SHIFT": 10, "AUTOMATIC": 10}


def replenishment_quantity(on_hand: int, target: int, inbound: int, available_reserve: int,
                           free_capacity: int) -> tuple[int, int]:
    """Return (quantity to schedule, shortage the reserve cannot cover)."""
    need = max(0, target - on_hand - inbound)
    quantity = max(0, min(need, available_reserve, free_capacity))
    shortage = max(0, min(need, free_capacity) - available_reserve)
    return quantity, shortage


class ReplenishmentScheduler:
    def __init__(self, conn: sqlite3.Connection, inventory: InventoryManager, events: EventSink | None = None, *,
                 max_units_per_trip: int = 6):
        self.conn = conn
        self.inventory = inventory
        self.events = events
        self.max_units_per_trip = max_units_per_trip

    def active_task(self, destination: str, sku_id: str) -> sqlite3.Row | None:
        marks = ",".join("?" * len(REPLENISHMENT_TERMINAL))
        return self.conn.execute(
            f"SELECT * FROM replenishment_tasks WHERE destination_location = ? AND sku_id = ? AND state NOT IN ({marks})",
            (destination, sku_id, *REPLENISHMENT_TERMINAL)).fetchone()

    def source_bins(self, sku_id: str) -> list[sqlite3.Row]:
        """Robot-accessible replenishment bins holding unreserved units, FEFO-first."""
        return self.conn.execute(
            "SELECT b.location_id, SUM(b.on_hand - b.reserved) AS free, MIN(b.expiry) AS expiry "
            "FROM inventory_balances b JOIN storage_locations l ON l.location_id = b.location_id "
            "WHERE b.sku_id = ? AND l.location_type = 'REPLENISHMENT_BIN' AND l.enabled = 1 "
            "GROUP BY b.location_id HAVING free > 0 ORDER BY expiry IS NULL, expiry, free DESC, b.location_id",
            (sku_id,)).fetchall()

    def bulk_reserve(self, sku_id: str) -> int:
        return self.conn.execute(
            "SELECT COALESCE(SUM(b.on_hand - b.reserved), 0) FROM inventory_balances b JOIN storage_locations l "
            "ON l.location_id = b.location_id WHERE b.sku_id = ? AND l.location_type IN ('RESERVE_BIN', 'RECEIVING')",
            (sku_id,)).fetchone()[0]

    def plan(self, destination: str) -> dict:
        """Compute what a refill of ``destination`` would schedule, without reserving."""
        slot = self.inventory.slot_state(destination)
        if not slot["sku_id"]:
            raise ValueError(f"{destination} has no slot policy (no permitted SKU)")
        bins = self.source_bins(slot["sku_id"])
        reserve = sum(row["free"] for row in bins)
        free_capacity = max(0, slot["capacity"] - slot["on_hand"] - slot["inbound"])
        quantity, shortage = replenishment_quantity(slot["on_hand"], slot["target_qty"], slot["inbound"], reserve,
                                                    free_capacity)
        best = bins[0] if bins else None
        trip = min(quantity, best["free"] if best else 0, self.max_units_per_trip)
        return {"destination": destination, "sku_id": slot["sku_id"], "on_hand": slot["on_hand"],
                "reserved": slot["reserved"], "inbound": slot["inbound"], "reorder_point": slot["reorder_point"],
                "target": slot["target_qty"], "capacity": slot["capacity"], "available_reserve": reserve,
                "free_capacity": free_capacity, "quantity": quantity, "trip_quantity": trip, "shortage": shortage,
                "source": best["location_id"] if best else None, "bulk_reserve": self.bulk_reserve(slot["sku_id"])}

    def create(self, destination: str, *, trigger: str, t: float | None, requested_by: str = "scheduler",
               request_key: str | None = None, priority: int | None = None) -> dict:
        """Create and reserve a replenishment task. Idempotent per slot and request key."""
        with transaction(self.conn):
            if request_key:
                existing = self.conn.execute("SELECT * FROM replenishment_tasks WHERE request_key = ?",
                                             (request_key,)).fetchone()
                if existing:
                    return {"created": False, "duplicate": True, "task": dict(existing)}
            plan = self.plan(destination)
            active = self.active_task(destination, plan["sku_id"])
            if active:
                return {"created": False, "duplicate": True, "task": dict(active), "plan": plan}
            if plan["trip_quantity"] <= 0:
                reason = ("shelf is full" if plan["free_capacity"] == 0 else
                          "no robot-accessible reserve stock" if plan["available_reserve"] == 0 else "nothing needed")
                if plan["available_reserve"] == 0 and plan["shortage"] > 0:
                    staged = (f"; {plan['bulk_reserve']} units are in reserve storage, stage them into a "
                              "replenishment bin" if plan["bulk_reserve"] else "; record a receipt")
                    raise_alert(self.conn, "WARNING", "replenishment",
                                f"{plan['sku_id']} for {destination}: no robot-accessible reserve{staged}", t=t,
                                dedupe_key=f"no-reserve-{plan['sku_id']}")
                return {"created": False, "duplicate": False, "reason": reason, "plan": plan}
            task_id = new_id("rpl")
            quantity = plan["trip_quantity"]
            legs = self.inventory.reserve(plan["source"], plan["sku_id"], quantity)
            self.inventory.set_inbound(destination, plan["sku_id"], quantity)
            now = utc_now()
            weight = TRIGGER_PRIORITY[trigger] if priority is None else priority
            self.conn.execute(
                "INSERT INTO replenishment_tasks (task_id, source_location, destination_location, sku_id, lot, "
                "requested_qty, shortage_qty, priority, trigger, state, request_key, requested_by, created_at, "
                "updated_at, created_t) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, 'RESERVED', ?, ?, ?, ?, ?)",
                (task_id, plan["source"], destination, plan["sku_id"], legs[0][0] if len(legs) == 1 else None, quantity,
                 plan["shortage"], weight, trigger, request_key, requested_by, now, now, t))
            self.conn.execute(
                "INSERT INTO tasks (task_id, task_type, state, priority, plan_json, created_t, created_at, updated_at) "
                "VALUES (?, 'REPLENISHMENT', 'QUEUED', ?, '{}', ?, ?, ?)", (task_id, weight, t, now, now))
            if plan["shortage"]:
                raise_alert(self.conn, "WARNING", "replenishment",
                            f"{destination}: scheduled {quantity} of {plan['sku_id']}, shortage {plan['shortage']}",
                            task_id=task_id, t=t, dedupe_key=f"shortage-{destination}")
        if self.events is not None and t is not None:
            self.events.emit("REPLENISHMENT_STATE", t, task_id=task_id, task_type="REPLENISHMENT", sku_id=plan["sku_id"],
                             location_id=destination, state="RESERVED", value=quantity,
                             payload={"trigger": trigger, "shortage": plan["shortage"], "source": plan["source"]})
        return {"created": True, "duplicate": False, "task_id": task_id, "quantity": quantity, "plan": plan}

    def scan(self, t: float | None, *, trigger: str = "AUTOMATIC") -> list[dict]:
        """Create tasks for every slot at or below its reorder point."""
        rows = self.conn.execute(
            "SELECT p.location_id, p.reorder_point, COALESCE(SUM(b.on_hand - b.reserved), 0) AS available "
            "FROM slot_policies p JOIN storage_locations l ON l.location_id = p.location_id "
            "LEFT JOIN inventory_balances b ON b.location_id = p.location_id AND b.sku_id = p.sku_id "
            "WHERE l.enabled = 1 GROUP BY p.location_id HAVING available <= p.reorder_point "
            "ORDER BY available, p.location_id").fetchall()
        created = []
        for row in rows:
            result = self.create(row["location_id"], trigger=trigger, t=t)
            if result["created"]:
                created.append(result)
        return created

    def transition(self, task_id: str, state: str, *, t: float | None, **fields) -> None:
        fields.update(state=state, updated_at=utc_now())
        if state in REPLENISHMENT_TERMINAL:
            fields["completed_t"] = t
        assignments = ", ".join(f"{key} = ?" for key in fields)
        self.conn.execute(f"UPDATE replenishment_tasks SET {assignments} WHERE task_id = ?", (*fields.values(), task_id))
        if self.events is not None and t is not None:
            row = self.conn.execute("SELECT * FROM replenishment_tasks WHERE task_id = ?", (task_id,)).fetchone()
            self.events.emit("REPLENISHMENT_STATE", t, task_id=task_id, task_type="REPLENISHMENT", sku_id=row["sku_id"],
                             location_id=row["destination_location"], state=state, value=row["completed_qty"],
                             robot_id=row["robot_id"], failure_reason=row["failure_reason"])

    def release_remaining(self, task_id: str) -> None:
        """Return unused source reservations and destination capacity of a finished task."""
        row = self.conn.execute("SELECT * FROM replenishment_tasks WHERE task_id = ?", (task_id,)).fetchone()
        unused = row["requested_qty"] - row["completed_qty"] - row["failed_qty"] - row["in_transit_qty"]
        if unused > 0:
            remaining = unused
            for balance in self.conn.execute("SELECT * FROM inventory_balances WHERE location_id = ? AND sku_id = ? "
                                             "AND reserved > 0", (row["source_location"], row["sku_id"])).fetchall():
                take = min(balance["reserved"], remaining)
                self.inventory.release(row["source_location"], row["sku_id"], balance["lot"], take)
                remaining -= take
                if remaining == 0:
                    break
        # Failed units returned their destination capacity when they failed.
        outstanding = row["requested_qty"] - row["completed_qty"] - row["failed_qty"]
        if outstanding > 0:
            self.inventory.set_inbound(row["destination_location"], row["sku_id"], -outstanding)

    def cancel(self, task_id: str, *, actor: str, t: float | None) -> None:
        with transaction(self.conn):
            row = self.conn.execute("SELECT * FROM replenishment_tasks WHERE task_id = ?", (task_id,)).fetchone()
            if row is None:
                raise KeyError(task_id)
            if row["state"] not in ("QUEUED", "RESERVED"):
                raise ValueError(f"task is {row['state']}; only queued tasks can be cancelled, active ones "
                                 "finish their current unit first")
            self.release_remaining(task_id)
            self.transition(task_id, "CANCELLED", t=t, failure_reason=f"cancelled by {actor}")
            self.conn.execute("UPDATE tasks SET state = 'CANCELLED', finished_t = ?, updated_at = ? WHERE task_id = ?",
                              (t, utc_now(), task_id))
