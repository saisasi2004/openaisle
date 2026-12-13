"""Customer orders: creation with atomic allocation, status transitions, pickup.

An order is accepted only if every line can be reserved against sellable
shelf stock in the same transaction that inserts it, so two concurrent
customers cannot both be promised the last unit.
"""

from __future__ import annotations

import secrets
import sqlite3

from .database import transaction, utc_now
from .events import EventSink
from .inventory_manager import InventoryManager

TRANSITIONS = {
    "PENDING": {"ALLOCATED", "CANCELLED", "FAILED"},
    "ALLOCATED": {"BATCHED", "CANCELLED", "FAILED"},
    "BATCHED": {"PICKING", "ALLOCATED", "CANCELLED", "FAILED"},
    "PICKING": {"READY_AT_COUNTER", "FAILED"},
    "READY_AT_COUNTER": {"COMPLETED", "FAILED"},
    "COMPLETED": set(),
    "FAILED": set(),
    "CANCELLED": set(),
}
PROGRESS = ["ALLOCATED", "BATCHED", "PICKING", "READY_AT_COUNTER", "COMPLETED"]


class OrderError(ValueError):
    def __init__(self, message: str, details: dict | None = None):
        super().__init__(message)
        self.details = details or {}


class OrderManager:
    def __init__(self, conn: sqlite3.Connection, inventory: InventoryManager, events: EventSink | None = None, *,
                 max_lines: int = 8, max_units_per_line: int = 4, max_units_per_order: int = 6):
        self.conn = conn
        self.inventory = inventory
        self.events = events
        self.max_lines = max_lines
        self.max_units_per_line = max_units_per_line
        self.max_units_per_order = max_units_per_order

    # Creation -----------------------------------------------------------------
    def create_order(self, customer_name: str, items: list[dict], *, t: float | None = None,
                     priority: int = 0) -> dict:
        name = (customer_name or "").strip()
        if not name or len(name) > 80:
            raise OrderError("customer_name must be 1 to 80 characters")
        merged: dict[str, int] = {}
        for item in items or []:
            sku, quantity = item.get("sku_id"), item.get("quantity")
            if not isinstance(sku, str) or type(quantity) is not int or quantity <= 0:
                raise OrderError("each item needs a sku_id and a positive integer quantity")
            merged[sku] = merged.get(sku, 0) + quantity
        if not merged:
            raise OrderError("an order needs at least one item")
        if len(merged) > self.max_lines:
            raise OrderError(f"at most {self.max_lines} different products per order")
        too_many = {sku: qty for sku, qty in merged.items() if qty > self.max_units_per_line}
        if too_many:
            raise OrderError(f"at most {self.max_units_per_line} units of one product per order", {"lines": too_many})
        if sum(merged.values()) > self.max_units_per_order:
            raise OrderError(f"an order must fit one tote compartment ({self.max_units_per_order} units)")

        access_code = secrets.token_urlsafe(9)
        pickup_code = f"{secrets.randbelow(10**6):06d}"
        with transaction(self.conn):
            known = {row[0] for row in self.conn.execute(
                f"SELECT sku_id FROM products WHERE active = 1 AND sku_id IN ({','.join('?' * len(merged))})",
                list(merged))}
            unknown = sorted(set(merged) - known)
            if unknown:
                raise OrderError("unknown or inactive products", {"unknown": unknown})
            available = self.inventory.sellable()
            shortages = {sku: {"requested": qty, "available": available.get(sku, 0)}
                         for sku, qty in merged.items() if available.get(sku, 0) < qty}
            if shortages:
                raise OrderError("insufficient sellable stock", {"shortages": shortages})
            now = utc_now()
            order_id = self.conn.execute(
                "INSERT INTO orders (customer_name, access_code, pickup_code, status, priority, created_at, created_t, "
                "updated_at) VALUES (?, ?, ?, 'PENDING', ?, ?, ?, ?)",
                (name, access_code, pickup_code, priority, now, t, now)).lastrowid
            self._history(order_id, None, "PENDING", t, "created")
            for sku, quantity in sorted(merged.items()):
                item_id = self.conn.execute("INSERT INTO order_items (order_id, sku_id, quantity, item_status) "
                                            "VALUES (?, ?, ?, 'RESERVED')", (order_id, sku, quantity)).lastrowid
                self._allocate(item_id, sku, quantity)
            self._set_status(order_id, "PENDING", "ALLOCATED", t, "stock reserved")
        if self.events is not None and t is not None:
            self.events.emit("ORDER_STATE", t, order_id=order_id, state="PENDING")
            self.events.emit("ORDER_STATE", t, order_id=order_id, state="ALLOCATED")
        return {"order_id": order_id, "access_code": access_code, "pickup_code": pickup_code, "status": "ALLOCATED"}

    def _allocate(self, item_id: int, sku: str, quantity: int) -> None:
        slots = self.conn.execute(
            "SELECT b.location_id, SUM(b.on_hand - b.reserved) AS free FROM inventory_balances b "
            "JOIN storage_locations l ON l.location_id = b.location_id "
            "WHERE b.sku_id = ? AND l.location_type = 'SHELF_SLOT' AND l.enabled = 1 "
            "GROUP BY b.location_id HAVING free > 0 ORDER BY free DESC, b.location_id", (sku,)).fetchall()
        remaining = quantity
        for slot in slots:
            take = min(slot["free"], remaining)
            for lot, qty in self.inventory.reserve(slot["location_id"], sku, take):
                self.conn.execute("INSERT INTO order_allocations (order_item_id, location_id, sku_id, lot, quantity) "
                                  "VALUES (?, ?, ?, ?, ?)", (item_id, slot["location_id"], sku, lot, qty))
            remaining -= take
            if remaining == 0:
                return
        raise OrderError("insufficient sellable stock", {"shortages": {sku: {"requested": quantity}}})

    # Transitions ----------------------------------------------------------------
    def _history(self, order_id: int, from_status, to_status: str, t, reason: str | None) -> None:
        self.conn.execute("INSERT INTO order_status_history (order_id, from_status, to_status, t, created_at, reason) "
                          "VALUES (?, ?, ?, ?, ?, ?)", (order_id, from_status, to_status, t, utc_now(), reason))

    def _set_status(self, order_id: int, current: str, target: str, t, reason: str | None) -> None:
        if target not in TRANSITIONS[current]:
            raise OrderError(f"order {order_id} cannot move from {current} to {target}")
        updates = {"status": target, "updated_at": utc_now()}
        if target == "PICKING":
            updates["fulfillment_started_t"] = t
        elif target == "READY_AT_COUNTER":
            updates["ready_t"] = t
        elif target in ("COMPLETED", "FAILED", "CANCELLED"):
            updates["completed_t"] = t
            updates["completed_at"] = utc_now()
            if target == "FAILED":
                updates["failure_reason"] = reason
        assignments = ", ".join(f"{column} = ?" for column in updates)
        self.conn.execute(f"UPDATE orders SET {assignments} WHERE order_id = ?", (*updates.values(), order_id))
        self._history(order_id, current, target, t, reason)

    def transition(self, order_id: int, target: str, *, t: float | None = None, reason: str | None = None,
                   **fields) -> None:
        with transaction(self.conn):
            row = self.conn.execute("SELECT status FROM orders WHERE order_id = ?", (order_id,)).fetchone()
            if row is None:
                raise OrderError(f"unknown order {order_id}")
            self._set_status(order_id, row["status"], target, t, reason)
            if fields:
                assignments = ", ".join(f"{column} = ?" for column in fields)
                self.conn.execute(f"UPDATE orders SET {assignments} WHERE order_id = ?", (*fields.values(), order_id))
        if self.events is not None and t is not None:
            self.events.emit("ORDER_STATE", t, order_id=order_id, state=target, failure_reason=reason
                             if target == "FAILED" else None)

    def cancel(self, order_id: int, *, actor: str, t: float | None = None, access_code: str | None = None) -> None:
        with transaction(self.conn):
            row = self.conn.execute("SELECT status, access_code FROM orders WHERE order_id = ?", (order_id,)).fetchone()
            if row is None or (access_code is not None and not secrets.compare_digest(access_code, row["access_code"])):
                raise OrderError("order not found")
            if row["status"] not in ("PENDING", "ALLOCATED"):
                raise OrderError(f"order is {row['status']} and can no longer be cancelled")
            self.release_allocations(order_id)
            self.conn.execute("UPDATE order_items SET item_status = 'CANCELLED' WHERE order_id = ?", (order_id,))
            self._set_status(order_id, row["status"], "CANCELLED", t, f"cancelled by {actor}")
        if self.events is not None and t is not None:
            self.events.emit("ORDER_STATE", t, order_id=order_id, state="CANCELLED")

    def release_allocations(self, order_id: int) -> None:
        rows = self.conn.execute(
            "SELECT a.* FROM order_allocations a JOIN order_items i ON i.id = a.order_item_id "
            "WHERE i.order_id = ? AND a.state = 'RESERVED'", (order_id,)).fetchall()
        for row in rows:
            self.inventory.release(row["location_id"], row["sku_id"], row["lot"], row["quantity"] - row["picked_qty"])
            self.conn.execute("UPDATE order_allocations SET state = 'RELEASED' WHERE id = ?", (row["id"],))

    # Pick progress ----------------------------------------------------------------
    def allocation_failed(self, allocation_id: int, reason: str) -> None:
        """Release an allocation's unpicked units and mark its line short."""
        with transaction(self.conn):
            row = self.conn.execute("SELECT * FROM order_allocations WHERE id = ?", (allocation_id,)).fetchone()
            remaining = row["quantity"] - row["picked_qty"]
            if remaining > 0 and row["state"] == "RESERVED":
                self.inventory.release(row["location_id"], row["sku_id"], row["lot"], remaining)
            self.conn.execute("UPDATE order_allocations SET state = 'FAILED' WHERE id = ?", (allocation_id,))
            item = self.conn.execute("SELECT * FROM order_items WHERE id = ?", (row["order_item_id"],)).fetchone()
            status = "UNAVAILABLE" if item["picked_qty"] == 0 else "PARTIAL"
            self.conn.execute("UPDATE order_items SET item_status = ?, failure_reason = ? WHERE id = ?",
                              (status, reason, item["id"]))
            self.conn.execute("UPDATE orders SET partial = 1, updated_at = ? WHERE order_id = ?",
                              (utc_now(), item["order_id"]))

    def item_placed(self, allocation_id: int, quantity: int = 1) -> None:
        with transaction(self.conn):
            row = self.conn.execute("SELECT * FROM order_allocations WHERE id = ?", (allocation_id,)).fetchone()
            picked = row["picked_qty"] + quantity
            self.conn.execute("UPDATE order_allocations SET picked_qty = ?, state = ? WHERE id = ?",
                              (picked, "PICKED" if picked >= row["quantity"] else "RESERVED", allocation_id))
            item = self.conn.execute("SELECT * FROM order_items WHERE id = ?", (row["order_item_id"],)).fetchone()
            total = item["picked_qty"] + quantity
            self.conn.execute("UPDATE order_items SET picked_qty = ?, item_status = ? WHERE id = ?",
                              (total, "PICKED" if total >= item["quantity"] else "PICKING", item["id"]))

    # Handover -------------------------------------------------------------------------
    def confirm_pickup(self, order_id: int, pickup_code: str, *, actor: str, t: float | None = None) -> dict:
        """Hand an order to the customer, moving its units out of the store."""
        with transaction(self.conn):
            order = self.conn.execute("SELECT * FROM orders WHERE order_id = ?", (order_id,)).fetchone()
            if order is None or not secrets.compare_digest(str(pickup_code), order["pickup_code"]):
                raise OrderError("order not found or pickup code incorrect")
            if order["status"] != "READY_AT_COUNTER":
                raise OrderError(f"order is {order['status']}, not ready for pickup")
            location = self._order_location(order)
            for row in self.conn.execute("SELECT sku_id, SUM(on_hand) AS qty FROM inventory_balances "
                                         "WHERE location_id = ? GROUP BY sku_id", (location,)).fetchall():
                if row["qty"]:
                    self.inventory.move(event_id=f"handover-{order_id}-{row['sku_id']}", movement_type="HANDOVER",
                                        sku_id=row["sku_id"], quantity=row["qty"], source=location, destination=None,
                                        order_id=order_id, actor=actor, t=t, consume_reserved=True)
            self._set_status(order_id, "READY_AT_COUNTER", "COMPLETED", t, f"picked up ({actor})")
        if self.events is not None and t is not None:
            self.events.emit("ORDER_STATE", t, order_id=order_id, state="COMPLETED")
        return {"order_id": order_id, "status": "COMPLETED"}

    def unload_to_bay(self, order_id: int, *, actor: str, t: float | None = None) -> str:
        """Operator moves an order from the robot's tote compartment to its dispatch bay."""
        with transaction(self.conn):
            order = self.conn.execute("SELECT * FROM orders WHERE order_id = ?", (order_id,)).fetchone()
            if order is None or order["status"] != "READY_AT_COUNTER":
                raise OrderError("only orders waiting at the counter can be unloaded")
            if not order["assigned_robot_id"] or not order["dispatch_bay"]:
                raise OrderError("order has no tote compartment or dispatch bay")
            compartment = f"TOTE:{order['assigned_robot_id']}:{order['assigned_crate_slot']}"
            for row in self.conn.execute("SELECT sku_id, SUM(on_hand) AS qty FROM inventory_balances "
                                         "WHERE location_id = ? GROUP BY sku_id", (compartment,)).fetchall():
                if row["qty"]:
                    self.inventory.move(event_id=f"unload-{order_id}-{row['sku_id']}", movement_type="TRANSFER",
                                        sku_id=row["sku_id"], quantity=row["qty"], source=compartment,
                                        destination=order["dispatch_bay"], order_id=order_id, actor=actor, t=t)
            self.conn.execute("UPDATE orders SET assigned_crate_slot = NULL WHERE order_id = ?", (order_id,))
        return order["dispatch_bay"]

    def _order_location(self, order: sqlite3.Row) -> str:
        if order["assigned_crate_slot"] and order["assigned_robot_id"]:
            return f"TOTE:{order['assigned_robot_id']}:{order['assigned_crate_slot']}"
        return order["dispatch_bay"]

    # Reading --------------------------------------------------------------------------
    def get(self, order_id: int, *, access_code: str | None = None, include_codes: bool = False) -> dict:
        order = self.conn.execute("SELECT * FROM orders WHERE order_id = ?", (order_id,)).fetchone()
        if order is None or (access_code is not None
                             and not secrets.compare_digest(access_code, order["access_code"])):
            raise OrderError("order not found")
        items = [dict(row) for row in self.conn.execute(
            "SELECT i.id, i.sku_id, p.name, i.quantity, i.picked_qty, i.item_status, i.failure_reason "
            "FROM order_items i JOIN products p ON p.sku_id = i.sku_id WHERE i.order_id = ? ORDER BY i.id",
            (order_id,))]
        history = [dict(row) for row in self.conn.execute(
            "SELECT from_status, to_status, t, created_at, reason FROM order_status_history WHERE order_id = ? "
            "ORDER BY id", (order_id,))]
        result = {key: order[key] for key in order.keys() if key not in ("access_code", "pickup_code")}
        result.update(items=items, history=history,
                      progress_step=PROGRESS.index(order["status"]) if order["status"] in PROGRESS else None)
        if include_codes:
            result["pickup_code"] = order["pickup_code"]
        return result
