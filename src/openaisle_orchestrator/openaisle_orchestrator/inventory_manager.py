"""Inventory balances and movements.

Every stock change is a movement with a unique ``event_id``; replaying the
same event is a no-op, so retried requests cannot double-count. Balances are
kept per (location, SKU, lot) with database constraints that forbid negative
on-hand or over-reserved stock. Customer availability is derived from
sellable shelf stock minus reservations; reserve stock is never sold.
"""

from __future__ import annotations

import sqlite3

from .database import dumps, transaction, utc_now
from .events import EventSink, new_id

EXTERNAL = None  # supplier or customer side of a movement


class InventoryError(ValueError):
    pass


class InventoryManager:
    def __init__(self, conn: sqlite3.Connection, events: EventSink | None = None):
        self.conn = conn
        self.events = events

    # Queries ----------------------------------------------------------------
    def location(self, location_id: str) -> sqlite3.Row:
        row = self.conn.execute("SELECT * FROM storage_locations WHERE location_id = ?", (location_id,)).fetchone()
        if row is None:
            raise InventoryError(f"unknown location {location_id}")
        return row

    def on_hand(self, location_id: str, sku_id: str | None = None) -> int:
        query = "SELECT COALESCE(SUM(on_hand), 0) FROM inventory_balances WHERE location_id = ?"
        args: tuple = (location_id,)
        if sku_id:
            query += " AND sku_id = ?"
            args += (sku_id,)
        return self.conn.execute(query, args).fetchone()[0]

    def slot_state(self, location_id: str) -> dict:
        row = self.conn.execute(
            "SELECT l.capacity, p.sku_id, p.reorder_point, p.target_qty, "
            "COALESCE(SUM(b.on_hand), 0) AS on_hand, COALESCE(SUM(b.reserved), 0) AS reserved, "
            "COALESCE(SUM(b.inbound), 0) AS inbound "
            "FROM storage_locations l LEFT JOIN slot_policies p ON p.location_id = l.location_id "
            "LEFT JOIN inventory_balances b ON b.location_id = l.location_id "
            "WHERE l.location_id = ? GROUP BY l.location_id", (location_id,)).fetchone()
        if row is None:
            raise InventoryError(f"unknown location {location_id}")
        return dict(row)

    def sellable(self, sku_id: str | None = None) -> dict[str, int]:
        """Sellable units per SKU: enabled shelf stock minus order reservations."""
        query = ("SELECT p.sku_id, COALESCE(SUM(CASE WHEN l.enabled = 1 THEN b.on_hand - b.reserved END), 0) "
                 "FROM products p LEFT JOIN inventory_balances b ON b.sku_id = p.sku_id "
                 "LEFT JOIN storage_locations l ON l.location_id = b.location_id AND l.location_type = 'SHELF_SLOT' "
                 "WHERE p.active = 1")
        args: tuple = ()
        if sku_id:
            query += " AND p.sku_id = ?"
            args = (sku_id,)
        query += " GROUP BY p.sku_id"
        return {row[0]: max(0, row[1]) for row in self.conn.execute(query, args)}

    def totals_by_type(self) -> dict[str, int]:
        rows = self.conn.execute(
            "SELECT l.location_type, COALESCE(SUM(b.on_hand), 0) FROM inventory_balances b "
            "JOIN storage_locations l ON l.location_id = b.location_id GROUP BY l.location_type")
        return {row[0]: row[1] for row in rows}

    def conservation_report(self) -> dict:
        """Compare stored balances with the net of all recorded movements."""
        inflow = self.conn.execute("SELECT COALESCE(SUM(quantity), 0) FROM inventory_movements "
                                   "WHERE source_location IS NULL").fetchone()[0]
        outflow = self.conn.execute("SELECT COALESCE(SUM(quantity), 0) FROM inventory_movements "
                                    "WHERE destination_location IS NULL").fetchone()[0]
        stored = self.conn.execute("SELECT COALESCE(SUM(on_hand), 0) FROM inventory_balances").fetchone()[0]
        by_kind = {row[0]: row[1] for row in self.conn.execute(
            "SELECT movement_type, SUM(quantity) FROM inventory_movements WHERE destination_location IS NULL "
            "GROUP BY movement_type")}
        return {"inflow": inflow, "outflow": outflow, "stored": stored, "balanced": inflow - outflow == stored,
                "outflow_by_type": by_kind}

    # Mutations ------------------------------------------------------------------
    def _balance_rows(self, location_id: str, sku_id: str, lot: str | None):
        if lot is not None:
            return self.conn.execute("SELECT * FROM inventory_balances WHERE location_id = ? AND sku_id = ? AND lot = ?",
                                     (location_id, sku_id, lot)).fetchall()
        # FEFO: earliest expiry first, undated lots last, then lot name.
        return self.conn.execute(
            "SELECT * FROM inventory_balances WHERE location_id = ? AND sku_id = ? AND on_hand > 0 "
            "ORDER BY expiry IS NULL, expiry, lot", (location_id, sku_id)).fetchall()

    def _add(self, location_id: str, sku_id: str, lot: str, quantity: int, expiry: str | None = None) -> None:
        self.conn.execute(
            "INSERT INTO inventory_balances (location_id, sku_id, lot, expiry, on_hand, updated_at) "
            "VALUES (?, ?, ?, ?, ?, ?) ON CONFLICT (location_id, sku_id, lot) DO UPDATE SET "
            "on_hand = on_hand + excluded.on_hand, expiry = COALESCE(inventory_balances.expiry, excluded.expiry), "
            "updated_at = excluded.updated_at", (location_id, sku_id, lot, expiry, quantity, utc_now()))

    def move(self, *, event_id: str, movement_type: str, sku_id: str, quantity: int, source: str | None,
             destination: str | None, lot: str | None = None, consume_reserved: bool = False,
             task_id: str | None = None, order_id: int | None = None, actor: str = "orchestrator",
             t: float | None = None, note: str | None = None, expiry: str | None = None) -> list[dict]:
        """Move ``quantity`` units atomically. Returns the per-lot legs moved.

        ``source=None`` brings stock in from outside the store and
        ``destination=None`` sends it out. Repeating an ``event_id`` returns
        the legs recorded the first time without moving anything.
        """
        if quantity <= 0:
            raise InventoryError("quantity must be positive")
        if source is None and destination is None:
            raise InventoryError("a movement needs a source or a destination")
        with transaction(self.conn):
            recorded = self.conn.execute(
                "SELECT lot, quantity FROM inventory_movements WHERE event_id = ? OR substr(event_id, 1, ?) = ?",
                (event_id, len(event_id) + 1, f"{event_id}#")).fetchall()
            if recorded:
                return [{"lot": row["lot"], "quantity": row["quantity"], "replayed": True} for row in recorded]
            if destination is not None:
                target = self.location(destination)
                if target["capacity"] and target["location_type"] in ("SHELF_SLOT", "TOTE_COMPARTMENT", "GRIPPER",
                                                                      "REPLENISHMENT_BIN", "QUARANTINE_BIN"):
                    occupied = self.on_hand(destination)
                    if occupied + quantity > target["capacity"]:
                        raise InventoryError(f"{destination} holds {occupied} of {target['capacity']}; "
                                             f"cannot add {quantity}")
            legs: list[tuple[str, int, str | None]] = []
            if source is None:
                legs.append((lot or "", quantity, expiry))
            else:
                remaining = quantity
                for row in self._balance_rows(source, sku_id, lot):
                    available = row["on_hand"] if consume_reserved else row["on_hand"] - row["reserved"]
                    take = min(available, remaining)
                    if take <= 0:
                        continue
                    released = min(row["reserved"], take) if consume_reserved else 0
                    self.conn.execute(
                        "UPDATE inventory_balances SET on_hand = on_hand - ?, reserved = reserved - ?, updated_at = ? "
                        "WHERE location_id = ? AND sku_id = ? AND lot = ?",
                        (take, released, utc_now(), source, sku_id, row["lot"]))
                    legs.append((row["lot"], take, row["expiry"]))
                    remaining -= take
                    if remaining == 0:
                        break
                if remaining:
                    raise InventoryError(f"{source} has {quantity - remaining} of {quantity} {sku_id} available")
            moved = []
            for index, (leg_lot, leg_qty, leg_expiry) in enumerate(legs):
                if destination is not None:
                    self._add(destination, sku_id, leg_lot, leg_qty, leg_expiry)
                leg_id = event_id if index == 0 else f"{event_id}#{index}"
                self.conn.execute(
                    "INSERT INTO inventory_movements (event_id, movement_type, source_location, destination_location, "
                    "sku_id, lot, quantity, task_id, order_id, actor, t, created_at, note) "
                    "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                    (leg_id, movement_type, source, destination, sku_id, leg_lot, leg_qty, task_id, order_id, actor, t,
                     utc_now(), note))
                moved.append({"lot": leg_lot, "quantity": leg_qty, "replayed": False})
        if self.events is not None and t is not None:
            self.events.emit("INVENTORY_MOVEMENT", t, event_id=f"inv-{event_id}", sku_id=sku_id,
                             location_id=destination or source, task_id=task_id, order_id=order_id,
                             state=movement_type, value=quantity,
                             payload={"source": source, "destination": destination})
        return moved

    def reserve(self, location_id: str, sku_id: str, quantity: int, lot: str | None = None) -> list[tuple[str, int]]:
        """Reserve on-hand units (FEFO across lots). Returns (lot, qty) legs."""
        with transaction(self.conn):
            remaining = quantity
            legs = []
            for row in self._balance_rows(location_id, sku_id, lot):
                take = min(row["on_hand"] - row["reserved"], remaining)
                if take <= 0:
                    continue
                self.conn.execute("UPDATE inventory_balances SET reserved = reserved + ? WHERE location_id = ? "
                                  "AND sku_id = ? AND lot = ?", (take, location_id, sku_id, row["lot"]))
                legs.append((row["lot"], take))
                remaining -= take
                if remaining == 0:
                    break
            if remaining:
                raise InventoryError(f"only {quantity - remaining} of {quantity} {sku_id} free at {location_id}")
            return legs

    def release(self, location_id: str, sku_id: str, lot: str, quantity: int) -> None:
        self.conn.execute("UPDATE inventory_balances SET reserved = MAX(0, reserved - ?) WHERE location_id = ? "
                          "AND sku_id = ? AND lot = ?", (quantity, location_id, sku_id, lot))

    def set_inbound(self, location_id: str, sku_id: str, delta: int) -> None:
        """Adjust capacity reserved at a destination for stock in transit."""
        with transaction(self.conn):
            self.conn.execute(
                "INSERT INTO inventory_balances (location_id, sku_id, lot, on_hand, inbound, updated_at) "
                "VALUES (?, ?, '', 0, MAX(0, ?), ?) ON CONFLICT (location_id, sku_id, lot) DO UPDATE SET "
                "inbound = MAX(0, inbound + ?), updated_at = excluded.updated_at",
                (location_id, sku_id, delta, utc_now(), delta))

    def receive(self, *, receipt_id: str, sku_id: str, quantity: int, lot: str, destination: str, received_by: str,
                expiry: str | None = None, note: str | None = None, t: float | None = None) -> dict:
        """Record an operator receipt into receiving, reserve or a replenishment bin."""
        target = self.location(destination)
        if target["location_type"] not in ("RECEIVING", "RESERVE_BIN", "REPLENISHMENT_BIN", "QUARANTINE_BIN"):
            raise InventoryError(f"receipts go to receiving, reserve, replenishment or quarantine bins, "
                                 f"not {target['location_type']}")
        if self.conn.execute("SELECT 1 FROM products WHERE sku_id = ?", (sku_id,)).fetchone() is None:
            raise InventoryError(f"unknown SKU {sku_id}")
        if not lot.strip():
            raise InventoryError("lot is required")
        with transaction(self.conn):
            if self.conn.execute("SELECT 1 FROM receipts WHERE receipt_id = ?", (receipt_id,)).fetchone():
                return {"receipt_id": receipt_id, "replayed": True}
            self.conn.execute("INSERT INTO receipts VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)",
                              (receipt_id, sku_id, lot, expiry, quantity, destination, received_by, note, utc_now()))
            self.move(event_id=f"receipt-{receipt_id}", movement_type="RECEIPT", sku_id=sku_id, quantity=quantity,
                      source=EXTERNAL, destination=destination, lot=lot, expiry=expiry, actor=received_by, t=t,
                      note=note)
        return {"receipt_id": receipt_id, "replayed": False}

    def adjust(self, *, location_id: str, sku_id: str, delta: int, reason: str, actor: str, t: float | None = None,
               event_id: str | None = None, lot: str | None = None) -> None:
        """Correct a balance after an audit or operator check."""
        if delta == 0:
            return
        event_id = event_id or new_id("adj")
        if delta > 0:
            self.move(event_id=event_id, movement_type="ADJUSTMENT", sku_id=sku_id, quantity=delta, source=EXTERNAL,
                      destination=location_id, lot=lot or "ADJUSTED", actor=actor, t=t, note=reason)
        else:
            self.move(event_id=event_id, movement_type="ADJUSTMENT", sku_id=sku_id, quantity=-delta,
                      source=location_id, destination=EXTERNAL, lot=lot, actor=actor, t=t, note=reason,
                      consume_reserved=False)

    def history(self, *, limit: int = 100, offset: int = 0, sku_id: str | None = None,
                location_id: str | None = None) -> list[dict]:
        query = "SELECT * FROM inventory_movements WHERE 1 = 1"
        args: list = []
        if sku_id:
            query += " AND sku_id = ?"
            args.append(sku_id)
        if location_id:
            query += " AND (source_location = ? OR destination_location = ?)"
            args += [location_id, location_id]
        query += " ORDER BY created_at DESC, event_id DESC LIMIT ? OFFSET ?"
        args += [limit, offset]
        return [dict(row) for row in self.conn.execute(query, args)]


def location_pose(row: sqlite3.Row) -> dict:
    import json  # noqa: PLC0415

    return json.loads(row["pose_json"] or "{}")


__all__ = ["InventoryManager", "InventoryError", "EXTERNAL", "location_pose", "dumps"]
