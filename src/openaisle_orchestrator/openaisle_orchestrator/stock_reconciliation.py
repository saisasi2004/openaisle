"""Inventory discrepancies, audit observations and their resolution.

Depth sensing can tell an empty slot from an occupied one; it cannot count
occluded items. Only confident EMPTY observations change stock automatically
(and only when no order holds units there). Everything else that disagrees
with the records becomes a reconciliation item for a human to resolve.
"""

from __future__ import annotations

import sqlite3

from .database import audit, dumps, raise_alert, transaction, utc_now
from .events import EventSink, new_id
from .inventory_manager import InventoryManager

CLASSIFICATIONS = ("EMPTY", "OCCUPIED", "UNCERTAIN", "SENSOR_FAILURE")


class StockReconciliation:
    def __init__(self, conn: sqlite3.Connection, inventory: InventoryManager, events: EventSink | None = None, *,
                 auto_update_confidence: float = 0.9):
        self.conn = conn
        self.inventory = inventory
        self.events = events
        self.auto_update_confidence = auto_update_confidence

    def open_item(self, kind: str, *, location_id=None, sku_id=None, expected_qty=None, observed=None,
                  confidence=None, task_id=None, robot_id=None, detail=None, t=None) -> str:
        rec_id = new_id("rec")
        self.conn.execute(
            "INSERT INTO reconciliation_items (rec_id, kind, location_id, sku_id, expected_qty, observed, confidence, "
            "task_id, robot_id, detail_json, created_at) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
            (rec_id, kind, location_id, sku_id, expected_qty, observed, confidence, task_id, robot_id,
             dumps(detail) if detail else None, utc_now()))
        raise_alert(self.conn, "WARNING", "reconciliation", f"{kind.replace('_', ' ').lower()} at "
                    f"{location_id or 'unknown location'} needs review", robot_id=robot_id, task_id=task_id, t=t)
        return rec_id

    def apply_observation(self, *, location_id: str, classification: str, confidence: float, robot_id: str | None,
                          task_id: str | None, t: float | None) -> dict:
        """Compare a slot observation with records; returns the action taken."""
        if classification not in CLASSIFICATIONS:
            raise ValueError(f"classification must be one of {CLASSIFICATIONS}")
        with transaction(self.conn):
            slot = self.inventory.slot_state(location_id)
            recorded = slot["on_hand"]
            sku = slot["sku_id"]
            if classification == "SENSOR_FAILURE":
                rec = self.open_item("SENSOR_FAILURE", location_id=location_id, sku_id=sku, expected_qty=recorded,
                                     observed=classification, confidence=confidence, task_id=task_id,
                                     robot_id=robot_id, t=t)
                action = {"action": "flagged", "reason": "sensor or perception failure", "rec_id": rec}
            elif classification == "UNCERTAIN" or confidence < self.auto_update_confidence:
                if (classification == "EMPTY") == (recorded == 0) and classification != "UNCERTAIN":
                    action = {"action": "none", "reason": "consistent, low confidence"}
                else:
                    rec = self.open_item("AUDIT_UNCERTAIN", location_id=location_id, sku_id=sku, expected_qty=recorded,
                                         observed=classification, confidence=confidence, task_id=task_id,
                                         robot_id=robot_id, t=t)
                    action = {"action": "flagged", "reason": "observation not reliable enough", "rec_id": rec}
            elif classification == "EMPTY" and recorded > 0:
                if slot["reserved"]:
                    rec = self.open_item("AUDIT_DISCREPANCY", location_id=location_id, sku_id=sku,
                                         expected_qty=recorded, observed="EMPTY", confidence=confidence,
                                         task_id=task_id, robot_id=robot_id, t=t,
                                         detail={"note": "orders hold reservations here"})
                    action = {"action": "flagged", "reason": "slot empty but reserved for orders", "rec_id": rec}
                else:
                    self.inventory.adjust(location_id=location_id, sku_id=sku, delta=-recorded,
                                          reason=f"audit verified empty ({confidence:.2f})",
                                          actor=robot_id or "audit", t=t)
                    action = {"action": "adjusted", "delta": -recorded}
            elif classification == "OCCUPIED" and recorded == 0:
                rec = self.open_item("AUDIT_DISCREPANCY", location_id=location_id, sku_id=sku, expected_qty=0,
                                     observed="OCCUPIED", confidence=confidence, task_id=task_id, robot_id=robot_id,
                                     t=t, detail={"note": "items seen but quantity unknown; count manually"})
                action = {"action": "flagged", "reason": "unrecorded items; depth cannot count them", "rec_id": rec}
            else:
                action = {"action": "none", "reason": "consistent"}
        if self.events is not None and t is not None:
            self.events.emit("AUDIT_OBSERVATION", t, robot_id=robot_id, task_id=task_id, task_type="AUDIT",
                             location_id=location_id, sku_id=sku, state=classification, value=confidence,
                             outcome="SUCCESS" if action["action"] in ("none", "adjusted") else "UNKNOWN",
                             payload={"recorded": recorded, **action})
        return action

    def resolve(self, rec_id: str, *, actor: str, resolution: str, counted_qty: int | None = None,
                note: str = "", t: float | None = None) -> dict:
        """Close an item. ``resolution`` is ADJUST (with counted_qty), NO_CHANGE or DISMISS."""
        with transaction(self.conn):
            row = self.conn.execute("SELECT * FROM reconciliation_items WHERE rec_id = ?", (rec_id,)).fetchone()
            if row is None or row["state"] != "OPEN":
                raise ValueError("reconciliation item not found or already closed")
            delta = 0
            if resolution == "ADJUST":
                if counted_qty is None or counted_qty < 0 or not row["location_id"] or not row["sku_id"]:
                    raise ValueError("ADJUST needs a non-negative counted_qty for an item with a location and SKU")
                delta = counted_qty - self.inventory.on_hand(row["location_id"], row["sku_id"])
                self.inventory.adjust(location_id=row["location_id"], sku_id=row["sku_id"], delta=delta,
                                      reason=f"manual count by {actor}: {note}".strip(), actor=actor, t=t)
            elif resolution not in ("NO_CHANGE", "DISMISS"):
                raise ValueError("resolution must be ADJUST, NO_CHANGE or DISMISS")
            state = "DISMISSED" if resolution == "DISMISS" else "RESOLVED"
            self.conn.execute("UPDATE reconciliation_items SET state = ?, resolution = ?, resolved_by = ?, "
                              "resolved_at = ? WHERE rec_id = ?",
                              (state, f"{resolution}{f' {counted_qty}' if counted_qty is not None else ''}: {note}",
                               actor, utc_now(), rec_id))
            audit(self.conn, actor, "reconciliation", rec_id, {"resolution": resolution, "delta": delta, "note": note})
        return {"rec_id": rec_id, "state": state, "delta": delta}
