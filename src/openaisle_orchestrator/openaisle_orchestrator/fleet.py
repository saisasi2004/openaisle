"""Robot registry, heartbeats and availability.

Robots are registered from the generated manifest. Liveness and readiness
come only from heartbeats published by each GooseBot's own stack; a robot that
has never reported, or stops reporting, is OFFLINE. Nothing here invents a
pose or battery level.
"""

from __future__ import annotations

import sqlite3

from .database import raise_alert, transaction, utc_now
from .events import EventSink

BUSY_STATES = ("NAVIGATING", "PICKING", "PLACING", "RESTOCKING", "AUDITING", "WAITING", "DOCKING", "DELIVERING",
               "MAPPING")


class FleetRegistry:
    def __init__(self, conn: sqlite3.Connection, events: EventSink | None = None, *, heartbeat_timeout_s: float = 5.0):
        self.conn = conn
        self.events = events
        self.timeout = heartbeat_timeout_s

    def get(self, robot_id: str) -> sqlite3.Row:
        row = self.conn.execute("SELECT * FROM robots WHERE robot_id = ?", (robot_id,)).fetchone()
        if row is None:
            raise KeyError(robot_id)
        return row

    def all(self) -> list[sqlite3.Row]:
        return self.conn.execute("SELECT * FROM robots ORDER BY robot_id").fetchall()

    def set_status(self, robot_id: str, status: str, t: float, *, task_id: str | None = ..., fault: str | None = ...) -> None:
        row = self.get(robot_id)
        fields = {"status": status}
        if task_id is not ...:
            fields["current_task_id"] = task_id
        if fault is not ...:
            fields["fault"] = fault
        assignments = ", ".join(f"{key} = ?" for key in fields)
        self.conn.execute(f"UPDATE robots SET {assignments} WHERE robot_id = ?", (*fields.values(), robot_id))
        if row["status"] != status and self.events is not None:
            task = fields.get("current_task_id", row["current_task_id"])
            self.events.emit("ROBOT_STATE", t, robot_id=robot_id, state=status, task_id=task,
                             payload={"previous": row["status"]})

    def on_status(self, robot_id: str, report: dict, t: float) -> dict:
        """Apply a heartbeat. Returns {'reconnected': bool}."""
        row = self.get(robot_id)
        pose = report.get("pose") or {}
        battery = report.get("battery_pct")
        with transaction(self.conn):
            self.conn.execute(
                "UPDATE robots SET last_heartbeat_t = ?, last_heartbeat_at = ?, localized = ?, nav_ready = ?, "
                "manip_ready = ?, active_tool = ?, charging = ?, battery_pct = ?, battery_source = ?, "
                "pose_x = ?, pose_y = ?, pose_yaw = ?, pose_frame = ?, pose_t = ?, current_aisle = ?, fault = ? "
                "WHERE robot_id = ?",
                (t, utc_now(), int(bool(report.get("localized"))), int(bool(report.get("nav_ready"))),
                 int(bool(report.get("manip_ready"))), report.get("active_tool"), int(bool(report.get("charging"))),
                 battery, report.get("battery_source") if battery is not None else None,
                 pose.get("x"), pose.get("y"), pose.get("yaw"), pose.get("frame"), pose.get("t"),
                 report.get("aisle_id"), report.get("fault"), robot_id))
            reconnected = row["status"] == "OFFLINE"
            if reconnected:
                status = "FAULT" if report.get("fault") else ("ESTOPPED" if report.get("estopped") else "IDLE")
                self.set_status(robot_id, status, t)
            elif report.get("fault") and row["status"] != "FAULT":
                self.set_status(robot_id, "FAULT", t)
                raise_alert(self.conn, "CRITICAL", "robot_fault", f"{robot_id}: {report['fault']}", robot_id=robot_id,
                            t=t, dedupe_key=f"fault-{robot_id}")
        if battery is not None and self.events is not None and battery != row["battery_pct"]:
            self.events.emit("BATTERY", t, robot_id=robot_id, value=battery,
                             state=report.get("battery_source") or "UNKNOWN")
        return {"reconnected": reconnected}

    def check_timeouts(self, t: float) -> list[str]:
        lost = []
        with transaction(self.conn):
            for row in self.conn.execute("SELECT * FROM robots WHERE status != 'OFFLINE'").fetchall():
                if row["last_heartbeat_t"] is None or t - row["last_heartbeat_t"] > self.timeout:
                    self.set_status(row["robot_id"], "OFFLINE", t)
                    raise_alert(self.conn, "CRITICAL", "communication",
                                f"{row['robot_id']} stopped reporting; its task is paused and its aisle "
                                "reservations stay held until clearance is verified",
                                robot_id=row["robot_id"], task_id=row["current_task_id"], t=t,
                                dedupe_key=f"offline-{row['robot_id']}")
                    lost.append(row["robot_id"])
        return lost

    @staticmethod
    def ready(row: sqlite3.Row) -> tuple[bool, str]:
        """Whether a robot can start new work, and why not."""
        if not row["enabled"]:
            return False, "disabled"
        if row["status"] != "IDLE":
            return False, row["status"].lower()
        if row["fault"]:
            return False, f"fault: {row['fault']}"
        if not row["localized"]:
            return False, "not localised"
        if not row["nav_ready"]:
            return False, "navigation stack not ready"
        if not row["manip_ready"]:
            return False, "manipulation stack not ready"
        return True, "ready"
