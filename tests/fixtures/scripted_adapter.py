"""TEST DOUBLE: a scripted robot adapter for exercising the real task engine.

This is not a simulator and never runs outside the test suite. It records
the actions the engine starts and answers them with outcomes chosen by the
test (by default, success). Poses reported in heartbeats are the corridor
graph node the engine asked the robot to reach, so tests can check aisle
reservations and routing without Gazebo. Grasp, placement and observation
outcomes are whatever the test scripts; nothing here models physics or
perception.
"""

from __future__ import annotations

from collections import deque


class ScriptedAdapter:
    label = "TEST DOUBLE - scripted outcomes, no physics or perception"

    def __init__(self):
        self.engine = None
        self.started: list[dict] = []
        self.pending: deque = deque()
        self.scripts: dict[str, deque] = {}
        self.cancelled: list[str] = []
        self.stopped = 0
        self.positions: dict[str, str] = {}
        self.battery: dict[str, float] = {}
        self.charging: dict[str, bool] = {}
        self.online: set[str] = set()
        self.hold: set[str] = set()

    # Engine-facing interface ---------------------------------------------------
    def start(self, robot_id: str, action: str, request: dict, action_id: str) -> None:
        record = {"robot_id": robot_id, "action": action, "request": request, "action_id": action_id}
        self.started.append(record)
        self.pending.append(record)

    def cancel(self, robot_id: str, action_id: str) -> None:
        self.cancelled.append(action_id)
        self.pending = deque(item for item in self.pending if item["action_id"] != action_id)

    def stop_all(self) -> None:
        self.stopped += 1
        self.pending.clear()

    # Test-facing helpers -------------------------------------------------------
    def script(self, action: str, *results: dict) -> None:
        """Queue outcomes for the next ``action`` calls (any robot)."""
        self.scripts.setdefault(action, deque()).extend(results)

    def bring_online(self, robot_id: str, node: str, battery: float = 90.0) -> None:
        self.online.add(robot_id)
        self.positions[robot_id] = node
        self.battery[robot_id] = battery

    def heartbeat(self, t: float) -> None:
        graph = self.engine.graph
        for robot_id in sorted(self.online):
            node = graph.nodes[self.positions[robot_id]]
            self.engine.on_robot_status(robot_id, {
                "pose": {"x": node["x"], "y": node["y"], "yaw": 0.0, "frame": "map", "t": t},
                "localized": True, "nav_ready": True, "manip_ready": True, "active_tool": "MECHANICAL_GRIP",
                "battery_pct": self.battery[robot_id], "battery_source": "TEST_FIXTURE",
                "charging": self.charging.get(robot_id, False), "aisle_id": node["aisle"],
            }, t)

    def complete_pending(self) -> int:
        """Answer every pending action with its scripted (or default) outcome."""
        answered = 0
        while self.pending:
            record = self.pending.popleft()
            if record["robot_id"] in self.hold:
                self.pending.appendleft(record)
                break
            queue = self.scripts.get(record["action"])
            result = dict(queue.popleft()) if queue else self.default(record)
            if record["action"] in ("navigate", "dock", "undock") and result.get("outcome") == "SUCCESS":
                goal = record["request"].get("goal_node")
                if goal:
                    self.positions[record["robot_id"]] = goal
            self.engine.submit_result(record["action_id"], result)
            answered += 1
        return answered

    @staticmethod
    def default(record: dict) -> dict:
        action = record["action"]
        if action == "pick":
            return {"outcome": "SUCCESS", "grasp_verified": True, "tool": record["request"]["tool"],
                    "verification": "scripted"}
        if action == "place":
            return {"outcome": "SUCCESS", "verified": True, "verification": "scripted"}
        if action == "observe":
            return {"outcome": "SUCCESS", "classification": "OCCUPIED", "confidence": 0.95, "free_positions": 6}
        if action == "navigate":
            return {"outcome": "SUCCESS", "distance_m": 1.0}
        return {"outcome": "SUCCESS"}

    def run(self, engine, t0: float, *, steps: int = 400, dt: float = 1.0, until=None) -> float:
        """Alternate heartbeats, ticks and answers until ``until()`` or ``steps``."""
        t = t0
        for _ in range(steps):
            self.heartbeat(t)
            engine.tick(t)
            self.complete_pending()
            t += dt
            if until is not None and until():
                engine.tick(t)
                break
        return t
