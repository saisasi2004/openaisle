"""Geometric validation of a generated layout and the plan occupancy map.

Checks performed before any asset is written:

* every rack and station lies inside the building and nothing overlaps;
* every robot pose (dock, staging, station approach, shelf standoff) leaves
  the full base footprint clear of static geometry;
* every such pose is connected to the docks through free space inflated by
  the robot's inscribed radius (a necessary condition for Nav2 to reach it);
* identifiers are unique.

The plan map is a rasterisation of the same static geometry. It is design
data for the "load a map" path; SLAM-built maps remain the operational source
when the store is onboarded by exploration.
"""

from __future__ import annotations

from collections import deque
from math import ceil, cos, floor, sin

from .config import ConfigError

WALL_THICKNESS_M = 0.20
CHARGER_DEPTH_M = 0.24
CHARGER_WIDTH_M = 0.54
POSE_CLEARANCE_M = 0.05


def _box(cx, cy, sx, sy, name):
    return {"x0": cx - sx / 2, "x1": cx + sx / 2, "y0": cy - sy / 2, "y1": cy + sy / 2, "name": name}


def _overlap(a, b, margin=0.0):
    return (a["x0"] < b["x1"] + margin and b["x0"] < a["x1"] + margin
            and a["y0"] < b["y1"] + margin and b["y0"] < a["y1"] + margin)


def static_obstacles(manifest: dict) -> list[dict]:
    width = manifest["dimensions_m"]["width"]
    length = manifest["dimensions_m"]["length"]
    t = WALL_THICKNESS_M
    boxes = [
        _box(0, length / 2 - t / 2, width, t, "wall_rear"),
        _box(0, -length / 2 + t / 2, width, t, "wall_front"),
        _box(-width / 2 + t / 2, 0, t, length, "wall_west"),
        _box(width / 2 - t / 2, 0, t, length, "wall_east"),
    ]
    for rack in manifest["racks"]:
        r = rack["rect"]
        boxes.append(_box(r["cx"], r["cy"], r["sx"], r["sy"], rack["id"]))
    for station in manifest["stations"]:
        r = station["rect"]
        if station["kind"] in ("dock", "park"):
            if station["kind"] == "dock":
                sign = -1 if station["row"] == "front" else 1
                y = r["cy"] + sign * (r["sy"] / 2 - CHARGER_DEPTH_M / 2)
                boxes.append(_box(r["cx"], y, CHARGER_WIDTH_M, CHARGER_DEPTH_M, f"{station['id']}_charger"))
        else:
            boxes.append(_box(r["cx"], r["cy"], r["sx"], r["sy"], station["id"]))
    return boxes


def robot_footprint(pose: dict, base: dict, name: str) -> dict:
    """Axis-aligned bounds of the base footprint (exact for multiples of 90 degrees)."""
    length, width = base["length_m"], base["width_m"]
    c, s = abs(cos(pose["yaw"])), abs(sin(pose["yaw"]))
    return _box(pose["x"], pose["y"], length * c + width * s, length * s + width * c, name)


def robot_poses(manifest: dict) -> list[tuple[str, dict, str]]:
    """(name, pose, group) for every pose a robot may occupy.

    Poses sharing a group are alternatives for one exclusive resource (a
    station's parking spots, an aisle's standoff poses), so they may overlap.
    """
    poses = []
    for station in manifest["stations"]:
        for key in ("approach_pose", "dock_pose"):
            if key in station:
                poses.append((f"{station['id']}.{key}", station[key], station["id"]))
        for bin_ in station.get("bins", []):
            if "approach_pose" in bin_:
                poses.append((f"{bin_['id']}.approach_pose", bin_["approach_pose"], station["id"]))
    for aisle in manifest["aisles"]:
        for side, stage in aisle["staging"].items():
            poses.append((f"{aisle['id']}.staging.{side}", stage, f"{aisle['id']}.staging.{side}"))
    seen = set()
    for cubby in manifest["cubbies"]:
        if cubby["standoff_node"] not in seen:
            seen.add(cubby["standoff_node"])
            poses.append((cubby["standoff_node"], cubby["standoff_pose"], cubby["aisle_id"]))
    return poses


class Grid:
    """Boolean occupancy raster over the building footprint."""

    def __init__(self, manifest: dict, resolution: float, inflate: float = 0.0):
        self.resolution = resolution
        self.width_m = manifest["dimensions_m"]["width"]
        self.length_m = manifest["dimensions_m"]["length"]
        self.origin = (-self.width_m / 2, -self.length_m / 2)
        self.cols = int(ceil(self.width_m / resolution))
        self.rows = int(ceil(self.length_m / resolution))
        self.occupied = [bytearray(self.cols) for _ in range(self.rows)]
        for box in static_obstacles(manifest):
            self.fill(box, inflate)

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return (int(floor((y - self.origin[1]) / self.resolution)),
                int(floor((x - self.origin[0]) / self.resolution)))

    def fill(self, box: dict, inflate: float) -> None:
        r0, c0 = self.cell(box["x0"] - inflate, box["y0"] - inflate)
        r1, c1 = self.cell(box["x1"] + inflate - 1e-9, box["y1"] + inflate - 1e-9)
        for row in range(max(0, r0), min(self.rows, r1 + 1)):
            line = self.occupied[row]
            for col in range(max(0, c0), min(self.cols, c1 + 1)):
                line[col] = 1

    def free(self, row: int, col: int) -> bool:
        return 0 <= row < self.rows and 0 <= col < self.cols and not self.occupied[row][col]

    def flood(self, start: tuple[int, int]) -> list[bytearray]:
        seen = [bytearray(self.cols) for _ in range(self.rows)]
        if not self.free(*start):
            return seen
        queue = deque([start])
        seen[start[0]][start[1]] = 1
        while queue:
            row, col = queue.popleft()
            for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nr, nc = row + dr, col + dc
                if self.free(nr, nc) and not seen[nr][nc]:
                    seen[nr][nc] = 1
                    queue.append((nr, nc))
        return seen


def validate_layout(manifest: dict, hardware: dict) -> list[str]:
    """Return warnings; raise ConfigError listing every blocking problem."""
    errors: list[str] = []
    warnings: list[str] = []
    base = hardware["base"]
    width = manifest["dimensions_m"]["width"]
    length = manifest["dimensions_m"]["length"]
    interior = _box(0, 0, width - 2 * WALL_THICKNESS_M, length - 2 * WALL_THICKNESS_M, "interior")
    obstacles = static_obstacles(manifest)
    solids = [box for box in obstacles if not box["name"].startswith("wall_")]

    for box in solids:
        if box["x0"] < interior["x0"] or box["x1"] > interior["x1"] or box["y0"] < interior["y0"] or box["y1"] > interior["y1"]:
            errors.append(f"layout: {box['name']} extends outside the building interior")
    for index, a in enumerate(solids):
        for b in solids[index + 1:]:
            if _overlap(a, b):
                errors.append(f"layout: {a['name']} overlaps {b['name']}")

    poses = robot_poses(manifest)
    for name, pose, _ in poses:
        footprint = robot_footprint(pose, base, name)
        for box in obstacles:
            if _overlap(footprint, box, POSE_CLEARANCE_M - 1e-9):
                errors.append(f"layout: robot footprint at {name} is within {POSE_CLEARANCE_M} m of {box['name']}")
                break

    parked = [entry for entry in poses if not entry[0].startswith("standoff_")]
    for index, (name_a, pose_a, group_a) in enumerate(parked):
        a = robot_footprint(pose_a, base, name_a)
        for name_b, pose_b, group_b in parked[index + 1:]:
            if group_a == group_b:
                continue
            if _overlap(a, robot_footprint(pose_b, base, name_b)):
                errors.append(f"layout: parked footprints at {name_a} and {name_b} overlap")

    grid = Grid(manifest, 0.1, inflate=base["width_m"] / 2)
    starts = [robot["spawn_pose"] for robot in manifest["robots"] if robot["spawn_pose"]]
    if starts:
        reached = grid.flood(grid.cell(starts[0]["x"], starts[0]["y"]))
        blocked = []
        for name, pose, _ in poses:
            row, col = grid.cell(pose["x"], pose["y"])
            if not (0 <= row < grid.rows and 0 <= col < grid.cols and reached[row][col]):
                blocked.append(name)
        if blocked:
            errors.append(f"layout: {len(blocked)} robot poses are not connected to the docks through free space "
                          f"(first: {', '.join(blocked[:5])})")

    for collection, label in ((manifest["cubbies"], "cubby"), (manifest["markers"], "marker"),
                              (manifest["stations"], "station"), (manifest["robots"], "robot")):
        ids = [item["id"] for item in collection]
        if len(ids) != len(set(ids)):
            errors.append(f"layout: duplicate {label} IDs")
    if errors:
        raise ConfigError(errors)
    return warnings


def write_plan_map(manifest: dict, folder, resolution: float = 0.05) -> dict:
    """Write plan_map.pgm and plan_map.yaml (map frame == store plan frame)."""
    grid = Grid(manifest, resolution)
    header = f"P5\n# OpenAisle plan map {manifest['config_sha256'][:12]}\n{grid.cols} {grid.rows}\n255\n".encode("ascii")
    rows = []
    for row in range(grid.rows - 1, -1, -1):  # PGM rows run top (max y) to bottom
        rows.append(bytes(0 if cell else 254 for cell in grid.occupied[row]))
    (folder / "plan_map.pgm").write_bytes(header + b"".join(rows))
    meta = {
        "image": "plan_map.pgm",
        "mode": "trinary",
        "resolution": resolution,
        "origin": [round(grid.origin[0], 4), round(grid.origin[1], 4), 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    import yaml  # noqa: PLC0415

    (folder / "plan_map.yaml").write_text(yaml.safe_dump(meta, sort_keys=False), encoding="utf-8")
    return meta
