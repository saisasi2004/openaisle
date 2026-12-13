"""Deterministic procedural store layout (AisleBuilder).

All geometry is expressed in the ``store`` plan frame: origin at the centre of
the rack block, x across the racks (east), y along the racks (towards the
rear/receiving side), z up. The plan frame is design data, like a CAD floor
plan. Operational nodes relate it to the SLAM ``map`` frame through the
registration workflow (or by loading the generated plan map, in which case the
two frames coincide).

Layout, front (-y) to rear (+y):

    wall | front station row: docks, maintenance, dispatch bays
         | front cross-aisle: staging (near racks) / travel band / station approach
         | rack block: outer corridor, rack, aisle, rack, ..., outer corridor
         | rear cross-aisle
         | rear station row: receiving, reserve, replenishment, exceptions | wall
"""

from __future__ import annotations

from math import hypot, pi

from . import reachability
from .config import SHELF_THICKNESS_M, Config, ConfigError

GENERATOR_VERSION = "0.2.0"
FRONT, REAR = "front", "rear"
NORTH, SOUTH, EAST, WEST = pi / 2, -pi / 2, 0.0, pi
ITEM_FRONT_DEPTH_M = 0.10
STAGING_GAP_M = 0.20
DOCK_GAP_M = 0.20
BIN_SIZE_M = (0.36, 0.40, 0.14)
BIN_TABLE_HEIGHT_M = 0.55
STATION_SIDE_GAP_M = 0.12


def _r(value: float) -> float:
    return round(value + 0.0, 4)


def pose(x: float, y: float, yaw: float) -> dict:
    return {"x": _r(x), "y": _r(y), "yaw": round(yaw + 0.0, 6)}


def rect(cx: float, cy: float, sx: float, sy: float) -> dict:
    return {"cx": _r(cx), "cy": _r(cy), "sx": _r(sx), "sy": _r(sy)}


def rect_polygon(r: dict) -> list[list[float]]:
    x0, x1 = r["cx"] - r["sx"] / 2, r["cx"] + r["sx"] / 2
    y0, y1 = r["cy"] - r["sy"] / 2, r["cy"] + r["sy"] / 2
    return [[_r(x0), _r(y0)], [_r(x1), _r(y0)], [_r(x1), _r(y1)], [_r(x0), _r(y1)]]


def single_lane(config: Config) -> bool:
    mode = config.aisles["single_lane"]
    if mode != "auto":
        return mode == "always"
    base = config.hardware["base"]
    two_lane_width = 2 * (base["width_m"] + 2 * base["side_clearance_m"])
    return config.aisle_width_m < two_lane_width


def station_standoff_m(config: Config) -> float:
    """Distance from a station face to the base centre when parked beside it."""
    return config.hardware["base"]["width_m"] / 2 + STATION_SIDE_GAP_M


def _station_specs(config: Config) -> tuple[list[dict], list[dict]]:
    """Station rows in display order (west to east)."""
    facilities = config.facilities
    rear: list[dict] = []
    if facilities["goods_receiving"]["enabled"]:
        rear.append({"id": "receiving", "kind": "receiving"})
    if facilities["reserve_storage"]["enabled"]:
        rear.append({"id": "reserve_storage", "kind": "reserve_storage"})
    rear.extend({"id": f"replenishment_{index + 1}", "kind": "replenishment"}
                for index in range(config.restocking_count))
    if facilities["exception_handling"]["enabled"]:
        rear.append({"id": "exception_handling", "kind": "exception"})

    front: list[dict] = []
    if config.dock_count:
        front.extend({"id": f"dock_{index + 1}", "kind": "dock"} for index in range(config.dock_count))
    else:
        front.extend({"id": f"park_{index + 1}", "kind": "park"} for index in range(config.robot_count))
    if facilities["maintenance"]["enabled"]:
        front.append({"id": "maintenance", "kind": "maintenance"})
    front.extend({"id": f"dispatch_{index + 1}", "kind": "dispatch", "label": _bay_label(index)}
                 for index in range(config.dispatch_count))
    return front, rear


def _bay_label(index: int) -> str:
    letters = ""
    index += 1
    while index:
        index, remainder = divmod(index - 1, 26)
        letters = chr(65 + remainder) + letters
    return f"HANDOVER {letters}"


def turn_radius_m(hw: dict) -> float:
    """Radius the robot sweeps turning in place: base corners or tote corners, plus the footprint margin."""
    base, tote = hw["base"], hw["tote"]
    tx, ty, _ = tote["mount_xyz_m"]
    sx, sy, _ = tote["outer_size_m"]
    corners = [hypot(base["length_m"] / 2, base["width_m"] / 2),
               hypot(abs(tx) + sx / 2, abs(ty) + sy / 2)]
    return max(corners) + base["footprint_margin_m"]


def build_manifest(config: Config) -> dict:
    """Derive every logical location and pose from a validated configuration."""
    hw = config.hardware
    base = hw["base"]
    store = config.data["store"]
    stations_cfg = store["stations"]
    tiers = config.shelf_heights_m
    racks_cfg = config.racks

    depth = config.faces * config.cubby_depth_m
    length = config.bays * config.cubby_width_m
    aisle_w = config.aisle_width_m
    cross_w = config.cross_aisle_width_m
    standoff = config.aisles["standoff_m"]
    station_w, station_d = stations_cfg["footprint_m"]
    gap = stations_cfg["gap_m"]
    wall = stations_cfg["wall_clearance_m"]
    outer_column = max(depth, base["length_m"] + 0.2)
    rack_height = tiers[-1] + racks_cfg["top_clearance_m"]

    errors: list[str] = []
    warnings: list[str] = list(config.warnings)

    block_span = config.rack_count * depth + (config.rack_count + 1) * aisle_w + 2 * outer_column
    front_specs, rear_specs = _station_specs(config)
    row_width = {side: len(specs) * station_w + max(0, len(specs) - 1) * gap
                 for side, specs in ((FRONT, front_specs), (REAR, rear_specs))}
    width_needed = max(block_span, row_width[FRONT], row_width[REAR]) + 2 * wall
    length_needed = length + 2 * cross_w + 2 * station_d + 2 * wall
    if store["auto_calculate_dimensions"]:
        width, store_length = width_needed, length_needed
    else:
        width, store_length = store["dimensions_m"]["width"], store["dimensions_m"]["length"]
        if width + 1e-9 < width_needed:
            errors.append(
                f"store.dimensions_m.width: {width} m is narrower than the {width_needed:.2f} m needed for "
                f"{config.rack_count} racks ({depth:.2f} m deep) with {aisle_w} m aisles and station rows of "
                f"{row_width[FRONT]:.2f}/{row_width[REAR]:.2f} m; widen the store or reduce racks or stations")
        if store_length + 1e-9 < length_needed:
            errors.append(
                f"store.dimensions_m.length: {store_length} m is shorter than the {length_needed:.2f} m needed for "
                f"{length:.2f} m racks, two {cross_w} m cross-aisles and {station_d} m station rows; lengthen the "
                "store or reduce cubbies_per_tier")

    # Cross-aisle bands: staging robots park next to the rack ends, station
    # approach poses sit next to the station faces, and traffic uses the rest.
    # A staged robot turns in place onto the cross aisle, so its centre sits a turning radius (plus a gap) from the
    # rack end, not just half its width.
    staging_offset = max(STAGING_GAP_M + base["width_m"] / 2, turn_radius_m(hw) + STAGING_GAP_M)
    staging_band = staging_offset + base["width_m"] / 2
    station_standoff = station_standoff_m(config)
    station_band = max(station_standoff + base["width_m"] / 2, DOCK_GAP_M + base["length_m"])
    free_band = cross_w - staging_band - station_band
    if free_band < base["width_m"] + 0.1:
        errors.append(
            f"store.aisles.cross_aisle_width_m: {cross_w} m leaves a {free_band:.2f} m travel band between staging "
            f"and station approach poses; at least {base['width_m'] + 0.1:.2f} m is needed")
    elif free_band < base["width_m"] + 2 * base["side_clearance_m"]:
        warnings.append(
            f"cross-aisle travel band is {free_band:.2f} m, below the {base['width_m'] + 2 * base['side_clearance_m']:.2f} m "
            "recommended for the robot width plus side clearance")
    travel_offset = staging_band + free_band / 2

    # Racks and aisles ---------------------------------------------------------
    block_west = -block_span / 2
    lane_is_single = single_lane(config)
    lockable = config.aisles["traffic_locking"] and lane_is_single
    columns = {-1: block_west + outer_column / 2,
               config.rack_count: block_span / 2 - outer_column / 2}
    racks, aisles = [], []
    for index in range(config.rack_count + 1):
        left = block_west + outer_column + index * (depth + aisle_w)
        aisle_id = "outer_west" if index == 0 else ("outer_east" if index == config.rack_count else f"A{index:02}")
        aisles.append({
            "id": aisle_id,
            "index": index,
            "kind": "outer" if aisle_id.startswith("outer") else "internal",
            "center_x_m": _r(left + aisle_w / 2),
            "width_m": aisle_w,
            "length_m": _r(length),
            "rect": rect(left + aisle_w / 2, 0.0, aisle_w, length),
            "single_lane": lane_is_single,
            "lockable": lockable,
        })
        if index < config.rack_count:
            x = left + aisle_w + depth / 2
            columns[index] = x
            racks.append({
                "id": f"R{index + 1:02}",
                "index": index,
                "x_m": _r(x),
                "y_m": 0.0,
                "depth_m": _r(depth),
                "length_m": _r(length),
                "height_m": _r(rack_height),
                "faces": config.faces,
                "rect": rect(x, 0.0, depth, length),
            })
    for aisle in aisles:
        index = aisle["index"]
        aisle["polygon_m"] = rect_polygon(aisle["rect"])
        aisle["staging"] = {
            FRONT: pose(columns[index - 1], -(length / 2 + staging_offset), EAST),
            REAR: pose(columns[index], length / 2 + staging_offset, EAST),
        }

    cross_aisles = []
    for side, sign in ((FRONT, -1), (REAR, 1)):
        cross_aisles.append({
            "id": f"cross_{side}",
            "rect": rect(0.0, sign * (length / 2 + cross_w / 2), width - 2 * wall, cross_w),
            "travel_y_m": _r(sign * (length / 2 + travel_offset)),
            "free_band_m": _r(free_band),
        })

    # Stations -----------------------------------------------------------------
    stations = []
    for side, sign, specs in ((FRONT, -1, front_specs), (REAR, 1, rear_specs)):
        face_y = sign * (length / 2 + cross_w)
        centre_y = face_y + sign * station_d / 2
        for index, spec in enumerate(specs):
            x = -row_width[side] / 2 + station_w / 2 + index * (station_w + gap)
            station = {**spec, "row": side, "rect": rect(x, centre_y, station_w, station_d),
                       "face_y_m": _r(face_y), "robot_accessible": spec["kind"] not in ("receiving", "reserve_storage")}
            toward = SOUTH if sign < 0 else NORTH
            if spec["kind"] in ("dock", "park"):
                station["approach_pose"] = pose(x, face_y - sign * (DOCK_GAP_M + base["length_m"] / 2), toward)
                inset = station_d - 0.30 - base["length_m"] / 2
                station["dock_pose"] = pose(x, face_y + sign * inset, toward)
            elif station["robot_accessible"]:
                station["approach_pose"] = pose(x, face_y - sign * station_standoff, EAST)
            stations.append(station)
    _add_station_bins(config, stations)

    # Cubbies, markers and reachability ----------------------------------------
    aruco = config.data["perception"]["aruco"]
    marker_size = aruco["marker_size_m"]
    markers: list[dict] = []
    station_markers = _assign_station_markers(stations, marker_size, base)
    if len(station_markers) > aruco["reserved_station_ids"]:
        errors.append(
            f"perception.aruco.reserved_station_ids: {len(station_markers)} station markers are needed but only "
            f"{aruco['reserved_station_ids']} IDs are reserved; increase reserved_station_ids")
    markers.extend(station_markers)
    next_marker = aruco["reserved_station_ids"]

    enabled_tools = sorted(config.enabled_tools())
    tool_height = hw["dual_gripper"]["tool_clearance_height_m"]
    cubbies = []
    bay_markers: dict[tuple, int] = {}
    for rack in racks:
        for face in range(config.faces):
            normal = -1 if face == 0 else 1
            face_x = rack["x_m"] + normal * depth / 2
            aisle = aisles[rack["index"] + (0 if face == 0 else 1)]
            for bay in range(config.bays):
                y = -length / 2 + (bay + 0.5) * config.cubby_width_m
                standoff_pose = pose(face_x + normal * standoff, y, NORTH)
                standoff_node = f"standoff_{rack['id']}_F{face + 1}_B{bay + 1:02}"
                for tier, height in enumerate(tiers):
                    cubby_id = f"{rack['id']}_F{face + 1}_B{bay + 1:02}_T{tier + 1}"
                    upper = tiers[tier + 1] if tier + 1 < len(tiers) else height + racks_cfg["top_clearance_m"]
                    clear = upper - SHELF_THICKNESS_M - height
                    if aruco["marker_scope"] == "cubby" or (rack["id"], face, bay) not in bay_markers:
                        marker_id = next_marker
                        next_marker += 1
                        markers.append({
                            "id": marker_id,
                            "kind": aruco["marker_scope"],
                            "ref": cubby_id if aruco["marker_scope"] == "cubby" else f"{rack['id']}_F{face + 1}_B{bay + 1:02}",
                            "position_m": [_r(face_x + normal * 0.003), _r(y), _r(height - SHELF_THICKNESS_M / 2 - 0.035)],
                            "normal_yaw": EAST if normal > 0 else WEST,
                            "size_m": marker_size,
                        })
                        bay_markers[(rack["id"], face, bay)] = marker_id
                    target = (face_x - normal * ITEM_FRONT_DEPTH_M, y, height + min(0.10, clear * 0.4))
                    approach = (-normal, 0.0, 0.0)
                    reports = [reachability.check(standoff_pose, target, approach, hw, tool) for tool in enabled_tools]
                    if clear < tool_height:
                        for report in reports:
                            report.update(reachable=False, reason=f"clear height {clear:.2f} m below tool clearance")
                    reachable_tools = [report["tool"] for report in reports if report["reachable"]]
                    cubbies.append({
                        "id": cubby_id,
                        "rack_id": rack["id"],
                        "face": face + 1,
                        "bay": bay + 1,
                        "tier": tier + 1,
                        "aisle_id": aisle["id"],
                        "shelf_height_m": height,
                        "clear_height_m": _r(clear),
                        "width_m": config.cubby_width_m,
                        "depth_m": config.cubby_depth_m,
                        "face_x_m": _r(face_x),
                        "center_y_m": _r(y),
                        "normal_yaw": EAST if normal > 0 else WEST,
                        "opening_center_m": [_r(face_x), _r(y), _r(height + clear / 2)],
                        "standoff_pose": standoff_pose,
                        "standoff_node": standoff_node,
                        "marker_id": bay_markers[(rack["id"], face, bay)],
                        "reachable_tools": reachable_tools,
                        "reachable": bool(reachable_tools),
                        "reach_check": reports,
                    })

    unreachable = [cubby["id"] for cubby in cubbies if not cubby["reachable"]]
    if unreachable:
        message = (f"{len(unreachable)} of {len(cubbies)} cubbies fail the analytic UR5 reach check "
                   f"(e.g. {unreachable[0]}: {cubbies[[c['id'] for c in cubbies].index(unreachable[0])]['reach_check'][0]['reason']})")
        if racks_cfg["unreachable_slot_policy"] == "reject":
            errors.append(f"store.racks.unreachable_slot_policy is reject: {message}; lower the shelf heights, "
                          "change the arm mount or set unreachable_slot_policy: flag")
        else:
            warnings.append(f"{message}; they are flagged as manual-only and left empty")

    tote_reports = _tote_reachability(config)
    for report in tote_reports:
        if not report["reachable"]:
            errors.append(f"hardware tote: {report['slot']} is not reachable by {report['tool']} "
                          f"({report['reason']}); the tote geometry is unsupported")
    for station in stations:
        for bin_ in station.get("bins", []):
            if station["robot_accessible"] and not bin_["reachable"]:
                errors.append(f"station {station['id']}: bin {bin_['id']} is not reachable from its approach pose")

    if config.dock_count and config.dock_count < config.robot_count:
        errors.append(f"facilities.charging.dock_count: {config.dock_count} docks for {config.robot_count} robots; "
                      "every GooseBot needs a spawn and charging dock (use dock_count: auto)")

    robots = []
    spawn_stations = [station for station in stations if station["kind"] in ("dock", "park")]
    for index, robot_id in enumerate(config.robot_ids()):
        station = spawn_stations[index % max(1, len(spawn_stations))] if spawn_stations else None
        robots.append({
            "id": robot_id,
            "namespace": f"/{robot_id}",
            "frame_prefix": f"{robot_id}/",
            "home_station": station["id"] if station else None,
            "spawn_pose": station["dock_pose"] if station else None,
            "tote_slots": config.tote_slot_names,
        })

    if errors:
        raise ConfigError(errors)

    from .nav_graph import build_nav_graph  # local import keeps module graph acyclic

    manifest = {
        "generator": {"name": "openaisle_layout", "version": GENERATOR_VERSION},
        "profile": config.profile,
        "store_id": config.data["project"]["store_id"],
        "store_name": store["name"],
        "config_sha256": config.sha256,
        "random_seed": config.seed,
        "frames": {"plan": "store", "map": "map",
                   "note": "Plan poses are design data; register them to the SLAM map before use."},
        "dimensions_m": {"width": _r(width), "length": _r(store_length)},
        "rack_geometry": {"depth_m": _r(depth), "length_m": _r(length), "height_m": _r(rack_height),
                          "shelf_heights_m": list(tiers), "cubby_width_m": config.cubby_width_m,
                          "cubby_depth_m": config.cubby_depth_m, "shelf_thickness_m": SHELF_THICKNESS_M,
                          "post_m": _r(config.rack_post_m)},
        "counts": {
            "racks": len(racks),
            "internal_aisles": len(aisles) - 2,
            "outer_corridors": 2,
            "cubbies": len(cubbies),
            "reachable_cubbies": len(cubbies) - len(unreachable),
            "markers": len(markers),
            "robots": len(robots),
            "tote_slots": config.order_slots * len(robots),
            "docks": config.dock_count,
            "dispatch_bays": config.dispatch_count,
            "replenishment_stations": config.restocking_count,
        },
        "aruco": {"dictionary": aruco["dictionary"], "marker_size_m": marker_size,
                  "marker_scope": aruco["marker_scope"], "reserved_station_ids": aruco["reserved_station_ids"]},
        "racks": racks,
        "aisles": aisles,
        "cross_aisles": cross_aisles,
        "stations": stations,
        "cubbies": cubbies,
        "markers": markers,
        "robots": robots,
        "tote": {"slots": config.tote_slot_names, "reach_check": tote_reports},
        "warnings": warnings,
    }
    manifest["nav_graph"] = build_nav_graph(manifest, standoff)
    return manifest


def _add_station_bins(config: Config, stations: list[dict]) -> None:
    hw = config.hardware
    enabled_tools = sorted(config.enabled_tools())
    for station in stations:
        kind = station["kind"]
        if kind == "replenishment":
            count = config.facilities["restocking"]["bins_per_station"]
            names = [f"{station['id'].upper()}_BIN_{index + 1}" for index in range(count)]
        elif kind == "exception":
            names = ["QUARANTINE_BIN"]
        elif kind == "reserve_storage":
            count = config.facilities["reserve_storage"]["bin_count"]
            names = [f"RESERVE_BIN_{index + 1:02}" for index in range(count)]
        else:
            continue
        r = station["rect"]
        sign = 1 if station["row"] == REAR else -1
        bins = []
        spacing = r["sx"] / len(names)
        for index, name in enumerate(names):
            x = r["cx"] - r["sx"] / 2 + spacing * (index + 0.5)
            y = station["face_y_m"] + sign * (BIN_SIZE_M[1] / 2 + 0.02)
            bin_ = {"id": name, "center_m": [_r(x), _r(y), BIN_TABLE_HEIGHT_M],
                    "size_m": [round(min(BIN_SIZE_M[0], spacing - 0.04), 3), BIN_SIZE_M[1], BIN_SIZE_M[2]]}
            if station["robot_accessible"]:
                approach = pose(x, station["face_y_m"] - sign * station_standoff_m(config), EAST)
                target = (x, y, BIN_TABLE_HEIGHT_M + 0.06)
                reports = [reachability.check(approach, target, (0.0, 0.0, -1.0), hw, tool) for tool in enabled_tools]
                bin_.update(approach_pose=approach, reach_check=reports,
                            reachable=all(report["reachable"] for report in reports))
            bins.append(bin_)
        station["bins"] = bins


def _assign_station_markers(stations: list[dict], size: float, base: dict) -> list[dict]:
    order = ("dock", "park", "dispatch", "replenishment", "exception", "maintenance", "receiving", "reserve_storage")
    markers = []
    for kind in order:
        for station in (s for s in stations if s["kind"] == kind):
            sign = 1 if station["row"] == REAR else -1
            facing = SOUTH if sign > 0 else NORTH
            targets = station.get("bins") or [None]
            for bin_ in targets:
                x = bin_["center_m"][0] if bin_ else station["rect"]["cx"]
                z = BIN_TABLE_HEIGHT_M - 0.07 if bin_ else 0.45
                marker = {
                    "id": len(markers),
                    "kind": "station",
                    "ref": bin_["id"] if bin_ else station["id"],
                    "station_id": station["id"],
                    "position_m": [_r(x), _r(station["face_y_m"] - sign * 0.003), _r(z)],
                    "normal_yaw": facing,
                    "size_m": size,
                }
                markers.append(marker)
                (bin_ if bin_ else station)["marker_id"] = marker["id"]
    return markers


def _tote_reachability(config: Config) -> list[dict]:
    hw = config.hardware
    rim = hw["tote"]["mount_xyz_m"][2] + hw["tote"]["outer_size_m"][2]
    reports = []
    home = pose(0.0, 0.0, 0.0)
    for name in config.tote_slot_names:
        slot = hw["tote"]["slots"][name]
        x, y, _ = slot["xyz_m"]
        target = (x, y, rim + hw["tote"]["release_height_above_rim_m"])
        for tool in sorted(config.enabled_tools()):
            report = reachability.check(home, target, (0.0, 0.0, -1.0), hw, tool)
            reports.append({"slot": name, **report})
    return reports
