"""Load, merge and validate the OpenAisle configuration.

The canonical file is ``config/openaisle.yaml``. A named profile in
``profiles/<name>.yaml`` beside it is deep-merged over the base: mappings merge
key by key and every other value, lists included, replaces the base value. The
merged result and the referenced hardware profile are validated against the
schemas below. Every problem is reported with its dotted path so that one run
lists everything that needs fixing.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import difflib
import hashlib
from math import isfinite
from pathlib import Path
import re

import yaml

GRASP_TYPES = ("MECHANICAL_GRIP", "PNEUMATIC_SUCTION")
GRIP_FORCES = ("LOW", "MEDIUM", "HIGH")
ARUCO_DICTIONARIES = {
    "DICT_4X4_50": 50, "DICT_4X4_100": 100, "DICT_4X4_250": 250, "DICT_4X4_1000": 1000,
    "DICT_5X5_50": 50, "DICT_5X5_100": 100, "DICT_5X5_250": 250, "DICT_5X5_1000": 1000,
    "DICT_6X6_50": 50, "DICT_6X6_100": 100, "DICT_6X6_250": 250, "DICT_6X6_1000": 1000,
    "DICT_7X7_50": 50, "DICT_7X7_100": 100, "DICT_7X7_250": 250, "DICT_7X7_1000": 1000,
    "DICT_ARUCO_ORIGINAL": 1024,
}
SHELF_THICKNESS_M = 0.04


class ConfigError(ValueError):
    """Raised with every validation problem found in a configuration."""

    def __init__(self, errors: list[str]):
        self.errors = list(errors)
        super().__init__("\n".join(f"- {error}" for error in self.errors) if len(errors) > 1 else errors[0])


# ---------------------------------------------------------------------------
# Schema primitives. Each validator takes (value, path, errors) and returns
# the normalised value, appending human-readable problems to ``errors``.


def _number(minimum=None, maximum=None, *, exclusive_min=False, integer=False):
    def check(value, path, errors):
        kind = "integer" if integer else "number"
        if type(value) is bool or not isinstance(value, int if integer else (int, float)):
            errors.append(f"{path}: expected a {kind}, got {value!r}")
            return value
        if not isfinite(value):
            errors.append(f"{path}: must be finite")
            return value
        if minimum is not None and (value <= minimum if exclusive_min else value < minimum):
            errors.append(f"{path}: must be {'>' if exclusive_min else '>='} {minimum}, got {value}")
        if maximum is not None and value > maximum:
            errors.append(f"{path}: must be <= {maximum}, got {value}")
        return value if integer else float(value)
    return check


def _positive(value, path, errors):
    return _number(0, exclusive_min=True)(value, path, errors)


def _count(minimum=1, maximum=None):
    return _number(minimum, maximum, integer=True)


def _boolean(value, path, errors):
    if type(value) is not bool:
        errors.append(f"{path}: expected true or false, got {value!r}")
    return value


def _string(pattern=None, hint=""):
    def check(value, path, errors):
        if not isinstance(value, str) or not value.strip():
            errors.append(f"{path}: expected a nonempty string, got {value!r}")
        elif pattern and not re.fullmatch(pattern, value):
            errors.append(f"{path}: {value!r} is invalid{': ' + hint if hint else ''}")
        return value
    return check


def _enum(*choices):
    def check(value, path, errors):
        if value not in choices:
            options = ", ".join(str(choice) for choice in choices)
            errors.append(f"{path}: {value!r} is not one of {options}")
        return value
    return check


def _list(item, minimum=0, maximum=None):
    def check(value, path, errors):
        if not isinstance(value, list):
            errors.append(f"{path}: expected a list, got {value!r}")
            return value
        if len(value) < minimum:
            errors.append(f"{path}: needs at least {minimum} entries")
        if maximum is not None and len(value) > maximum:
            errors.append(f"{path}: allows at most {maximum} entries")
        return [item(entry, f"{path}[{index}]", errors) for index, entry in enumerate(value)]
    return check


def _vector(length):
    return _list(_number(), length, length)


def _optional(inner):
    def check(value, path, errors):
        return None if value is None else inner(value, path, errors)
    return check


def _either(*validators):
    """Accept the value if any validator accepts it."""
    def check(value, path, errors):
        attempts = []
        for validator in validators:
            local: list[str] = []
            result = validator(value, path, local)
            if not local:
                return result
            attempts.extend(local)
        errors.append(attempts[0])
        return value
    return check


def _mapping_of(key, value_validator):
    def check(value, path, errors):
        if not isinstance(value, dict):
            errors.append(f"{path}: expected a mapping, got {value!r}")
            return value
        result = {}
        for name, entry in value.items():
            key(name, f"{path} key", errors)
            result[name] = value_validator(entry, f"{path}.{name}", errors)
        return result
    return check


def _schema(spec: dict, optional: tuple[str, ...] = ()):
    def check(value, path, errors):
        if not isinstance(value, dict):
            errors.append(f"{path or 'configuration'}: expected a mapping, got {value!r}")
            return value
        result = {}
        for name, entry in value.items():
            if name not in spec:
                hint = difflib.get_close_matches(str(name), list(spec), n=1)
                suggestion = f" (did you mean {hint[0]!r}?)" if hint else ""
                errors.append(f"{_join(path, name)}: unknown setting{suggestion}")
        for name, validator in spec.items():
            if name not in value:
                if name not in optional:
                    errors.append(f"{_join(path, name)}: missing required setting")
                continue
            result[name] = validator(value[name], _join(path, name), errors)
        return result
    return check


def _join(path: str, name) -> str:
    return f"{path}.{name}" if path else str(name)


_ID = r"[A-Za-z][A-Za-z0-9_\-]*"

PRODUCT_SCHEMA = _schema({
    "sku_id": _string(r"[A-Z0-9][A-Z0-9\-]*", "use uppercase letters, digits and hyphens"),
    "name": _string(),
    "category": _string(),
    "price": _positive,
    "shape": _enum("cylinder", "box"),
    "size_m": _list(_positive, 3, 3),
    "mass_kg": _positive,
    "friction": _number(0.05, 2.0),
    "grasp_type": _enum(*GRASP_TYPES),
    "grip_force": _enum(*GRIP_FORCES),
    "compatible_tools": _list(_enum(*GRASP_TYPES), 1, 2),
    "fragile": _boolean,
    "color": _list(_number(0.0, 1.0), 3, 3),
})

CONFIG_SCHEMA = _schema({
    "project": _schema({
        "name": _string(),
        "store_id": _string(_ID, "start with a letter; use letters, digits, '_' or '-'"),
    }),
    "store": _schema({
        "name": _string(),
        "layout_mode": _enum("procedural"),
        "auto_calculate_dimensions": _boolean,
        "dimensions_m": _optional(_schema({"width": _positive, "length": _positive})),
        "racks": _schema({
            "count": _count(1, 60),
            "double_sided": _boolean,
            "cubbies_per_tier": _count(1, 60),
            "shelf_heights_m": _list(_positive, 1, 8),
            "cubby_width_m": _number(0.2, 3.0),
            "cubby_depth_m": _number(0.2, 1.5),
            "top_clearance_m": _number(0.1, 2.0),
            "unreachable_slot_policy": _enum("flag", "reject"),
        }),
        "aisles": _schema({
            "width_m": _number(0.5, 10.0),
            "cross_aisle_width_m": _number(0.5, 10.0),
            "traffic_locking": _boolean,
            "single_lane": _enum("auto", "always", "never"),
            "standoff_m": _number(0.1, 3.0),
            "lease_s": _number(1.0, 3600.0),
        }),
        "stations": _schema({
            "footprint_m": _list(_number(0.5, 10.0), 2, 2),
            "gap_m": _number(0.0, 10.0),
            "wall_clearance_m": _number(0.0, 10.0),
        }),
    }),
    "fleet": _schema({
        "robot_count": _count(1, 64),
        "namespace_prefix": _string(r"[A-Za-z][A-Za-z0-9_]*", "start with a letter; use letters, digits or '_'"),
        "hardware_profile": _string(r"[A-Za-z0-9_\-]+"),
        "order_slots_per_robot": _count(1, 16),
        "heartbeat_timeout_s": _number(0.5, 300.0),
        "initial_mode": _enum("IDLE", "FULFILLMENT_ACTIVE", "NIGHT_SHIFT"),
        "battery": _schema({
            "enabled": _boolean,
            "low_threshold_pct": _number(1, 99),
            "recharge_target_pct": _number(1, 100),
        }),
        "dual_gripper": _schema({
            "type": _enum("fixed_angled_mount"),
            "mechanical_enabled": _boolean,
            "suction_enabled": _boolean,
        }),
    }),
    "facilities": _schema({
        "goods_receiving": _schema({"enabled": _boolean}),
        "reserve_storage": _schema({"enabled": _boolean, "bin_count": _count(1, 200)}),
        "restocking": _schema({
            "enabled": _boolean,
            "station_count": _count(1, 32),
            "bins_per_station": _count(1, 4),
            "automatic_replenishment": _boolean,
            "night_shift": _boolean,
        }),
        "exception_handling": _schema({"enabled": _boolean}),
        "maintenance": _schema({"enabled": _boolean}),
        "charging": _schema({"enabled": _boolean, "dock_count": _either(_enum("auto"), _count(1, 64))}),
        "dispatch": _schema({"enabled": _boolean, "bay_count": _count(1, 64)}),
    }),
    "catalog": _schema({
        "facing_gap_m": _schema({name: _number(0.0, 0.5) for name in GRASP_TYPES}),
        "products": _list(PRODUCT_SCHEMA, 1),
    }),
    "inventory": _schema({
        "initial_fill_ratio": _number(0.0, 1.0),
        "reorder_point_ratio": _number(0.0, 1.0),
        "reserve_units_per_sku": _count(0, 100000),
        "replenishment_bin_units": _count(0, 1000),
        "order_max_lines": _count(1, 100),
        "order_max_units_per_line": _count(1, 1000),
    }),
    "perception": _schema({
        "aruco": _schema({
            "dictionary": _enum(*ARUCO_DICTIONARIES),
            "marker_size_m": _number(0.02, 0.5),
            "marker_scope": _enum("cubby", "bay"),
            "reserved_station_ids": _count(0, 1000),
        }),
        "rgbd_enabled": _boolean,
        "min_marker_observations": _count(1, 1000),
        "max_marker_position_spread_m": _number(0.001, 1.0),
        "audit_auto_update_confidence": _number(0.5, 1.0),
    }),
    "simulation": _schema({
        "engine": _enum("gazebo"),
        "gui": _boolean,
        "use_sim_time": _boolean,
        "random_seed": _count(0, 2**31 - 1),
        "spawn_products": _boolean,
        "render_engine": _enum("ogre2", "ogre"),
        "physics_engine": _enum("bullet-featherstone", "dart"),
        "max_step_size_s": _number(0.0005, 0.01),
        "item_physics": _enum("on_demand", "always"),
        "sensor_rates_hz": _schema({
            "lidar": _number(0.5, 100.0),
            "camera": _number(0.5, 60.0),
            "imu": _number(1.0, 1000.0),
        }),
    }),
    "web": _schema({
        "enabled": _boolean,
        "host": _string(),
        "port": _count(1, 65535),
        "admin_token_env": _string(r"[A-Z_][A-Z0-9_]*"),
    }),
    "analytics": _schema({
        "enabled": _boolean,
        "pose_sample_hz": _number(0.1, 50.0),
        "heatmap_cell_size_m": _number(0.05, 5.0),
        "dashboard_refresh_s": _number(0.2, 60.0),
        "max_pose_gap_s": _number(0.1, 60.0),
        "min_grasp_attempts_for_recommendation": _count(1, 100000),
        "raw_retention_days": _count(1, 3650),
        "export_formats": _list(_enum("csv", "json"), 1, 2),
    }),
})

HARDWARE_SCHEMA = _schema({
    "name": _string(),
    "description": _string(),
    "base": _schema({
        "length_m": _positive, "width_m": _positive, "height_m": _positive,
        "chassis_mass_kg": _positive, "wheel_radius_m": _positive, "wheel_width_m": _positive,
        "wheelbase_m": _positive, "track_m": _positive, "max_linear_mps": _positive,
        "max_angular_rps": _positive, "max_linear_accel_mps2": _positive, "max_angular_accel_rps2": _positive,
        "footprint_margin_m": _number(0.0, 1.0),
        "side_clearance_m": _number(0.0, 2.0), "riser_height_m": _number(0.0, 2.0),
    }),
    "arm": _schema({
        "model": _enum("ur5"),
        "planning_group": _string(),
        "link_prefix": _string(r"[a-z0-9_]*"),
        "mount_xyz_m": _vector(3),
        "mount_rpy": _vector(3),
        "dh": _schema({name: _number() for name in ("d1", "a2", "a3", "d4", "d5", "d6")}),
        "link_masses_kg": _list(_positive, 6, 6),
        "joint_limits": _schema({
            "position_rad": _positive,
            "velocity_rps": _list(_positive, 6, 6),
            "effort_nm": _list(_positive, 6, 6),
        }),
        "payload_kg": _positive,
        "reach_m": _positive,
        "reach_margin": _number(0.5, 1.0),
        "min_reach_m": _number(0.0, 1.0),
        "stow_joint_positions": _vector(6),
        "observe_joint_positions": _vector(6),
    }),
    "dual_gripper": _schema({
        "type": _enum("fixed_angled_mount"),
        "bracket_mass_kg": _positive,
        "bracket_angle_rad": _number(0.0, 1.5708),
        "mount_offset_m": _number(0.0, 0.2),
        "mechanical": _schema({
            "tcp_offset_m": _positive, "mass_kg": _positive, "max_opening_m": _positive,
            "finger_length_m": _positive, "finger_thickness_m": _positive,
            "force_presets_n": _schema({name: _positive for name in GRIP_FORCES}),
        }),
        "suction": _schema({
            "tcp_offset_m": _positive, "mass_kg": _positive, "cup_count": _count(1, 8),
            "cup_diameter_m": _positive, "cup_spacing_m": _number(0.0, 0.5),
            "vacuum_presets_kpa": _schema({name: _number(-101.0, 0.0) for name in GRIP_FORCES}),
            "seal_threshold_kpa": _number(-101.0, 0.0),
        }),
        "tool_clearance_height_m": _positive,
    }),
    "tote": _schema({
        "supported_slot_counts": _list(_count(1, 16), 1),
        "mount_xyz_m": _vector(3),
        "outer_size_m": _list(_positive, 3, 3),
        "wall_m": _positive,
        "slots": _mapping_of(_string(r"CRATE_SLOT_[A-Z]"), _schema({
            "xyz_m": _vector(3), "size_m": _list(_positive, 3, 3),
        })),
        "max_units_per_slot": _count(1, 100),
        "release_height_above_rim_m": _number(0.0, 0.5),
    }),
    "sensors": _schema({
        "lidar": _schema({
            "xyz_m": _vector(3), "fov_rad": _number(0.1, 6.2832), "samples": _count(16, 4096),
            "range_min_m": _positive, "range_max_m": _positive,
        }),
        "imu": _schema({"xyz_m": _vector(3)}),
        "wrist_camera": _schema({
            "xyz_m": _vector(3), "rpy": _vector(3), "width": _count(32, 4096), "height": _count(32, 4096),
            "hfov_rad": _number(0.1, 3.0), "near_m": _positive, "far_m": _positive,
        }),
        "front_camera": _schema({
            "xyz_m": _vector(3), "pitch_rad": _number(-1.5, 1.5), "width": _count(32, 4096),
            "height": _count(32, 4096), "hfov_rad": _number(0.1, 3.0), "rate_hz": _number(0.5, 30.0),
        }),
    }),
    "battery": _schema({
        "capacity_wh": _positive, "idle_w": _number(0.0), "drive_w_per_mps": _number(0.0),
        "arm_active_w": _number(0.0), "charge_w": _positive,
    }),
})


# ---------------------------------------------------------------------------
# Loading and merging.


def read_mapping(path: Path) -> dict:
    try:
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError as error:
        raise ConfigError([f"{path}: file not found"]) from error
    except yaml.YAMLError as error:
        raise ConfigError([f"{path}: invalid YAML: {error}"]) from error
    if data is None:
        data = {}
    if not isinstance(data, dict):
        raise ConfigError([f"{path}: expected a YAML mapping at the top level"])
    return data


def deep_merge(base: dict, override: dict, prefix: str = "") -> dict:
    """Merge ``override`` into a copy of ``base``; lists and scalars replace.

    Keys absent from the base are rejected so that a typo in a profile cannot
    silently add an unused setting.
    """
    result = dict(base)
    errors = []
    for key, value in override.items():
        path = f"{prefix}{key}"
        if key not in base:
            hint = difflib.get_close_matches(str(key), [str(name) for name in base], n=1)
            errors.append(f"{path}: unknown profile setting" + (f" (did you mean {hint[0]!r}?)" if hint else ""))
            continue
        if isinstance(value, dict) and isinstance(base[key], dict):
            try:
                result[key] = deep_merge(base[key], value, f"{path}.")
            except ConfigError as error:
                errors.extend(error.errors)
        else:
            result[key] = value
    if errors:
        raise ConfigError(errors)
    return result


def canonical_yaml(data: dict) -> str:
    return yaml.safe_dump(data, sort_keys=True, default_flow_style=False)


@dataclass(frozen=True)
class Config:
    """A validated configuration with convenience accessors.

    ``data`` holds the resolved store configuration and ``hardware`` the
    resolved hardware profile. Both are plain dictionaries so that they can be
    written back out verbatim with each generated run.
    """

    data: dict
    hardware: dict
    profile: str
    source: str
    sha256: str
    warnings: tuple[str, ...] = field(default=())

    # Store geometry -------------------------------------------------------
    @property
    def racks(self) -> dict:
        return self.data["store"]["racks"]

    @property
    def aisles(self) -> dict:
        return self.data["store"]["aisles"]

    @property
    def rack_count(self) -> int:
        return self.racks["count"]

    @property
    def faces(self) -> int:
        return 2 if self.racks["double_sided"] else 1

    @property
    def bays(self) -> int:
        return self.racks["cubbies_per_tier"]

    @property
    def shelf_heights_m(self) -> tuple[float, ...]:
        return tuple(self.racks["shelf_heights_m"])

    @property
    def cubby_width_m(self) -> float:
        return self.racks["cubby_width_m"]

    @property
    def cubby_depth_m(self) -> float:
        return self.racks["cubby_depth_m"]

    @property
    def rack_post_m(self) -> float:
        """Square upright section; uprights straddle every bay boundary at the rack faces."""
        return min(0.08, self.cubby_width_m / 6, self.cubby_depth_m / 6)

    @property
    def aisle_width_m(self) -> float:
        return self.aisles["width_m"]

    @property
    def cross_aisle_width_m(self) -> float:
        return self.aisles["cross_aisle_width_m"]

    # Fleet ------------------------------------------------------------------
    @property
    def fleet(self) -> dict:
        return self.data["fleet"]

    @property
    def robot_count(self) -> int:
        return self.fleet["robot_count"]

    @property
    def namespace_prefix(self) -> str:
        return self.fleet["namespace_prefix"]

    @property
    def order_slots(self) -> int:
        return self.fleet["order_slots_per_robot"]

    @property
    def tote_slot_names(self) -> list[str]:
        return sorted(self.hardware["tote"]["slots"])[: self.order_slots]

    # Facilities -------------------------------------------------------------
    @property
    def facilities(self) -> dict:
        return self.data["facilities"]

    @property
    def dock_count(self) -> int:
        charging = self.facilities["charging"]
        if not charging["enabled"]:
            return 0
        return self.robot_count if charging["dock_count"] == "auto" else charging["dock_count"]

    @property
    def restocking_count(self) -> int:
        restocking = self.facilities["restocking"]
        return restocking["station_count"] if restocking["enabled"] else 0

    @property
    def dispatch_count(self) -> int:
        dispatch = self.facilities["dispatch"]
        return dispatch["bay_count"] if dispatch["enabled"] else 0

    @property
    def products(self) -> list[dict]:
        return self.data["catalog"]["products"]

    @property
    def seed(self) -> int:
        return self.data["simulation"]["random_seed"]

    def enabled_tools(self) -> set[str]:
        gripper = self.fleet["dual_gripper"]
        tools = set()
        if gripper["mechanical_enabled"]:
            tools.add("MECHANICAL_GRIP")
        if gripper["suction_enabled"]:
            tools.add("PNEUMATIC_SUCTION")
        return tools

    def robot_ids(self) -> list[str]:
        return [f"{self.namespace_prefix}_{index + 1}" for index in range(self.robot_count)]


def _semantic_checks(data: dict, hardware: dict) -> tuple[list[str], list[str]]:
    errors: list[str] = []
    warnings: list[str] = []
    racks = data["store"]["racks"]
    heights = racks["shelf_heights_m"]
    for lower, upper in zip(heights, heights[1:]):
        if upper - lower <= SHELF_THICKNESS_M + hardware["dual_gripper"]["tool_clearance_height_m"]:
            errors.append(
                f"store.racks.shelf_heights_m: tiers {lower} and {upper} leave less than the "
                f"{SHELF_THICKNESS_M} m shelf plus {hardware['dual_gripper']['tool_clearance_height_m']} m "
                "tool clearance; increase the spacing")
    if heights and heights[0] < SHELF_THICKNESS_M:
        errors.append(f"store.racks.shelf_heights_m: lowest shelf must be at least {SHELF_THICKNESS_M} m")

    store = data["store"]
    if not store["auto_calculate_dimensions"] and store.get("dimensions_m") is None:
        errors.append("store.dimensions_m: required when store.auto_calculate_dimensions is false")

    fleet = data["fleet"]
    battery = fleet["battery"]
    if battery["recharge_target_pct"] <= battery["low_threshold_pct"]:
        errors.append("fleet.battery.recharge_target_pct: must be above fleet.battery.low_threshold_pct")

    tote = hardware["tote"]
    if fleet["order_slots_per_robot"] not in tote["supported_slot_counts"]:
        errors.append(
            f"fleet.order_slots_per_robot: {fleet['order_slots_per_robot']} compartments are not supported by "
            f"hardware profile {hardware['name']!r} (supported: {tote['supported_slot_counts']})")
    if len(tote["slots"]) < fleet["order_slots_per_robot"]:
        errors.append(f"hardware tote.slots: defines {len(tote['slots'])} compartments, fewer than requested")

    gripper = fleet["dual_gripper"]
    enabled = {name for name, flag in (("MECHANICAL_GRIP", gripper["mechanical_enabled"]),
                                        ("PNEUMATIC_SUCTION", gripper["suction_enabled"])) if flag}
    if not enabled:
        errors.append("fleet.dual_gripper: at least one of mechanical_enabled or suction_enabled must be true")

    hw_gripper = hardware["dual_gripper"]
    tool_mass = hw_gripper["bracket_mass_kg"] + hw_gripper["mechanical"]["mass_kg"] + hw_gripper["suction"]["mass_kg"]
    payload = hardware["arm"]["payload_kg"]
    if tool_mass >= payload:
        errors.append(f"hardware dual_gripper: tool mass {tool_mass:.2f} kg leaves no payload on a {payload} kg arm")
    opening = hw_gripper["mechanical"]["max_opening_m"]
    top_room = racks["top_clearance_m"] - SHELF_THICKNESS_M

    seen: set[str] = set()
    for index, product in enumerate(data["catalog"]["products"]):
        path = f"catalog.products[{index}] ({product['sku_id']})"
        if product["sku_id"] in seen:
            errors.append(f"{path}: duplicate sku_id")
        seen.add(product["sku_id"])
        if product["grasp_type"] not in product["compatible_tools"]:
            errors.append(f"{path}: grasp_type {product['grasp_type']} must be listed in compatible_tools")
        # Items are approached horizontally through the cubby front: the jaws close
        # across the item width (size_m[1]) and suction cups seal on the front face.
        if "MECHANICAL_GRIP" in product["compatible_tools"]:
            width = product["size_m"][1]
            if width > opening:
                errors.append(
                    f"{path}: MECHANICAL_GRIP listed but the {width} m front width exceeds the "
                    f"{opening} m jaw opening; remove it from compatible_tools or stock the item narrow side out")
        if "PNEUMATIC_SUCTION" in product["compatible_tools"]:
            suction = hw_gripper["suction"]
            span = suction["cup_diameter_m"] + (suction["cup_count"] - 1) * suction["cup_spacing_m"]
            if product["shape"] == "cylinder":
                errors.append(f"{path}: PNEUMATIC_SUCTION listed for a cylinder; the curved front face cannot "
                              "seal, remove it from compatible_tools")
            elif product["size_m"][2] < span or product["size_m"][1] < suction["cup_diameter_m"]:
                errors.append(f"{path}: front face is too small for the {span:.3f} m suction cup assembly")
        if not set(product["compatible_tools"]) & enabled:
            warnings.append(f"{path}: no compatible tool is enabled; the SKU cannot be picked by robots")
        if product["mass_kg"] + tool_mass > payload:
            errors.append(f"{path}: {product['mass_kg']} kg plus {tool_mass:.2f} kg of tooling exceeds the "
                          f"{payload} kg arm payload")
        if product["size_m"][1] > racks["cubby_width_m"] - 0.06:
            errors.append(f"{path}: width {product['size_m'][1]} m does not fit a "
                          f"{racks['cubby_width_m']} m cubby")
        if product["size_m"][0] > racks["cubby_depth_m"]:
            errors.append(f"{path}: depth {product['size_m'][0]} m does not fit a "
                          f"{racks['cubby_depth_m']} m deep cubby")
        if product["size_m"][2] > top_room and len(heights) == 1:
            errors.append(f"{path}: height {product['size_m'][2]} m exceeds the top clearance")

    inventory = data["inventory"]
    if inventory["reorder_point_ratio"] > 1.0:
        errors.append("inventory.reorder_point_ratio: must be at most 1.0")

    aruco = data["perception"]["aruco"]
    capacity = ARUCO_DICTIONARIES[aruco["dictionary"]]
    faces = 2 if racks["double_sided"] else 1
    markers = racks["count"] * faces * racks["cubbies_per_tier"]
    if aruco["marker_scope"] == "cubby":
        markers *= len(heights)
    needed = markers + aruco["reserved_station_ids"]
    if needed > capacity:
        errors.append(
            f"perception.aruco: {markers} shelf markers plus {aruco['reserved_station_ids']} reserved station IDs "
            f"need {needed} IDs but {aruco['dictionary']} holds {capacity}; set marker_scope: bay, choose a larger "
            "dictionary or reduce the rack count")

    analytics = data["analytics"]
    if analytics["max_pose_gap_s"] < 1.0 / analytics["pose_sample_hz"]:
        errors.append("analytics.max_pose_gap_s: must be at least one pose sample period")
    return errors, warnings


def validate(data: dict, hardware: dict, *, profile: str = "custom", source: str = "<memory>") -> Config:
    errors: list[str] = []
    normalized = CONFIG_SCHEMA(data, "", errors)
    hw_errors: list[str] = []
    normalized_hw = HARDWARE_SCHEMA(hardware, "", hw_errors)
    errors.extend(f"hardware profile: {error}" for error in hw_errors)
    if errors:
        raise ConfigError(errors)
    semantic, warnings = _semantic_checks(normalized, normalized_hw)
    if semantic:
        raise ConfigError(semantic)
    digest = hashlib.sha256((canonical_yaml(normalized) + canonical_yaml(normalized_hw)).encode("utf-8")).hexdigest()
    return Config(normalized, normalized_hw, profile, source, digest, tuple(warnings))


def profile_names(path: Path) -> list[str]:
    folder = Path(path).parent / "profiles"
    return sorted(item.stem for item in folder.glob("*.yaml")) if folder.is_dir() else []


def resolve(path: Path, profile: str | None = "small") -> tuple[dict, dict]:
    """Return the merged store configuration and its hardware profile, unvalidated."""
    path = Path(path)
    data = read_mapping(path)
    if profile:
        if not re.fullmatch(r"[a-z][a-z0-9_-]*", profile):
            raise ConfigError(["profile: names start with a lowercase letter and use lowercase letters, digits, "
                               "'_' or '-'"])
        profile_path = path.parent / "profiles" / f"{profile}.yaml"
        if profile_path.is_file():
            data = deep_merge(data, read_mapping(profile_path))
        elif profile != "small":
            available = ", ".join(profile_names(path)) or "none"
            raise ConfigError([f"profile: {profile!r} not found in {profile_path.parent} (available: {available})"])
    hardware_name = (data.get("fleet") or {}).get("hardware_profile")
    if not isinstance(hardware_name, str) or not re.fullmatch(r"[A-Za-z0-9_\-]+", hardware_name or ""):
        raise ConfigError(["fleet.hardware_profile: must name a file in config/robots/"])
    hardware = read_mapping(path.parent / "robots" / f"{hardware_name}.yaml")
    return data, hardware


def load_config(path: Path, profile: str | None = "small") -> tuple[Config, dict]:
    """Load ``path``, apply ``profile`` and validate. Returns (config, resolved data)."""
    data, hardware = resolve(path, profile)
    config = validate(data, hardware, profile=profile or "base", source=str(path))
    return config, config.data
