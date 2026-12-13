"""Assign SKUs to shelf slots and derive the initial inventory records.

The seed and the simulated item placements come from the same configuration
and random seed, so the database and the Gazebo world start consistent.
Simulated item poses are written to a separate ground-truth file that is used
for evaluation only; operational nodes must not read it.
"""

from __future__ import annotations

import random

from .config import Config

FRONT_MARGIN_M = 0.03
SIDE_MARGIN_M = 0.02  # clearance from the rack uprights, which take half their width from each side
BIN_MARGIN_M = 0.03   # clearance from a bin's walls
SEED_LOT = "SEED"


def item_width(product: dict) -> float:
    return product["size_m"][1]


def item_depth(product: dict) -> float:
    return product["size_m"][0]


def facing_pitch(config: Config, product: dict) -> float:
    return item_width(product) + config.data["catalog"]["facing_gap_m"][product["grasp_type"]]


def side_clearance(config: Config) -> float:
    """Distance from a cubby's side boundary that stock keeps free (upright half-width plus margin)."""
    return config.rack_post_m / 2 + SIDE_MARGIN_M


def slot_capacity(config: Config, product: dict, slot_width: float, side: float | None = None) -> int:
    """Number of front-row facings of ``product`` that fit across a slot (``side`` kept free at each edge)."""
    gap = config.data["catalog"]["facing_gap_m"][product["grasp_type"]]
    usable = slot_width - 2 * (side_clearance(config) if side is None else side) + gap
    return max(0, int(usable // (item_width(product) + gap)))


def facing_offsets(config: Config, product: dict, capacity: int) -> list[float]:
    """Lateral offsets of facing positions, left to right, centred on the slot."""
    pitch = facing_pitch(config, product)
    return [(index - (capacity - 1) / 2) * pitch for index in range(capacity)]


def _eligible(config: Config, product: dict, cubby: dict) -> bool:
    tools = set(product["compatible_tools"]) & set(cubby["reachable_tools"])
    return (bool(tools) and product["size_m"][2] + 0.02 <= cubby["clear_height_m"]
            and product["size_m"][0] <= cubby["depth_m"] - FRONT_MARGIN_M
            and slot_capacity(config, product, cubby["width_m"]) >= 1)


def build_inventory_seed(config: Config, manifest: dict) -> tuple[dict, dict]:
    rng = random.Random(config.seed)
    inventory = config.data["inventory"]
    spawn = config.data["simulation"]["spawn_products"]
    products = sorted(config.products, key=lambda item: item["sku_id"])
    by_sku = {product["sku_id"]: product for product in products}
    rotation = list(products)
    rng.shuffle(rotation)
    pointer = 0

    locations: list[dict] = []
    balances: list[dict] = []
    items: list[dict] = []

    for cubby in sorted(manifest["cubbies"], key=lambda item: item["id"]):
        product = None
        for step in range(len(rotation)):
            candidate = rotation[(pointer + step) % len(rotation)]
            if cubby["reachable"] and _eligible(config, candidate, cubby):
                product = candidate
                pointer = (pointer + step + 1) % len(rotation)
                break
        location = {
            "location_id": cubby["id"],
            "location_type": "SHELF_SLOT",
            "aisle_id": cubby["aisle_id"],
            "rack_id": cubby["rack_id"],
            "face": cubby["face"],
            "bay": cubby["bay"],
            "tier": cubby["tier"],
            "marker_id": cubby["marker_id"],
            "standoff_node": cubby["standoff_node"],
            "standoff_pose": cubby["standoff_pose"],
            "position_m": cubby["opening_center_m"],
            "reachable_tools": cubby["reachable_tools"],
            "enabled": product is not None,
            "permitted_sku": product["sku_id"] if product else None,
            "capacity": 0,
            "reorder_point": 0,
            "target_qty": 0,
            "placement_pattern": "single_row_left_to_right",
        }
        if product:
            capacity = slot_capacity(config, product, cubby["width_m"])
            on_hand = 0
            if spawn:
                on_hand = round(capacity * inventory["initial_fill_ratio"]) + rng.choice((-1, 0, 0, 1))
                on_hand = max(0, min(capacity, on_hand))
            location.update(capacity=capacity, target_qty=capacity,
                            reorder_point=max(1, round(capacity * inventory["reorder_point_ratio"])))
            if on_hand:
                balances.append({"location_id": cubby["id"], "sku_id": product["sku_id"], "lot": SEED_LOT,
                                 "on_hand": on_hand})
            normal = 1 if abs(cubby["normal_yaw"]) < 1e-6 else -1
            x = cubby["face_x_m"] - normal * (FRONT_MARGIN_M + item_depth(product) / 2)
            for index, offset in enumerate(facing_offsets(config, product, capacity)[:on_hand]):
                items.append(_item(product, cubby["id"], index, x, cubby["center_y_m"] + offset,
                                   cubby["shelf_height_m"] + product["size_m"][2] / 2 + 0.001))
        locations.append(location)

    slot_counts = {}
    for location in locations:
        if location["permitted_sku"]:
            slot_counts[location["permitted_sku"]] = slot_counts.get(location["permitted_sku"], 0) + 1
    stocked = sorted(slot_counts, key=lambda sku: (-slot_counts[sku], sku)) or [p["sku_id"] for p in products]

    replenishment_index = 0
    reserve_index = 0
    reserve_bins = []
    for station in manifest["stations"]:
        if station["kind"] == "dispatch":
            locations.append({"location_id": station["id"].upper(), "location_type": "DISPATCH_BAY",
                              "station_id": station["id"], "label": station.get("label"), "enabled": True,
                              "capacity": 4, "marker_id": station.get("marker_id")})
        elif station["kind"] == "receiving":
            locations.append({"location_id": "RECEIVING", "location_type": "RECEIVING",
                              "station_id": station["id"], "enabled": True, "capacity": 100000,
                              "marker_id": station.get("marker_id")})
        for bin_ in station.get("bins", []):
            kind = {"replenishment": "REPLENISHMENT_BIN", "exception": "QUARANTINE_BIN",
                    "reserve_storage": "RESERVE_BIN"}[station["kind"]]
            location = {"location_id": bin_["id"], "location_type": kind, "station_id": station["id"],
                        "marker_id": bin_.get("marker_id"), "position_m": bin_["center_m"],
                        "size_m": bin_["size_m"], "enabled": True, "capacity": 0, "permitted_sku": None}
            if "approach_pose" in bin_:
                location["approach_pose"] = bin_["approach_pose"]
                location["approach_node"] = f"approach_{bin_['id']}"
            if kind == "REPLENISHMENT_BIN":
                sku = stocked[replenishment_index % len(stocked)]
                replenishment_index += 1
                product = by_sku[sku]
                across = slot_capacity(config, product, bin_["size_m"][0], side=BIN_MARGIN_M)
                gap = config.data["catalog"]["facing_gap_m"][product["grasp_type"]]
                rows = max(1, int((bin_["size_m"][1] - 2 * BIN_MARGIN_M + gap) // (item_depth(product) + gap)))
                capacity = across * rows
                units = min(capacity, inventory["replenishment_bin_units"]) if spawn else 0
                location.update(capacity=capacity, permitted_sku=sku)
                if units:
                    balances.append({"location_id": bin_["id"], "sku_id": sku, "lot": SEED_LOT, "on_hand": units})
                offsets = facing_offsets(config, product, across)
                row_pitch = item_depth(product) + gap
                sign = 1 if bin_["center_m"][1] > 0 else -1
                for index in range(units):
                    row, column = divmod(index, across)
                    y = bin_["center_m"][1] - sign * ((rows - 1) / 2 - row) * row_pitch
                    items.append(_item(product, bin_["id"], index, bin_["center_m"][0] + offsets[column], y,
                                       bin_["center_m"][2] + 0.011 + product["size_m"][2] / 2, yaw=1.5708))
            elif kind == "QUARANTINE_BIN":
                location["capacity"] = 20
            elif kind == "RESERVE_BIN":
                location["capacity"] = 100000
                reserve_bins.append(location)
            locations.append(location)

    if reserve_bins and inventory["reserve_units_per_sku"]:
        for product in products:
            target = reserve_bins[reserve_index % len(reserve_bins)]
            reserve_index += 1
            balances.append({"location_id": target["location_id"], "sku_id": product["sku_id"], "lot": SEED_LOT,
                             "on_hand": inventory["reserve_units_per_sku"]})

    for robot in manifest["robots"]:
        for slot in robot["tote_slots"]:
            locations.append({"location_id": f"TOTE:{robot['id']}:{slot}", "location_type": "TOTE_COMPARTMENT",
                              "robot_id": robot["id"], "enabled": True,
                              "capacity": config.hardware["tote"]["max_units_per_slot"]})
        locations.append({"location_id": f"GRIPPER:{robot['id']}", "location_type": "GRIPPER",
                          "robot_id": robot["id"], "enabled": True, "capacity": 1})

    seed = {
        "store_id": manifest["store_id"],
        "config_sha256": manifest["config_sha256"],
        "random_seed": config.seed,
        "lot": SEED_LOT,
        "products": [{key: product[key] for key in (
            "sku_id", "name", "category", "price", "shape", "size_m", "mass_kg", "grasp_type", "grip_force",
            "compatible_tools", "fragile", "color", "friction")} for product in products],
        "locations": locations,
        "balances": balances,
    }
    ground_truth = {
        "purpose": "Simulation ground truth for evaluation only. Operational perception must not read this file.",
        "config_sha256": manifest["config_sha256"],
        "items": items,
    }
    return seed, ground_truth


def _item(product: dict, location_id: str, index: int, x: float, y: float, z: float, yaw: float = 0.0) -> dict:
    return {
        "model": f"item_{location_id}_{index + 1:02}",
        "sku_id": product["sku_id"],
        "location_id": location_id,
        "pose": [round(x, 4), round(y, 4), round(z, 4), yaw],
        "compatible_tools": product["compatible_tools"],
    }
