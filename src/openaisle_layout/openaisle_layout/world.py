"""Render a generated layout as a Gazebo (SDF 1.9) world.

Static geometry (shell, racks with backplates and bay dividers, stations,
bins, chargers) is grouped into one static model per rack or station. Stocked
items are separate dynamic models with mass, inertia and friction so they can
be pushed, grasped and dropped. ArUco markers are textured quads using the
PNG files written by :mod:`openaisle_layout.markers`; texture paths are
relative to the world file, so the launch file adds the run directory to
``GZ_SIM_RESOURCE_PATH``.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET

from .config import SHELF_THICKNESS_M, Config
from .markers import physical_panel_size

CONCRETE = "0.52 0.55 0.56 1"
RACK_BLUE = "0.10 0.24 0.35 1"
BEAM_ORANGE = "0.86 0.35 0.10 1"
YELLOW = "0.96 0.71 0.16 1"
WHITE = "0.92 0.93 0.89 1"
PANEL = "0.36 0.41 0.44 1"
CARTON_COLORS = ("0.66 0.46 0.25 1", "0.81 0.65 0.41 1", "0.54 0.37 0.20 1")
ZONE_COLORS = {
    "receiving": "0.18 0.47 0.61 1",
    "reserve_storage": "0.51 0.35 0.22 1",
    "replenishment": "0.63 0.39 0.20 1",
    "exception": "0.66 0.18 0.18 1",
    "maintenance": "0.40 0.40 0.45 1",
    "dock": "0.16 0.49 0.41 1",
    "park": "0.30 0.45 0.40 1",
    "dispatch": "0.20 0.36 0.57 1",
}
DIGITS = ("abcdef", "bc", "abdeg", "abcdg", "bcfg", "acdfg", "acdefg", "abc", "abcdefg", "abcdfg")


def _fmt(values) -> str:
    return " ".join(f"{value:.9g}" for value in values)


def _model(world, name, xyz=(0, 0, 0), yaw=0.0, static=True):
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true" if static else "false"
    ET.SubElement(model, "pose").text = _fmt((*xyz, 0, 0, yaw))
    return model


def _static_link(world, name, xyz=(0, 0, 0)):
    return ET.SubElement(_model(world, name, xyz), "link", name="geometry")


def _material(element, color):
    material = ET.SubElement(element, "material")
    ET.SubElement(material, "ambient").text = color
    ET.SubElement(material, "diffuse").text = color


def _box(link, name, xyz, size, color, *, collision=True, yaw=0.0):
    for kind in ("collision", "visual") if collision else ("visual",):
        element = ET.SubElement(link, kind, name=f"{name}_{kind}")
        ET.SubElement(element, "pose").text = _fmt((*xyz, 0, 0, yaw))
        box = ET.SubElement(ET.SubElement(element, "geometry"), "box")
        ET.SubElement(box, "size").text = _fmt(size)
        if kind == "visual":
            _material(element, color)


def _marker(link, marker, local_xyz, local_yaw, dictionary):
    size = physical_panel_size(marker["size_m"], dictionary)
    visual = ET.SubElement(link, "visual", name=f"aruco_{marker['id']}")
    ET.SubElement(visual, "pose").text = _fmt((*local_xyz, 0, 0, local_yaw))
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = "markers/marker_quad.obj"
    ET.SubElement(mesh, "scale").text = _fmt((1, size, size))
    material = ET.SubElement(visual, "material")
    for tag in ("ambient", "diffuse"):
        ET.SubElement(material, tag).text = "1 1 1 1"
    metal = ET.SubElement(ET.SubElement(material, "pbr"), "metal")
    ET.SubElement(metal, "albedo_map").text = f"markers/aruco_{marker['id']}.png"
    ET.SubElement(metal, "roughness").text = "1"
    ET.SubElement(metal, "metalness").text = "0"


def _rack(world, config: Config, manifest: dict, rack: dict, markers: dict, slot_colors: dict):
    link = _static_link(world, rack["id"], (rack["x_m"], 0, 0))
    depth, length, height = rack["depth_m"], rack["length_m"], rack["height_m"]
    tiers = config.shelf_heights_m
    steel = config.rack_post_m
    edge = (depth - steel) / 2
    guards_height = min(0.28, tiers[0])
    bay_width = config.cubby_width_m

    for bay in range(config.bays + 1):
        y = -length / 2 + bay * bay_width  # centred on the boundary, so each cubby loses steel / 2 a side
        for side in (-1, 1):
            name = f"bay_{bay}_{side}"
            _box(link, f"{name}_upright", (side * edge, y, height / 2), (steel, steel, height), RACK_BLUE)
            if bay in (0, config.bays):
                _box(link, f"{name}_guard", (side * edge, y, guards_height / 2),
                     (steel * 1.14, steel * 1.14, guards_height), YELLOW, collision=False)
        _box(link, f"bay_{bay}_tie", (0, y, height - steel / 2), (depth - 2 * steel, steel, steel), RACK_BLUE)

    if config.faces == 2:
        _box(link, "backplate", (0, 0, (tiers[0] + height) / 2), (0.012, length, height - tiers[0]), PANEL)
    else:
        _box(link, "backplate", (depth / 2 - 0.006, 0, (tiers[0] + height) / 2), (0.012, length, height - tiers[0]), PANEL)

    for tier, shelf_top in enumerate(tiers):
        _box(link, f"deck_{tier}", (0, 0, shelf_top - SHELF_THICKNESS_M / 2), (depth, length, SHELF_THICKNESS_M), PANEL)
        upper = tiers[tier + 1] - SHELF_THICKNESS_M if tier + 1 < len(tiers) else height - steel
        divider_h = min(0.25, upper - shelf_top)
        for bay in range(1, config.bays):
            y = -length / 2 + bay * bay_width
            _box(link, f"divider_{tier}_{bay}", (0, y, shelf_top + divider_h / 2), (depth - 0.02, 0.01, divider_h), PANEL)
        for side in (-1, 1):
            _box(link, f"beam_{tier}_{side}", (side * edge, 0, shelf_top - 0.03), (steel, length, 0.06),
                 BEAM_ORANGE, collision=False)

    for cubby in (c for c in manifest["cubbies"] if c["rack_id"] == rack["id"]):
        normal = 1 if abs(cubby["normal_yaw"]) < 1e-6 else -1
        face_local = cubby["face_x_m"] - rack["x_m"]
        y = cubby["center_y_m"]
        marker = markers.get(cubby["marker_id"])
        if marker and marker.get("_placed") is None:
            marker["_placed"] = True
            px, py, pz = marker["position_m"]
            _marker(link, marker, (px - rack["x_m"], py, pz), marker["normal_yaw"], manifest["aruco"]["dictionary"])
        color = slot_colors.get(cubby["id"])
        label_z = cubby["shelf_height_m"] - SHELF_THICKNESS_M / 2 - 0.035
        label_y = y + min(0.20, bay_width / 2 - 0.08)
        _box(link, f"label_{cubby['id']}", (face_local + normal * 0.004, label_y, label_z),
             (0.004, 0.10, 0.05), color or WHITE, collision=False)


def _aisle_markings(world, aisle, index, cross_aisle_width):
    x = aisle["center_x_m"]
    width = aisle["width_m"]
    length = aisle["length_m"]
    link = _static_link(world, f"{aisle['id']}_paint", (x, 0, 0))
    for side in (-1, 1):
        _box(link, f"edge_{side}", (side * width * 0.44, 0, 0.002), (min(0.06, width * 0.03), length, 0.004),
             YELLOW, collision=False)
    if aisle["kind"] == "outer":
        return
    scale = min(width * 0.18, cross_aisle_width * 0.37, 0.50)
    segments = {
        "a": (0, 0.5, True), "b": (0.32, 0.25, False), "c": (0.32, -0.25, False),
        "d": (0, -0.5, True), "e": (-0.32, -0.25, False), "f": (-0.32, 0.25, False), "g": (0, 0, True),
    }
    label = f"{index:02}"
    y = -length / 2 - min(0.6, cross_aisle_width * 0.2)
    _box(link, "number_panel", (0, y, 0.003), ((len(label) * 0.90 + 0.20) * scale, 1.25 * scale, 0.006),
         RACK_BLUE, collision=False)
    for position, digit in enumerate(label):
        digit_x = (position - (len(label) - 1) / 2) * scale * 0.90
        for segment in DIGITS[int(digit)]:
            dx, dy, horizontal = segments[segment]
            footprint = (0.55, 0.10) if horizontal else (0.10, 0.42)
            _box(link, f"number_{position}_{segment}", (digit_x + dx * scale, y + dy * scale, 0.007),
                 (footprint[0] * scale, footprint[1] * scale, 0.004), WHITE, collision=False)


def _bin(link, name, local_center, size, color):
    sx, sy, sz = size
    x, y, z = local_center
    wall = 0.01
    _box(link, f"{name}_floor", (x, y, z + wall / 2), (sx, sy, wall), color)
    for side in (-1, 1):
        _box(link, f"{name}_wall_x{side}", (x + side * (sx - wall) / 2, y, z + sz / 2), (wall, sy, sz), color)
        _box(link, f"{name}_wall_y{side}", (x, y + side * (sy - wall) / 2, z + sz / 2), (sx, wall, sz), color)


def _cross_aisle_markings(world, cross):
    """Two-way lanes on a cross aisle: yellow edges of the travel band and a dashed white centre line."""
    rect, y, band = cross["rect"], cross["travel_y_m"], cross["free_band_m"]
    link = _static_link(world, f"{cross['id']}_paint", (rect["cx"], y, 0))
    length = rect["sx"] - 1.0
    for side in (-1, 1):
        _box(link, f"edge_{side}", (0, side * band / 2, 0.002), (length, 0.06, 0.004), YELLOW, collision=False)
    dashes = int(length // 1.5)
    for index in range(dashes):
        x = -length / 2 + 0.75 + index * 1.5
        _box(link, f"centre_{index}", (x, 0, 0.002), (0.8, 0.06, 0.004), WHITE, collision=False)


def _station(world, station, markers: dict, dictionary: str):
    r = station["rect"]
    link = _static_link(world, station["id"], (r["cx"], r["cy"], 0))
    kind = station["kind"]
    color = ZONE_COLORS[kind]
    sign = -1 if station["row"] == "front" else 1
    face_local = station["face_y_m"] - r["cy"]
    _box(link, "paint", (0, 0, 0.0025), (r["sx"] - 0.1, r["sy"] - 0.1, 0.005), color, collision=False)

    if kind in ("dock", "park"):
        if kind == "dock":
            back = sign * (r["sy"] / 2 - 0.12)
            _box(link, "charger", (0, back, 0.40), (0.54, 0.24, 0.80), RACK_BLUE)
            _box(link, "contacts", (0, back - sign * 0.125, 0.25), (0.30, 0.01, 0.08), YELLOW, collision=False)
    elif kind in ("replenishment", "exception"):
        table_depth = 0.46
        table_y = face_local + sign * table_depth / 2
        _box(link, "table", (0, table_y, 0.55 / 2), (r["sx"] - 0.1, table_depth, 0.55), "0.45 0.47 0.50 1")
        for bin_ in station.get("bins", []):
            bx, by, bz = bin_["center_m"]
            _bin(link, bin_["id"].lower(), (bx - r["cx"], by - r["cy"], bz), bin_["size_m"],
                 "0.78 0.20 0.18 1" if kind == "exception" else "0.20 0.42 0.70 1")
    elif kind == "dispatch":
        _box(link, "counter", (0, face_local + sign * 0.30, 0.45), (r["sx"] - 0.2, 0.60, 0.90), "0.78 0.80 0.82 1")
        _box(link, "counter_trim", (0, face_local + sign * 0.002, 0.88), (r["sx"] - 0.2, 0.004, 0.04), YELLOW,
             collision=False)
    elif kind == "maintenance":
        _box(link, "cabinet", (0, sign * (r["sy"] / 2 - 0.25), 0.6), (0.9, 0.4, 1.2), "0.35 0.36 0.40 1")
    elif kind == "reserve_storage":
        _box(link, "bulk_shelving", (0, 0, 0.9), (r["sx"] - 0.2, r["sy"] - 0.3, 1.8), "0.40 0.30 0.20 1")
    else:  # receiving
        for index, x in enumerate((-0.38, 0, 0.38)):
            _box(link, f"pallet_runner_{index}", (x, 0, 0.056), (0.09, 0.84, 0.10), CARTON_COLORS[2])
        _box(link, "pallet_deck", (0, 0, 0.13), (0.94, 0.84, 0.05), CARTON_COLORS[1])
        _box(link, "inbound_cartons", (0, 0.04, 0.32), (0.69, 0.53, 0.33), CARTON_COLORS[0])

    for marker in markers.values():
        if marker.get("station_id") == station["id"]:
            px, py, pz = marker["position_m"]
            _marker(link, marker, (px - r["cx"], py - r["cy"], pz), marker["normal_yaw"], dictionary)


def display_group(item: dict) -> str:
    """Display model that shows a resting item: one per rack face or station."""
    location = item["location_id"]
    parts = location.split("_")
    return f"display_{parts[0]}_{parts[1]}" if location.startswith("R") and len(parts) > 2 else f"display_{location}"


def item_visual_sdf(item: dict, product: dict) -> str:
    """The item's visual, posed in the world, for a static display model (named after the item)."""
    holder = ET.Element("model")
    _item(holder, item, product, static=True)
    visual = holder.find("model/link/visual")
    visual.attrib["name"] = item["model"]
    x, y, z, yaw = item["pose"]
    pose = visual.find("pose") if visual.find("pose") is not None else ET.SubElement(visual, "pose")
    pose.text = _fmt((x, y, z, 0, 0, yaw))
    return ET.tostring(visual, encoding="unicode")


def display_model_sdf(name: str, visuals: list[str]) -> str:
    """A static, collision-free model holding the visuals of resting items."""
    inner = "".join(visuals)
    return (f'<sdf version="1.9"><model name="{name}"><static>true</static><pose>0 0 0 0 0 0</pose>'
            f'<link name="items">{inner}</link></model></sdf>')


def item_model_sdf(item: dict, product: dict) -> str:
    """Standalone dynamic SDF for one item, used to wake a static shelf item in place."""
    sdf = ET.Element("sdf", version="1.9")
    _item(sdf, item, product, static=False)
    return ET.tostring(sdf, encoding="unicode")


def _item(world, item, product, static=False):
    x, y, z, yaw = item["pose"]
    model = _model(world, item["model"], (x, y, z), yaw, static=static)
    link = ET.SubElement(model, "link", name="body")
    mass = product["mass_kg"]
    sx, sy, sz = product["size_m"]
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "mass").text = f"{mass:.6g}"
    inertia = ET.SubElement(inertial, "inertia")
    if product["shape"] == "cylinder":
        radius = sx / 2
        ixx = mass * (3 * radius**2 + sz**2) / 12
        izz = mass * radius**2 / 2
        values = (ixx, ixx, izz)
    else:
        values = (mass * (sy**2 + sz**2) / 12, mass * (sx**2 + sz**2) / 12, mass * (sx**2 + sy**2) / 12)
    for tag, value in zip(("ixx", "iyy", "izz"), values):
        ET.SubElement(inertia, tag).text = f"{value:.6g}"
    for tag in ("ixy", "ixz", "iyz"):
        ET.SubElement(inertia, tag).text = "0"
    color = _fmt((*product["color"], 1))
    for kind in ("collision", "visual"):
        element = ET.SubElement(link, kind, name=kind)
        geometry = ET.SubElement(element, "geometry")
        if product["shape"] == "cylinder":
            cylinder = ET.SubElement(geometry, "cylinder")
            ET.SubElement(cylinder, "radius").text = f"{sx / 2:.6g}"
            ET.SubElement(cylinder, "length").text = f"{sz:.6g}"
        else:
            ET.SubElement(ET.SubElement(geometry, "box"), "size").text = _fmt((sx, sy, sz))
        if kind == "collision":
            surface = ET.SubElement(element, "surface")
            ode = ET.SubElement(ET.SubElement(surface, "friction"), "ode")
            ET.SubElement(ode, "mu").text = f"{product['friction']:.4g}"
            ET.SubElement(ode, "mu2").text = f"{product['friction']:.4g}"
        else:
            _material(element, color)


def _shell(world, width, length, wall_height):
    link = _static_link(world, "warehouse_shell")
    _box(link, "concrete_slab", (0, 0, -0.08), (width, length, 0.16), CONCRETE)
    wall = "0.63 0.69 0.72 1"
    for side in (-1, 1):
        _box(link, f"end_wall_{side}", (0, side * (length / 2 - 0.10), wall_height / 2), (width, 0.20, wall_height), wall)
        wall_x = side * (width / 2 - 0.10)
        _box(link, f"side_wall_{side}", (wall_x, 0, wall_height / 2), (0.20, length, wall_height), wall)
        _box(link, f"kickplate_{side}", (wall_x - side * 0.11, 0, 0.21), (0.025, length - 0.21, 0.42), RACK_BLUE,
             collision=False)
    for index, ratio in enumerate((-0.30, 0, 0.30), start=1):
        x = width * ratio
        door_y = length / 2 - 0.24
        _box(link, f"door_{index}_frame", (x, door_y, 1.39), (2.62, 0.09, 2.78), RACK_BLUE, collision=False)
        for slat in range(12):
            _box(link, f"door_{index}_slat_{slat}", (x, door_y - 0.055, 0.145 + 0.22 * slat), (2.40, 0.03, 0.20),
                 "0.41 0.48 0.51 1", collision=False)


def _gui(world, width, length):
    gui = ET.SubElement(world, "gui")
    scene = ET.SubElement(gui, "plugin", filename="MinimalScene", name="3D View")
    properties = ET.SubElement(scene, "gz-gui")
    ET.SubElement(properties, "property", key="showTitleBar", type="bool").text = "false"
    ET.SubElement(properties, "property", key="state", type="string").text = "docked"
    ET.SubElement(scene, "engine").text = "ogre2"
    ET.SubElement(scene, "scene").text = "scene"
    ET.SubElement(scene, "ambient_light").text = "0.55 0.57 0.60"
    ET.SubElement(scene, "background_color").text = "0.23 0.27 0.31"
    span = max(width, length)
    x, y, z = width * 0.28, -length * 0.90, span * 0.81
    yaw = math.atan2(-y, -x)
    pitch = math.atan2(z - 0.8, math.hypot(x, y))
    ET.SubElement(scene, "camera_pose").text = f"{x:.4f} {y:.4f} {z:.4f} 0 {pitch:.6f} {yaw:.6f}"
    for filename, name in (("GzSceneManager", "Scene Manager"), ("InteractiveViewControl", "Interactive view control"),
                           ("CameraTracking", "Camera Tracking"), ("EntityContextMenuPlugin", "Entity context menu")):
        plugin = ET.SubElement(gui, "plugin", filename=filename, name=name)
        options = ET.SubElement(plugin, "gz-gui")
        ET.SubElement(options, "property", key="state", type="string").text = "floating"
        ET.SubElement(options, "property", key="showTitleBar", type="bool").text = "false"
        for dimension in ("width", "height"):
            ET.SubElement(options, "property", key=dimension, type="double").text = "5"
    controls = ET.SubElement(gui, "plugin", filename="WorldControl", name="World control")
    overlay = ET.SubElement(controls, "gz-gui")
    ET.SubElement(overlay, "property", key="state", type="string").text = "floating"
    ET.SubElement(overlay, "property", key="showTitleBar", type="bool").text = "false"
    anchors = ET.SubElement(overlay, "anchors", target="3D View")
    ET.SubElement(anchors, "line", own="left", target="left")
    ET.SubElement(anchors, "line", own="bottom", target="bottom")
    ET.SubElement(controls, "play_pause").text = "true"
    ET.SubElement(controls, "step").text = "true"


def build_world(config: Config, manifest: dict, seed: dict | None = None, ground_truth: dict | None = None) -> str:
    sdf = ET.Element("sdf", version="1.9")
    world = ET.SubElement(sdf, "world", name="openaisle")
    sim = config.data["simulation"]
    physics = ET.SubElement(world, "physics", name="default_physics", type=sim["physics_engine"])
    ET.SubElement(physics, "max_step_size").text = f"{sim['max_step_size_s']:.9g}"
    ET.SubElement(physics, "real_time_factor").text = "1.0"
    engine = ET.SubElement(ET.SubElement(world, "plugin", filename="gz-sim-physics-system", name="gz::sim::systems::Physics"),
                           "engine")
    plugin_names = {"dart": "gz-physics-dartsim-plugin", "bullet-featherstone": "gz-physics-bullet-featherstone-plugin"}
    ET.SubElement(engine, "filename").text = plugin_names[sim["physics_engine"]]
    for filename, name in (("gz-sim-user-commands-system", "UserCommands"),
                           ("gz-sim-scene-broadcaster-system", "SceneBroadcaster"), ("gz-sim-imu-system", "Imu"),
                           ("gz-sim-contact-system", "Contact")):
        ET.SubElement(world, "plugin", filename=filename, name=f"gz::sim::systems::{name}")
    sensors = ET.SubElement(world, "plugin", filename="gz-sim-sensors-system", name="gz::sim::systems::Sensors")
    ET.SubElement(sensors, "render_engine").text = config.data["simulation"]["render_engine"]

    scene = ET.SubElement(world, "scene")
    ET.SubElement(scene, "grid").text = "false"
    ET.SubElement(scene, "ambient").text = "0.55 0.57 0.60 1"
    light = ET.SubElement(world, "light", type="directional", name="overhead")
    ET.SubElement(light, "pose").text = "0 0 10 0 0 0"
    ET.SubElement(light, "diffuse").text = "0.90 0.92 0.96 1"
    ET.SubElement(light, "direction").text = "0.35 0.25 -1"
    ET.SubElement(light, "cast_shadows").text = "true"

    width = manifest["dimensions_m"]["width"]
    length = manifest["dimensions_m"]["length"]
    if config.data["simulation"]["gui"]:
        _gui(world, width, length)
    _shell(world, width, length, max(3.5, manifest["rack_geometry"]["height_m"] + 1.1))

    markers = {marker["id"]: dict(marker) for marker in manifest["markers"]}
    products = {product["sku_id"]: product for product in (seed or {}).get("products", [])}
    slot_colors = {}
    for location in (seed or {}).get("locations", []):
        sku = location.get("permitted_sku")
        if location["location_type"] == "SHELF_SLOT" and sku in products:
            slot_colors[location["location_id"]] = _fmt((*products[sku]["color"], 1))
    for rack in manifest["racks"]:
        _rack(world, config, manifest, rack, markers, slot_colors)
    for index, aisle in enumerate(manifest["aisles"]):
        _aisle_markings(world, aisle, index, config.cross_aisle_width_m)
    for cross in manifest["cross_aisles"]:
        _cross_aisle_markings(world, cross)
    for station in manifest["stations"]:
        _station(world, station, markers, manifest["aruco"]["dictionary"])
    if ground_truth and config.data["simulation"]["spawn_products"]:
        if config.data["simulation"]["item_physics"] == "on_demand":
            # Resting items are drawn by one static, collision-free display model per rack
            # face or station (each item costs ~3 MB as its own model). When a robot works
            # on a slot, the simulator removes that slot's visuals from the display and
            # creates the items as dynamic models at the same poses.
            groups: dict[str, list[str]] = {}
            for item in ground_truth["items"]:
                groups.setdefault(display_group(item), []).append(item_visual_sdf(item, products[item["sku_id"]]))
            for name, visuals in sorted(groups.items()):
                world.append(ET.fromstring(display_model_sdf(name, visuals)).find("model"))
        else:
            for item in ground_truth["items"]:
                _item(world, item, products[item["sku_id"]])

    ET.indent(sdf)
    return ET.tostring(sdf, encoding="unicode") + "\n"
