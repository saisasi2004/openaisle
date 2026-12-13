"""AisleBuilder acceptance tests (specification sections 16.8 and 17.6)."""

from pathlib import Path
import copy
import json
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

from openaisle_layout import ConfigError, load_config, plan, validate
from openaisle_layout.config import deep_merge, resolve
from openaisle_layout.markers import detect, render_marker
from openaisle_layout.nav_graph import NavGraph

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config" / "openaisle.yaml"


def _config(profile="small", **overrides):
    data, hardware = resolve(CONFIG, profile)
    for path, value in overrides.items():
        target = data
        keys = path.split("__")
        for key in keys[:-1]:
            target = target[key]
        target[keys[-1]] = value
    return validate(data, hardware, profile=profile)


@pytest.mark.parametrize("profile,robots,racks,cubbies", [
    ("default", 4, 10, 600), ("small", 1, 2, 48), ("medium", 2, 4, 96), ("large", 9, 12, 288),
    ("warehouse", 4, 11, 1232),
])
def test_profiles_derive_counts_ids_and_namespaces(profile, robots, racks, cubbies):
    config, _ = load_config(CONFIG, profile)
    artefacts = plan(config)
    manifest = artefacts["manifest"]
    counts = manifest["counts"]
    assert (counts["robots"], counts["racks"], counts["internal_aisles"], counts["cubbies"]) == (robots, racks, racks - 1, cubbies)
    assert counts["tote_slots"] == 4 * robots
    assert counts["docks"] == robots
    assert len({cubby["id"] for cubby in manifest["cubbies"]}) == cubbies
    assert len({marker["id"] for marker in manifest["markers"]}) == len(manifest["markers"])
    assert [robot["namespace"] for robot in manifest["robots"]] == [f"/goose_bot_{i}" for i in range(1, robots + 1)]
    assert len({robot["spawn_pose"]["x"] for robot in manifest["robots"]}) == robots

    root = ET.fromstring(artefacts["world"])
    names = [model.attrib["name"] for model in root.findall("world/model")]
    assert len(set(names)) == len(names)
    for link in root.findall("world/model/link"):
        parts = [part.attrib["name"] for part in link if part.tag in {"visual", "collision"}]
        assert len(set(parts)) == len(parts)
    stocked = sum(balance["on_hand"] for balance in artefacts["seed"]["balances"]
                  if not balance["location_id"].startswith("RESERVE"))
    assert stocked == len(artefacts["ground_truth"]["items"])


def test_yaml_change_alone_changes_counts_inventory_and_namespaces():
    small = plan(_config())
    bigger = plan(_config(store__racks__count=3, fleet__robot_count=3, fleet__namespace_prefix="aisle_bot"))
    assert bigger["manifest"]["counts"]["cubbies"] == 72
    assert bigger["manifest"]["counts"]["docks"] == 3
    assert [r["namespace"] for r in bigger["manifest"]["robots"]][-1] == "/aisle_bot_3"
    shelf = lambda seed: [l for l in seed["locations"] if l["location_type"] == "SHELF_SLOT"]  # noqa: E731
    assert len(shelf(bigger["seed"])) == 72 and len(shelf(small["seed"])) == 48


def test_profile_merge_replaces_lists_and_rejects_unknown_keys():
    merged = deep_merge({"a": {"b": [1, 2, 3], "c": 1}}, {"a": {"b": [9]}})
    assert merged == {"a": {"b": [9], "c": 1}}
    with pytest.raises(ConfigError, match="did you mean 'count'"):
        deep_merge({"racks": {"count": 1}}, {"racks": {"cont": 2}})


def test_validation_messages_are_actionable():
    with pytest.raises(ConfigError) as error:
        _config(fleet__order_slots_per_robot=5)
    assert "order_slots_per_robot" in str(error.value) and "supported" in str(error.value)

    data, hardware = resolve(CONFIG, "small")
    data["store"]["racks"]["cubies_per_tier"] = 4
    with pytest.raises(ConfigError, match="did you mean 'cubbies_per_tier'"):
        validate(data, hardware)

    with pytest.raises(ConfigError, match="narrower than the"):
        plan(_config(store__auto_calculate_dimensions=False, store__dimensions_m={"width": 8.0, "length": 20.0}))

    with pytest.raises(ConfigError, match="exceeds the 0.085 m jaw opening"):
        data, hardware = resolve(CONFIG, "small")
        data["catalog"]["products"][4]["compatible_tools"] = ["PNEUMATIC_SUCTION", "MECHANICAL_GRIP"]
        validate(data, hardware)


def test_marker_dictionary_overflow_is_rejected():
    data, hardware = resolve(CONFIG, "warehouse")
    data["perception"]["aruco"]["marker_scope"] = "cubby"
    with pytest.raises(ConfigError, match="set marker_scope: bay"):
        validate(data, hardware)


def test_unreachable_slots_are_flagged_or_rejected():
    config, _ = load_config(CONFIG, "warehouse")
    manifest = plan(config)["manifest"]
    flagged = [cubby for cubby in manifest["cubbies"] if not cubby["reachable"]]
    assert flagged and all(cubby["tier"] >= 3 for cubby in flagged)
    assert any("manual-only" in warning for warning in manifest["warnings"])
    data, hardware = resolve(CONFIG, "warehouse")
    data["store"]["racks"]["unreachable_slot_policy"] = "reject"
    with pytest.raises(ConfigError, match="unreachable_slot_policy is reject"):
        plan(validate(data, hardware))


def test_generated_marker_textures_decode_to_their_ids():
    for marker_id in (0, 63, 64, 999):
        assert detect(render_marker("DICT_5X5_1000", marker_id), "DICT_5X5_1000") == [marker_id]


def test_nav_graph_reaches_every_pose_and_costs_follow_corridors():
    config, _ = load_config(CONFIG, "medium")
    manifest = plan(config)["manifest"]
    graph = NavGraph(manifest["nav_graph"])
    dock = "dock_dock_1"
    reachable = graph.reachable_from(dock)
    assert reachable == set(graph.nodes)
    target = "standoff_R02_F2_B04"
    path = graph.path(dock, target)
    straight = ((graph.nodes[dock]["x"] - graph.nodes[target]["x"]) ** 2
                + (graph.nodes[dock]["y"] - graph.nodes[target]["y"]) ** 2) ** 0.5
    assert graph.cost(dock, target) > straight
    assert graph.aisles_on_path(path) == ["A02"]


def test_cli_reproduces_artifacts_and_preserves_previous_runs(tmp_path):
    outputs = [tmp_path / name for name in ("first", "second")]
    command = [sys.executable, "-m", "openaisle_layout", "generate", "--config", str(CONFIG)]
    for output in outputs:
        subprocess.run([*command, "--output", str(output)], check=True, capture_output=True)
    for path in sorted(outputs[0].rglob("*")):
        if path.is_file():
            twin = outputs[1] / path.relative_to(outputs[0])
            assert path.read_bytes() == twin.read_bytes(), path.name
    manifest = json.loads((outputs[0] / "manifest.json").read_text())
    assert len(list((outputs[0] / "markers").glob("aruco_*.png"))) == manifest["counts"]["markers"]

    inventory = outputs[0] / "openaisle.sqlite3"
    inventory.write_bytes(b"existing inventory")
    repeat = subprocess.run([*command, "--output", str(outputs[0])], capture_output=True, text=True)
    assert repeat.returncode == 2 and "never overwritten" in repeat.stderr
    assert inventory.read_bytes() == b"existing inventory"


def test_seed_respects_capacity_compatibility_and_reach():
    config, _ = load_config(CONFIG, "small")
    seed = plan(config)["seed"]
    products = {product["sku_id"]: product for product in seed["products"]}
    balances = {(b["location_id"], b["sku_id"]): b["on_hand"] for b in seed["balances"]}
    for location in seed["locations"]:
        if location["location_type"] != "SHELF_SLOT" or not location["permitted_sku"]:
            continue
        product = products[location["permitted_sku"]]
        assert set(product["compatible_tools"]) & set(location["reachable_tools"])
        assert 0 <= balances.get((location["location_id"], product["sku_id"]), 0) <= location["capacity"]
        assert 1 <= location["reorder_point"] <= location["target_qty"] == location["capacity"]


def test_resolved_yaml_round_trips():
    config, _ = load_config(CONFIG, "large")
    again = validate(yaml.safe_load(yaml.safe_dump(config.data)), copy.deepcopy(config.hardware), profile="large")
    assert again.sha256 == config.sha256
