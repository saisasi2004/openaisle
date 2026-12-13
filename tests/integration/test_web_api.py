"""Web API integration: storefront, admin, AisleBuilder, analytics and WebSocket.

The app serves a real generated run. Where robot work is needed, the
production TaskEngine runs against the same database with the ScriptedAdapter
test double (tests/fixtures/scripted_adapter.py).
"""

import json
from pathlib import Path
import shutil

from fastapi.testclient import TestClient
import pytest
import yaml

from openaisle_layout import generate
from openaisle_orchestrator.database import connect, open_run_database
from openaisle_orchestrator.events import EventSink, start_run
from openaisle_orchestrator.task_engine import TaskEngine, set_mode
from store_config import copy_config_with_restocking
from openaisle_web.app import create_app, load_token
from scripted_adapter import ScriptedAdapter

ROOT = Path(__file__).resolve().parents[2]
TOKEN = "test-admin-token"


@pytest.fixture(scope="module")
def run_template(tmp_path_factory):
    base = tmp_path_factory.mktemp("runs")
    run = base / "small"
    generate(copy_config_with_restocking(ROOT / "config", base / "config"), "small", run)
    return run


@pytest.fixture
def env(run_template, tmp_path):
    run = tmp_path / "run"
    shutil.copytree(run_template, run)
    config_dir = tmp_path / "config"
    shutil.copytree(ROOT / "config", config_dir, ignore=shutil.ignore_patterns(".history"))
    conn = open_run_database(run, create=True)
    run_id = start_run(conn, clock_source="test", t=0.0)
    app = create_app(run, config_dir / "openaisle.yaml", admin_token=TOKEN)
    client = TestClient(app)
    manifest = json.loads((run / "manifest.json").read_text())
    resolved = yaml.safe_load((run / "resolved.yaml").read_text())
    hardware = yaml.safe_load((run / "hardware.yaml").read_text())
    adapter = ScriptedAdapter()
    engine = TaskEngine(conn, manifest, resolved, hardware, adapter, events=EventSink(conn, run_id))
    adapter.engine = engine
    for robot in manifest["robots"]:
        adapter.bring_online(robot["id"], f"dock_{robot['home_station']}")
    return {"client": client, "conn": conn, "engine": engine, "adapter": adapter, "run": run, "config": config_dir,
            "run_id": run_id}


ADMIN = {"Authorization": f"Bearer {TOKEN}", "X-Operator": "tester"}


def test_storefront_order_lifecycle_and_analytics(env):
    client, engine, adapter = env["client"], env["engine"], env["adapter"]
    products = client.get("/api/products").json()
    product = max(products, key=lambda p: p["available"])
    created = client.post("/api/orders", json={"customer_name": "Grace", "items": [{"sku_id": product["sku_id"], "quantity": 2}]})
    assert created.status_code == 201, created.text
    order = created.json()
    assert client.get("/api/products").json()[products.index(product)]["available"] == product["available"] - 2
    assert client.get(f"/api/orders/{order['order_id']}?code=wrong").status_code == 400

    set_mode(env["conn"], "FULFILLMENT_ACTIVE", actor="test")
    engine.config["facilities"]["restocking"]["automatic_replenishment"] = False
    status = lambda: client.get(f"/api/orders/{order['order_id']}?code={order['access_code']}").json()["status"]  # noqa: E731
    adapter.run(engine, 0.0, until=lambda: status() == "READY_AT_COUNTER", steps=100)
    tracked = client.get(f"/api/orders/{order['order_id']}?code={order['access_code']}").json()
    assert tracked["status"] == "READY_AT_COUNTER" and tracked["progress_step"] == 3
    assert "pickup_code" not in tracked
    assert client.post(f"/api/orders/{order['order_id']}/pickup", json={"code": "000000" if order["pickup_code"] != "000000"
                                                                          else "111111"}).status_code == 400
    assert client.post(f"/api/orders/{order['order_id']}/pickup", json={"code": order["pickup_code"]}).json()["status"] == "COMPLETED"
    done = "SELECT COUNT(*) FROM tasks WHERE task_type = 'FULFILLMENT' AND state = 'COMPLETED'"
    adapter.run(engine, engine.last_t + 1, until=lambda: env["conn"].execute(done).fetchone()[0] == 1, steps=10)

    summary = client.get("/api/analytics/summary", headers=ADMIN).json()
    assert summary["data"]["orders_ready"] == 1 and summary["data"]["mean_pick_to_ready_s"] > 0
    assert summary["filters"]["run_id"] == env["run_id"]
    grasp = client.get(f"/api/analytics/grasp-success?sku_id={product['sku_id']}", headers=ADMIN).json()
    assert grasp["active_filters"] == ["run_id", "sku_id"]
    assert sum(row["attempts"] for row in grasp["data"]["by_sku_tool"]) == 2
    fulfillment = client.get("/api/analytics/fulfillment?bucket_s=60", headers=ADMIN).json()["data"]
    assert sum(point["count"] for point in fulfillment["throughput"]["series"]["fulfilled"]) == 1
    fleet = client.get("/api/analytics/fleet", headers=ADMIN).json()["data"]
    assert fleet["robots"][0]["tasks_completed"] == 1
    csv = client.get("/api/analytics/export?format=csv&dataset=events&robot_id=goose_bot_1", headers=ADMIN)
    assert csv.status_code == 200 and csv.headers["content-type"].startswith("text/csv")
    assert all(",goose_bot_1," in line for line in csv.text.splitlines()[2:] if line)
    exported = client.get("/api/analytics/export?format=json", headers=ADMIN).json()
    assert {row["section"] for row in exported["rows"]} >= {"fulfillment", "grasp", "robot", "simulation"}
    heat = client.get("/api/analytics/heatmap", headers=ADMIN)
    assert heat.status_code == 404 and heat.json()["error"] == "heatmap_unavailable"
    recs = client.get("/api/analytics/recommendations", headers=ADMIN)
    assert recs.status_code == 200 and "slot_swaps" in recs.json()["data"]


def test_admin_routes_need_token_and_record_operator(env):
    client = env["client"]
    assert client.get("/api/fleet").status_code == 401
    assert client.get("/api/fleet", headers={"Authorization": "Bearer nope"}).status_code == 401
    fleet = client.get("/api/fleet", headers=ADMIN).json()
    assert fleet["robots"][0]["status"] == "OFFLINE" and fleet["robots"][0]["battery_pct"] is None
    assert fleet["robots"][0]["battery_label"] == "not reported"
    assert not fleet["health"]["orchestrator"]["connected"]
    stop = client.post("/api/estop", headers=ADMIN).json()
    assert stop["mode"] == "EMERGENCY_STOP" and "not a safety-rated" in stop["warning"]
    assert client.post("/api/mode", headers=ADMIN, json={"mode": "IDLE"}).status_code == 400
    assert client.post("/api/mode", headers=ADMIN, json={"mode": "IDLE", "reason": "area checked"}).status_code == 200
    actors = [row[0] for row in env["conn"].execute("SELECT actor FROM audit_log WHERE action = 'set_mode'")]
    assert actors == ["operator:tester", "operator:tester"]


def test_receipt_refill_and_reconciliation_endpoints(env):
    client = env["client"]
    slot = next(l for l in client.get("/api/inventory", headers=ADMIN).json()["locations"]
                if l["location_type"] == "REPLENISHMENT_BIN")
    receipt = client.post("/api/receipts", headers=ADMIN, json={"sku_id": slot["skus"].split(",")[0], "quantity": 3,
                                                                "lot": "L-1", "destination": slot["location_id"],
                                                                "receipt_id": "r-1"})
    assert receipt.status_code == 201
    again = client.post("/api/receipts", headers=ADMIN, json={"sku_id": slot["skus"].split(",")[0], "quantity": 3,
                                                              "lot": "L-1", "destination": slot["location_id"],
                                                              "receipt_id": "r-1"})
    assert again.json()["replayed"]
    bad = client.post("/api/receipts", headers=ADMIN, json={"sku_id": "SKU-TEA-80", "quantity": 1, "lot": "x",
                                                            "destination": "R01_F1_B01_T1"})
    assert bad.status_code == 409
    sku = slot["skus"].split(",")[0]
    target = next(l for l in client.get("/api/inventory", headers=ADMIN).json()["locations"]
                  if l["location_type"] == "SHELF_SLOT" and l["permitted_sku"] == sku)
    env["engine"].inventory.adjust(location_id=target["location_id"], sku_id=sku, delta=-target["on_hand"],
                                   reason="test", actor="t") if target["on_hand"] else None
    plan = client.get(f"/api/replenishment/plan/{target['location_id']}", headers=ADMIN).json()
    assert plan["trip_quantity"] > 0
    first = client.post("/api/replenishment/tasks", headers=ADMIN, json={"destination": target["location_id"],
                                                                        "request_key": "k-1"})
    assert first.status_code == 201
    duplicate = client.post("/api/replenishment/tasks", headers=ADMIN, json={"destination": target["location_id"],
                                                                            "request_key": "k-1"})
    assert duplicate.status_code == 200 and duplicate.json()["duplicate"]
    tasks = client.get("/api/replenishment/tasks", headers=ADMIN).json()["tasks"]
    assert len(tasks) == 1 and tasks[0]["state"] == "RESERVED"
    assert client.post(f"/api/replenishment/tasks/{tasks[0]['task_id']}/cancel", headers=ADMIN).json()["state"] == "CANCELLED"
    assert client.get("/api/inventory", headers=ADMIN).json()["conservation"]["balanced"]


def test_aislebuilder_validate_and_save_without_touching_the_run(env):
    client = env["client"]
    current = client.get("/api/config?profile=medium", headers=ADMIN).json()
    assert current["preview"]["counts"]["racks"] == 4 and current["profile_data"]["store"]["racks"]["count"] == 4
    invalid = client.post("/api/config/validate", headers=ADMIN,
                          json={"yaml_text": "store:\n  racks:\n    cont: 3\n", "target": "medium", "profile": "medium"})
    assert not invalid.json()["valid"] and "did you mean 'count'" in invalid.json()["errors"][0]
    edited = "store:\n  racks:\n    count: 6\nfleet:\n  robot_count: 3\n"
    preview = client.post("/api/config/validate", headers=ADMIN, json={"yaml_text": edited, "target": "medium",
                                                                       "profile": "medium"}).json()
    assert preview["valid"] and preview["counts"]["cubbies"] == 360 and preview["counts"]["robots"] == 3
    assert preview["parsed"] == {"store": {"racks": {"count": 6}}, "fleet": {"robot_count": 3}}
    before = (env["run"] / "manifest.json").read_bytes()
    saved = client.put("/api/config", headers=ADMIN, json={"yaml_text": edited, "target": "medium", "profile": "medium"})
    assert saved.status_code == 200 and "unchanged" in saved.json()["note"]
    assert (env["config"] / "profiles" / "medium.yaml").read_text() == edited
    assert list((env["config"] / ".history").glob("medium.*.yaml"))
    assert (env["run"] / "manifest.json").read_bytes() == before
    rejected = client.put("/api/config", headers=ADMIN, json={"yaml_text": "fleet:\n  order_slots_per_robot: 5\n",
                                                              "target": "medium", "profile": "medium"})
    assert rejected.status_code == 422
    exported = client.get("/api/config/export?profile=medium", headers=ADMIN)
    assert yaml.safe_load(exported.text)["store"]["racks"]["count"] == 6


def test_websocket_requires_token_and_streams_snapshots(env):
    client = env["client"]
    with pytest.raises(Exception):
        with client.websocket_connect("/ws?token=wrong") as ws:
            ws.receive_text()
    with client.websocket_connect(f"/ws?token={TOKEN}&channels=fleet,alerts") as ws:
        first = json.loads(ws.receive_text())
        second = json.loads(ws.receive_text())
    assert {first["channel"], second["channel"]} == {"fleet", "alerts"}


def test_heatmap_endpoint_with_recorded_map(env):
    from openaisle_analytics.collector import TelemetryCollector

    client, conn = env["client"], env["conn"]
    collector = TelemetryCollector(conn, pose_sample_hz=5)
    version = collector.map_update(run_id=env["run_id"], frame_id="map", resolution=0.1, width=20, height=10,
                                   origin_x=0.0, origin_y=0.0, origin_yaw=0.0, data=bytes(200), t=0.0)
    for step in range(5):
        collector.pose(run_id=env["run_id"], map_version=version, robot_id="goose_bot_1", t=step * 0.5, x=0.3,
                       y=0.3, yaw=0.0, valid=True, state="WAITING")
    collector.flush()
    heat = client.get("/api/analytics/heatmap?mode=waiting&cell_size=0.25", headers=ADMIN).json()["data"]
    assert heat["map_version"] == version and heat["total"] == pytest.approx(2.0) and heat["units"] == "s"
    payload = client.get(f"/api/map?map_version={version}", headers=ADMIN).json()
    assert payload["width"] == 20 and len(payload["data_b64"]) > 0
    assert client.get("/api/analytics/heatmap?mode=sideways", headers=ADMIN).status_code == 400


def test_token_generation_is_private(tmp_path):
    token, source = load_token(tmp_path, "OPENAISLE_TEST_TOKEN_UNSET", {})
    assert len(token) >= 24 and (tmp_path / "admin_token").stat().st_mode & 0o077 == 0
    assert load_token(tmp_path, "OPENAISLE_TEST_TOKEN_UNSET", {})[0] == token
    assert load_token(tmp_path, "X", {"X": "from-env"}) == ("from-env", "environment variable X")
    del source


def test_static_pages_are_served(env):
    client = env["client"]
    assert "OpenAisle" in client.get("/").text
    assert "Analytics" in client.get("/admin").text
    assert client.get("/static/vendor/chart.umd.min.js").status_code == 200
    assert client.get("/docs").status_code == 200
    connect(env["run"] / "openaisle.sqlite3").close()
