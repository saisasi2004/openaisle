"""Analytics acceptance tests (specification 18.5).

Events and poses below are explicitly labelled test fixtures injected
through the same sinks the orchestrator and collector use.
"""

from math import cos, pi, sin
import json

import pytest

from openaisle_analytics import export, heatmap, metrics, recommendations
from openaisle_analytics.collector import TelemetryCollector
from openaisle_orchestrator.events import EventSink, start_run

from conftest import make_db

FIXTURE = {"source": "test-fixture"}


@pytest.fixture
def db(tmp_path):
    conn, config, artefacts = make_db(tmp_path)
    run = start_run(conn, clock_source="test", t=0.0)
    return conn, artefacts, run, EventSink(conn, run)


def _order(sink, order_id, created, picking, ready, completed=None, cancelled=False):
    sink.emit("ORDER_STATE", created, order_id=order_id, state="PENDING", payload=FIXTURE)
    if cancelled:
        sink.emit("ORDER_STATE", created + 1, order_id=order_id, state="CANCELLED", payload=FIXTURE)
        return
    sink.emit("ORDER_STATE", picking, order_id=order_id, state="PICKING", payload=FIXTURE)
    sink.emit("ORDER_STATE", ready, order_id=order_id, state="READY_AT_COUNTER", payload=FIXTURE)
    if completed:
        sink.emit("ORDER_STATE", completed, order_id=order_id, state="COMPLETED", payload=FIXTURE)


def test_fulfillment_durations_and_throughput(db):
    conn, _, run, sink = db
    _order(sink, 1, 0, 10, 70)      # 60 s
    _order(sink, 2, 0, 100, 220)    # 120 s
    _order(sink, 3, 50, 300, 390)   # 90 s
    _order(sink, 4, 60, 0, 0, cancelled=True)
    sink.emit("ORDER_STATE", 3600, order_id=99, state="PENDING")  # extends the window to one hour
    sink.flush()
    f = metrics.Filters(run_id=run)
    result = metrics.fulfillment(conn, f)
    assert result["pick_to_ready"] == {"count": 3, "mean_s": 90.0, "median_s": 90.0, "p95_s": 120.0}
    assert result["created_to_ready"]["count"] == 3 and result["created_to_ready"]["mean_s"] == pytest.approx(
        (70 + 220 + 340) / 3, abs=1e-3)
    assert result["cancelled_orders_excluded"] == 1
    assert metrics.throughput(conn, f)["fulfilled_per_hour"] == pytest.approx(3.0)
    windowed = metrics.fulfillment(conn, metrics.Filters(run_id=run, t_to=250))
    assert windowed["pick_to_ready"]["count"] == 2


def test_grasp_success_denominators_retries_and_na(db):
    conn, _, run, sink = db

    def attempt(pick, no, tool, outcome, sku="SKU-COFFEE-250", robot="goose_bot_1"):
        sink.emit("GRASP_ATTEMPT", 10.0 * no, robot_id=robot, sku_id=sku, grasp_type=tool, pick_id=pick,
                  attempt_no=no, outcome=outcome, payload=FIXTURE)

    attempt("p1", 1, "PNEUMATIC_SUCTION", "SUCCESS")
    attempt("p2", 1, "PNEUMATIC_SUCTION", "FAILURE")
    attempt("p2", 2, "PNEUMATIC_SUCTION", "SUCCESS")
    attempt("p3", 1, "PNEUMATIC_SUCTION", "UNKNOWN")
    attempt("p4", 1, "MECHANICAL_GRIP", "FAILURE")
    attempt("p4", 2, "MECHANICAL_GRIP", "FAILURE")
    sink.flush()
    rows = {(r["sku_id"], r["grasp_type"]): r for r in metrics.grasp_success(conn, metrics.Filters(run_id=run))["by_sku_tool"]}
    suction = rows[("SKU-COFFEE-250", "PNEUMATIC_SUCTION")]
    assert (suction["attempts"], suction["success"], suction["failure"], suction["unknown"]) == (3, 2, 1, 1)
    assert suction["success_rate"] == pytest.approx(2 / 3, abs=1e-4)
    assert suction["first_attempt_success_rate"] == 0.5
    assert suction["eventual_success_rate"] == 1.0
    jaw = rows[("SKU-COFFEE-250", "MECHANICAL_GRIP")]
    assert jaw["success_rate"] == 0.0 and jaw["attempts"] == 2
    untouched = rows[("SKU-TEA-80", "MECHANICAL_GRIP")]
    assert untouched["attempts"] == 0 and untouched["success_rate"] is None
    filtered = metrics.grasp_success(conn, metrics.Filters(run_id=run, grasp_type="MECHANICAL_GRIP"))
    assert {r["grasp_type"] for r in filtered["by_sku_tool"]} == {"MECHANICAL_GRIP"}


def _grid(conn, run, *, yaw=0.0, origin=(-2.0, -1.0), width=40, height=20, res=0.1):
    data = bytearray(width * height)
    for row in range(height):  # occupied wall band along the top three grid rows (1.7-2.0 m)
        for col in range(width):
            if row >= height - 3:
                data[row * width + col] = 100
    data[0] = 255  # unknown (-1) in the origin corner cell
    collector = TelemetryCollector(conn, pose_sample_hz=10.0)
    version = collector.map_update(run_id=run, frame_id="map", resolution=res, width=width, height=height,
                                   origin_x=origin[0], origin_y=origin[1], origin_yaw=yaw, data=bytes(data), t=0.0)
    return collector, version


def _to_map(gx, gy, yaw, origin):
    return origin[0] + cos(yaw) * gx - sin(yaw) * gy, origin[1] + sin(yaw) * gx + cos(yaw) * gy


@pytest.mark.parametrize("yaw", [0.0, pi / 6])
def test_heatmap_known_route_alignment_dwell_and_masking(db, yaw):
    conn, _, run, _ = db
    origin = (-2.0, -1.0)
    collector, version = _grid(conn, run, yaw=yaw, origin=origin)
    # Drive along grid row y = 0.6 m from x = 0.1 to 1.0 m at 0.5 m/s, sampled every 0.2 s.
    t = 0.0
    for step in range(10):
        x, y = _to_map(0.1 + 0.1 * step, 0.6, yaw, origin)
        collector.pose(run_id=run, map_version=version, robot_id="goose_bot_1", t=t, x=x, y=y, yaw=0, valid=True,
                       state="NAVIGATING")
        t += 0.2
    # Waiting for 3 s in one cell, then a 5 s gap (not bridged) and a teleport.
    for step in range(4):
        x, y = _to_map(1.12, 0.62, yaw, origin)
        collector.pose(run_id=run, map_version=version, robot_id="goose_bot_1", t=t + step, x=x, y=y, yaw=0,
                       valid=True, state="WAITING")
    x, y = _to_map(1.12, 0.62, yaw, origin)
    collector.pose(run_id=run, map_version=version, robot_id="goose_bot_1", t=t + 8, x=x, y=y, yaw=0, valid=True,
                   state="WAITING")
    x, y = _to_map(3.5, 0.6, yaw, origin)
    collector.pose(run_id=run, map_version=version, robot_id="goose_bot_1", t=t + 8.2, x=x, y=y, yaw=0, valid=True,
                   state="NAVIGATING")
    # A sample inside the occupied top row is masked.
    x, y = _to_map(2.0, 1.95, yaw, origin)
    collector.pose(run_id=run, map_version=version, robot_id="goose_bot_1", t=t + 8.4, x=x, y=y, yaw=0, valid=True,
                   state="NAVIGATING")
    x, y = _to_map(2.0, 1.96, yaw, origin)
    collector.pose(run_id=run, map_version=version, robot_id="goose_bot_1", t=t + 8.6, x=x, y=y, yaw=0, valid=True,
                   state="NAVIGATING")
    collector.flush()

    dwell = heatmap.heatmap(conn, run_id=run, mode="dwell", cell_size=0.25, max_pose_gap_s=2.0, max_speed_mps=1.5)
    cells = {(i, j): v for i, j, v in dwell["cells"]}
    assert set(j for _, j in cells) == {2}  # every dwell cell is on grid row 0.5-0.75 m
    assert sum(v for (i, _), v in cells.items() if i < 4) == pytest.approx(1.8, abs=1e-6)
    assert cells[(4, 2)] == pytest.approx(0.2 + 3.0, abs=1e-6)
    # The jumps to x = 3.5 m and from there to the wall are both faster than the robot can drive.
    assert dwell["excluded"]["gap"] == 1 and dwell["excluded"]["teleport"] == 2 and dwell["excluded"]["masked"] == 1
    assert dwell["total"] == pytest.approx(5.0, abs=1e-6)
    waiting = heatmap.heatmap(conn, run_id=run, mode="waiting", cell_size=0.25)
    assert waiting["total"] == pytest.approx(3.0, abs=1e-6)
    traversal = heatmap.heatmap(conn, run_id=run, mode="traversal", cell_size=0.25)
    assert {(i, j) for i, j, _ in traversal["cells"]} >= {(0, 2), (1, 2), (2, 2), (3, 2), (4, 2)}


def test_runs_maps_and_duplicates_stay_isolated(db):
    conn, _, run, sink = db
    collector, version = _grid(conn, run)
    for t in (0.0, 0.5, 1.0):
        collector.pose(run_id=run, map_version=version, robot_id="goose_bot_1", t=t, x=0.0, y=0.0, yaw=0, valid=True,
                       state="IDLE")
        collector.pose(run_id=run, map_version=version, robot_id="goose_bot_1", t=t, x=0.0, y=0.0, yaw=0, valid=True,
                       state="IDLE")
    collector.flush()
    sink.emit("GRASP_ATTEMPT", 1.0, event_id="dup-1", sku_id="SKU-TEA-80", grasp_type="PNEUMATIC_SUCTION",
              pick_id="p", attempt_no=1, outcome="SUCCESS")
    sink.emit("GRASP_ATTEMPT", 1.0, event_id="dup-1", sku_id="SKU-TEA-80", grasp_type="PNEUMATIC_SUCTION",
              pick_id="p", attempt_no=1, outcome="SUCCESS")
    sink.flush()
    assert conn.execute("SELECT COUNT(*) FROM pose_samples").fetchone()[0] == 3
    assert conn.execute("SELECT COUNT(*) FROM telemetry_events WHERE event_id = 'dup-1'").fetchone()[0] == 1
    # A clock reset starts a new run with its own map version; nothing leaks between runs.
    second = start_run(conn, clock_source="test", t=0.0)
    collector2, version2 = _grid(conn, second, origin=(5.0, 5.0))
    assert version2 != version
    with pytest.raises(heatmap.HeatmapError):
        heatmap.heatmap(conn, run_id=second, map_version=version)
    assert heatmap.heatmap(conn, run_id=second)["total"] == 0
    rows = metrics.grasp_success(conn, metrics.Filters(run_id=second))["by_sku_tool"]
    assert all(row["attempts"] == 0 for row in rows)
    # SLAM growing the map by whole cells keeps the version; a misaligned origin starts a new one.
    grown = collector.map_update(run_id=run, frame_id="map", resolution=0.1, width=50, height=20, origin_x=-3.0,
                                 origin_y=-1.0, origin_yaw=0.0, data=bytes(1000), t=2.0)
    shifted = collector.map_update(run_id=run, frame_id="map", resolution=0.1, width=50, height=20, origin_x=-3.03,
                                   origin_y=-1.0, origin_yaw=0.0, data=bytes(1000), t=3.0)
    assert grown == version and shifted != version


def test_fleet_utilization_has_explicit_unknown_and_multi_robot_totals(db):
    conn, _, run, sink = db
    sink.emit("ROBOT_STATE", 10.0, robot_id="goose_bot_1", state="IDLE")
    sink.emit("ROBOT_STATE", 40.0, robot_id="goose_bot_1", state="NAVIGATING")
    sink.emit("ROBOT_STATE", 70.0, robot_id="goose_bot_1", state="PICKING")
    sink.emit("ROBOT_STATE", 90.0, robot_id="goose_bot_1", state="OFFLINE")
    sink.emit("BATTERY", 10.0, robot_id="goose_bot_1", value=90.0, state="SIMULATED_ESTIMATE")
    sink.emit("BATTERY", 50.0, robot_id="goose_bot_1", value=88.5, state="SIMULATED_ESTIMATE")
    sink.emit("BATTERY", 60.0, robot_id="goose_bot_1", value=89.0, state="SIMULATED_ESTIMATE")
    sink.emit("BATTERY", 80.0, robot_id="goose_bot_1", value=87.0, state="SIMULATED_ESTIMATE")
    sink.flush()
    result = metrics.fleet(conn, metrics.Filters(run_id=run, t_from=0.0, t_to=100.0))
    robot = result["robots"][0]
    assert robot["utilization_s"] == {"picking": 20.0, "navigation": 30.0, "restocking": 0.0, "auditing": 0.0,
                                      "waiting": 0.0, "idle": 30.0, "charging": 0.0, "mapping": 0.0, "fault": 0.0,
                                      "offline": 10.0, "unknown": 10.0}
    assert robot["battery_consumed_pct"] == pytest.approx(3.5) and robot["battery_is_estimate"]


def test_recommendations_respect_constraints_and_need_approval(db):
    conn, artefacts, run, sink = db
    manifest = artefacts["manifest"]
    slots = {row["location_id"]: row["sku_id"] for row in conn.execute("SELECT location_id, sku_id FROM slot_policies")}
    far = max(slots, key=lambda loc: next(c for c in manifest["cubbies"] if c["id"] == loc)["standoff_pose"]["y"])
    hot = slots[far]
    for index in range(12):
        sink.emit("PLACEMENT", float(index), task_type="FULFILLMENT", sku_id=hot, order_id=index, outcome="SUCCESS",
                  location_id="TOTE:goose_bot_1:CRATE_SLOT_A", payload=FIXTURE)
    sink.flush()
    result = recommendations.refresh(conn, manifest, metrics.Filters(run_id=run), min_attempts=20)
    swaps = result["slot_swaps"]["recommendations"]
    assert swaps and all(swap["estimated_saving_m"] > 0 for swap in swaps)
    products = {row["sku_id"]: row for row in conn.execute("SELECT * FROM products")}
    cubbies = {c["id"]: c for c in manifest["cubbies"]}
    for swap in swaps:
        for move in swap["move"]:
            target = cubbies[move["to"]]
            assert json.loads(products[move["sku_id"]]["size_json"])[2] + 0.02 <= target["clear_height_m"]
            assert set(json.loads(products[move["sku_id"]]["compatible_tools_json"])) & set(target["reachable_tools"])
            assert swap["new_capacity"][move["sku_id"]] >= 1
    assert all(row["status"] == "PROPOSED" for row in result["stored"])
    rec_id = result["stored"][0]["rec_id"]
    before = conn.execute("SELECT location_id, sku_id FROM slot_policies ORDER BY location_id").fetchall()
    decision = recommendations.decide(conn, rec_id, actor="operator", approve=True, note="ok")
    assert decision["status"] == "APPROVED"
    assert conn.execute("SELECT location_id, sku_id FROM slot_policies ORDER BY location_id").fetchall() == before
    with pytest.raises(ValueError):
        recommendations.decide(conn, rec_id, actor="operator", approve=False)
    assert result["grasp_tools"]["recommendations"] == []


def test_exports_match_filters_and_empty_database(db):
    conn, _, run, sink = db
    empty = export.export(conn, metrics.Filters(run_id=run), fmt="json")[1]
    assert json.loads(empty)["rows"]
    _order(sink, 1, 0, 10, 70)
    sink.emit("GRASP_ATTEMPT", 5.0, robot_id="goose_bot_1", sku_id="SKU-TEA-80", grasp_type="PNEUMATIC_SUCTION",
              pick_id="p", attempt_no=1, outcome="SUCCESS")
    sink.emit("GRASP_ATTEMPT", 6.0, robot_id="goose_bot_2", sku_id="SKU-TEA-80", grasp_type="PNEUMATIC_SUCTION",
              pick_id="q", attempt_no=1, outcome="FAILURE")
    sink.flush()
    filters = metrics.Filters(run_id=run, robot_id="goose_bot_1")
    media, body = export.export(conn, filters, fmt="csv", dataset="events")
    assert media == "text/csv" and body.startswith("# filters:")
    lines = [line for line in body.splitlines()[2:] if line]
    assert lines and all(",goose_bot_1," in line for line in lines)
    data = json.loads(export.export(conn, filters, fmt="json")[1])
    grasp = {(r["key"], r["field"]): r["value"] for r in data["rows"] if r["section"] == "grasp"}
    dashboard = metrics.grasp_success(conn, filters)["by_sku_tool"]
    tea = next(r for r in dashboard if r["sku_id"] == "SKU-TEA-80" and r["grasp_type"] == "PNEUMATIC_SUCTION")
    assert grasp[("SKU-TEA-80|PNEUMATIC_SUCTION", "success_rate")] == tea["success_rate"] == 1.0
