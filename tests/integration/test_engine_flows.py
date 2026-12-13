"""End-to-end orchestration flows through the production TaskEngine.

Robot actions are answered by the ScriptedAdapter test double (see
tests/fixtures/scripted_adapter.py). These tests verify orchestration logic,
inventory conservation and telemetry; they do not exercise navigation,
perception or grasp physics, which need the Gazebo simulation tests.
"""

import json

from openaisle_orchestrator.task_engine import issue_command


def _done(store, order_id, status="READY_AT_COUNTER"):
    return lambda: store.status(order_id) == status


def test_single_robot_order_end_to_end(small_store):
    store = small_store
    store.no_auto_replenishment()
    store.mode("FULFILLMENT_ACTIVE")
    sku = store.stocked_sku(2)
    order = store.order((sku, 2))
    store.run(until=_done(store, order["order_id"]))
    assert store.status(order["order_id"]) == "READY_AT_COUNTER"
    row = store.conn.execute("SELECT * FROM orders WHERE order_id = ?", (order["order_id"],)).fetchone()
    tote = f"TOTE:{row['assigned_robot_id']}:{row['assigned_crate_slot']}"
    assert row["assigned_crate_slot"] == "CRATE_SLOT_A"
    assert store.engine.inventory.on_hand(tote, sku) == 2
    assert store.conn.execute("SELECT status FROM robots").fetchone()[0] == "WAITING"

    store.engine.orders.confirm_pickup(order["order_id"], order["pickup_code"], actor="customer", t=store.t)
    store.run(until=lambda: store.conn.execute("SELECT status FROM robots").fetchone()[0] == "IDLE", steps=20)
    assert store.status(order["order_id"]) == "COMPLETED"
    assert store.engine.inventory.conservation_report()["balanced"]
    states = [row["state"] for row in store.events_of("ORDER_STATE") if row["order_id"] == order["order_id"]]
    assert states == ["PENDING", "ALLOCATED", "BATCHED", "PICKING", "READY_AT_COUNTER", "COMPLETED"]
    grasps = store.events_of("GRASP_ATTEMPT")
    assert len(grasps) == 2 and {g["outcome"] for g in grasps} == {"SUCCESS"}
    assert len(store.events_of("PLACEMENT")) == 2
    task = store.conn.execute("SELECT state FROM tasks WHERE task_type = 'FULFILLMENT'").fetchone()
    assert task["state"] == "COMPLETED"


def test_batches_up_to_four_orders_into_separate_compartments(small_store):
    store = small_store
    store.no_auto_replenishment()
    skus = [sku for sku, qty in store.engine.inventory.sellable().items() if qty >= 1][:5]
    orders = [store.order((sku, 1), name=f"C{i}") for i, sku in enumerate(skus)]
    store.mode("FULFILLMENT_ACTIVE")
    store.run(until=_done(store, orders[3]["order_id"]))
    slots = [store.conn.execute("SELECT assigned_crate_slot FROM orders WHERE order_id = ?",
                                (o["order_id"],)).fetchone()[0] for o in orders[:4]]
    assert slots == ["CRATE_SLOT_A", "CRATE_SLOT_B", "CRATE_SLOT_C", "CRATE_SLOT_D"]
    assert store.status(orders[4]["order_id"]) == "ALLOCATED"


def test_grasp_retry_then_empty_slot_marks_order_partial(small_store):
    store = small_store
    store.no_auto_replenishment()
    skus = [sku for sku, qty in store.engine.inventory.sellable().items() if qty >= 1][:2]
    order = store.order((skus[0], 1), (skus[1], 1))
    store.adapter.script("pick", {"outcome": "FAILURE", "failure_reason": "GRASP_FAILED", "tool": "MECHANICAL_GRIP"},
                         {"outcome": "SUCCESS", "grasp_verified": True},
                         {"outcome": "FAILURE", "failure_reason": "EMPTY_SLOT", "grasp_attempted": False})
    store.mode("FULFILLMENT_ACTIVE")
    store.run(until=_done(store, order["order_id"]))
    detail = store.engine.orders.get(order["order_id"])
    assert detail["partial"] == 1
    assert sorted(item["item_status"] for item in detail["items"]) == ["PICKED", "UNAVAILABLE"]
    grasps = store.events_of("GRASP_ATTEMPT")
    assert [(g["attempt_no"], g["outcome"]) for g in grasps] == [(1, "FAILURE"), (2, "SUCCESS")]
    assert store.conn.execute("SELECT COUNT(*) FROM reconciliation_items WHERE kind = 'PICK_EMPTY_SLOT'").fetchone()[0] == 1
    assert store.engine.inventory.conservation_report()["balanced"]


def _pin_to_aisle(store, aisle, count):
    """Pick ``count`` SKUs stocked in ``aisle`` and remove their stock elsewhere."""
    store.no_auto_replenishment()
    rows = store.conn.execute(
        "SELECT b.sku_id, l.location_id, l.aisle_id, b.on_hand FROM inventory_balances b "
        "JOIN storage_locations l USING (location_id) WHERE l.location_type = 'SHELF_SLOT' AND b.on_hand > 0 "
        "ORDER BY l.location_id").fetchall()
    skus = list(dict.fromkeys(row["sku_id"] for row in rows if row["aisle_id"] == aisle))[:count]
    for row in rows:
        if row["sku_id"] in skus and row["aisle_id"] != aisle:
            store.engine.inventory.adjust(location_id=row["location_id"], sku_id=row["sku_id"], delta=-row["on_hand"],
                                          reason="test setup", actor="test")
    return skus


def test_two_robots_never_share_a_reserved_single_lane_aisle(medium_store):
    store = medium_store
    store.mode("FULFILLMENT_ACTIVE")
    skus = _pin_to_aisle(store, "A02", 2)
    first = store.order((skus[0], 1), name="A")
    store.adapter.heartbeat(store.t)
    store.engine.tick(store.t)  # one robot takes the first batch before the second order exists
    second = store.order((skus[1], 1), name="B")
    occupancy_violations = []

    def check():
        holders = store.conn.execute("SELECT aisle_id, locked_by_robot_id FROM aisle_locks").fetchall()
        inside = {}
        for robot, node in store.adapter.positions.items():
            aisle = store.engine.graph.nodes[node]["aisle"]
            if aisle:
                inside.setdefault(aisle, []).append(robot)
                if not any(h["aisle_id"] == aisle and h["locked_by_robot_id"] == robot for h in holders):
                    occupancy_violations.append((robot, aisle, "inside without reservation"))
        occupancy_violations.extend((aisle, robots) for aisle, robots in inside.items() if len(robots) > 1)
        return store.status(first["order_id"]) == "READY_AT_COUNTER" and store.status(second["order_id"]) == "READY_AT_COUNTER"

    store.run(until=check)
    assert not occupancy_violations
    assert {store.conn.execute("SELECT assigned_robot_id FROM orders WHERE order_id = ?", (o["order_id"],)).fetchone()[0]
            for o in (first, second)} == {"goose_bot_1", "goose_bot_2"}
    waits = store.events_of("AISLE_WAIT")
    assert waits and all(row["value"] > 0 for row in waits)
    assert {row["state"] for row in store.events_of("AISLE_DENY")} == {"DENY"}


def test_disconnected_robot_keeps_aisle_until_clearance(medium_store):
    store = medium_store
    store.mode("FULFILLMENT_ACTIVE")
    sku = store.conn.execute(
        "SELECT b.sku_id FROM inventory_balances b JOIN storage_locations l USING (location_id) "
        "WHERE l.aisle_id = 'A02' AND b.on_hand > 1 ORDER BY l.location_id LIMIT 1").fetchone()[0]
    order = store.order((sku, 1))
    robot = aisle = None

    # The SKU may be stocked in more than one aisle; follow whichever lockable aisle the robot enters.
    def inside_aisle():
        nonlocal robot, aisle
        for robot_id, node in store.adapter.positions.items():
            here = store.engine.graph.nodes[node]["aisle"]
            if here and store.conn.execute("SELECT 1 FROM aisle_locks WHERE aisle_id = ?", (here,)).fetchone():
                robot, aisle = robot_id, here
                return True
        return False

    store.run(until=inside_aisle)
    assert robot is not None, "no robot entered a reserved aisle"
    store.adapter.online.discard(robot)
    store.adapter.hold.add(robot)
    store.run(steps=40)
    lock = store.conn.execute("SELECT * FROM aisle_locks WHERE aisle_id = ?", (aisle,)).fetchone()
    assert lock["state"] == "EXPIRED_PENDING_CLEARANCE" and lock["locked_by_robot_id"] == robot
    assert store.conn.execute("SELECT status FROM robots WHERE robot_id = ?", (robot,)).fetchone()[0] == "OFFLINE"
    other = "goose_bot_2" if robot == "goose_bot_1" else "goose_bot_1"
    assert not store.engine.locks.acquire(aisle, other, store.t)["granted"]
    # The robot reconnects inside the aisle: it reclaims the lease, finishes, and
    # leaving the aisle frees the reservation.
    store.adapter.hold.discard(robot)
    store.adapter.online.add(robot)
    store.adapter.heartbeat(store.t)
    lock = store.conn.execute("SELECT * FROM aisle_locks WHERE aisle_id = ?", (aisle,)).fetchone()
    assert lock["state"] == "HELD" and lock["locked_by_robot_id"] == robot
    store.run(until=lambda: store.engine.graph.nodes[store.adapter.positions[robot]]["aisle"] != aisle)
    held = [dict(row) for row in store.conn.execute("SELECT * FROM aisle_locks WHERE aisle_id = ?", (aisle,))]
    assert all(row["locked_by_robot_id"] != robot for row in held), held
    store.run(until=_done(store, order["order_id"]))
    assert store.engine.inventory.conservation_report()["balanced"]


def test_concurrent_orders_and_replenishment_conserve_stock(medium_store):
    store = medium_store
    inventory = store.engine.inventory
    replenishable = store.conn.execute(
        "SELECT p.location_id, p.sku_id FROM slot_policies p JOIN storage_locations b ON b.location_type = "
        "'REPLENISHMENT_BIN' JOIN inventory_balances bb ON bb.location_id = b.location_id AND bb.sku_id = p.sku_id "
        "WHERE bb.on_hand > 0 ORDER BY p.location_id LIMIT 1").fetchone()
    on_hand = inventory.on_hand(replenishable["location_id"])
    inventory.adjust(location_id=replenishable["location_id"], sku_id=replenishable["sku_id"], delta=-on_hand,
                     reason="test drain", actor="test")
    skus = [sku for sku, qty in inventory.sellable().items() if qty >= 2][:3]
    orders = [store.order((sku, 2), name=f"N{i}") for i, sku in enumerate(skus)]
    store.mode("FULFILLMENT_ACTIVE")

    def finished():
        rt = store.conn.execute("SELECT state FROM replenishment_tasks").fetchall()
        return (all(store.status(o["order_id"]) == "READY_AT_COUNTER" for o in orders)
                and rt and all(row["state"] == "COMPLETED" for row in rt))

    store.run(until=finished)
    task = store.conn.execute("SELECT * FROM replenishment_tasks WHERE destination_location = ?",
                              (replenishable["location_id"],)).fetchone()
    assert task["state"] == "COMPLETED" and task["completed_qty"] == task["requested_qty"] > 0
    assert inventory.on_hand(replenishable["location_id"]) == task["completed_qty"]
    assert inventory.slot_state(replenishable["location_id"])["inbound"] == 0
    states = [row["state"] for row in store.events_of("REPLENISHMENT_STATE") if row["task_id"] == task["task_id"]]
    assert states[0] == "RESERVED" and states[-1] == "COMPLETED" and "IN_TRANSIT" in states
    report = inventory.conservation_report()
    assert report["balanced"], report
    assert inventory.totals_by_type().get("GRIPPER", 0) == 0


def test_low_battery_robot_docks_and_rejoins(small_store):
    store = small_store
    robot = store.manifest["robots"][0]["id"]
    store.adapter.battery[robot] = 15.0
    store.mode("FULFILLMENT_ACTIVE")
    store.run(until=lambda: store.conn.execute("SELECT status FROM robots").fetchone()[0] == "CHARGING", steps=50)
    task = store.conn.execute("SELECT * FROM tasks WHERE task_type = 'CHARGE'").fetchone()
    assert task["state"] == "ACTIVE"
    store.adapter.charging[robot] = True
    store.adapter.battery[robot] = 85.0
    store.run(until=lambda: store.conn.execute("SELECT state FROM tasks WHERE task_type = 'CHARGE'").fetchone()[0]
              == "COMPLETED", steps=50)
    # Back in the fleet: no longer charging, and free to take the queued replenishment work.
    assert store.conn.execute("SELECT status FROM robots").fetchone()[0] not in ("CHARGING", "DOCKING", "OFFLINE")
    assert [row["value"] for row in store.events_of("BATTERY")][:1] == [15.0]


def test_emergency_stop_cancels_actions_and_resumes(small_store):
    store = small_store
    store.no_auto_replenishment()
    store.mode("FULFILLMENT_ACTIVE")
    order = store.order((store.stocked_sku(1), 1))
    store.adapter.heartbeat(store.t)
    store.engine.tick(store.t)
    assert store.adapter.pending
    store.mode("EMERGENCY_STOP")
    store.engine.tick(store.t + 1)
    assert store.adapter.stopped == 1 and not store.adapter.pending
    assert store.conn.execute("SELECT status FROM robots").fetchone()[0] == "ESTOPPED"
    store.run(steps=5)
    assert len(store.adapter.started) == 1
    try:
        store.mode("FULFILLMENT_ACTIVE", reason="")
        raise AssertionError("leaving e-stop without a reason must fail")
    except ValueError:
        pass
    store.mode("FULFILLMENT_ACTIVE", reason="area inspected")
    store.run(until=_done(store, order["order_id"]))
    assert store.status(order["order_id"]) == "READY_AT_COUNTER"


def test_dropped_object_stops_task_until_operator(small_store):
    store = small_store
    skus = [sku for sku, qty in store.engine.inventory.sellable().items() if qty >= 1][:2]
    order = store.order((skus[0], 1), (skus[1], 1))
    store.no_auto_replenishment()
    store.adapter.script("pick", {"outcome": "SUCCESS", "grasp_verified": True})
    store.adapter.script("place", {"outcome": "FAILURE", "verified": False, "failure_reason": "DROPPED",
                                   "item_in_gripper": False})
    store.mode("FULFILLMENT_ACTIVE")
    fulfillment = "SELECT * FROM tasks WHERE task_type = 'FULFILLMENT'"
    store.run(until=lambda: (store.conn.execute(fulfillment).fetchone() or {"state": None})["state"] == "WAITING",
              steps=60)
    task = store.conn.execute(fulfillment).fetchone()
    assert "dropped" in task["failure_reason"]
    assert store.conn.execute("SELECT COUNT(*) FROM reconciliation_items WHERE kind = 'DROPPED_ITEM'").fetchone()[0] == 1
    started = len(store.adapter.started)
    store.run(steps=5)
    assert len(store.adapter.started) == started
    issue_command(store.conn, "abort_task", {"task_id": task["task_id"]}, actor="operator")
    issue_command(store.conn, "resume_task", {"task_id": task["task_id"]}, actor="operator")
    store.run(until=lambda: store.status(order["order_id"]) in ("READY_AT_COUNTER", "FAILED"))
    assert store.status(order["order_id"]) == "FAILED"
    report = store.engine.inventory.conservation_report()
    assert report["balanced"] and report["outflow_by_type"].get("LOSS_PENDING_RECONCILIATION") == 1


def test_night_shift_audit_flags_uncertain_and_corrects_empty(small_store):
    store = small_store
    store.no_auto_replenishment()
    locations = [row[0] for row in store.conn.execute(
        "SELECT p.location_id FROM slot_policies p JOIN inventory_balances b USING (location_id) "
        "WHERE b.on_hand > 0 ORDER BY p.location_id LIMIT 2")]
    store.adapter.script("observe", {"outcome": "SUCCESS", "classification": "EMPTY", "confidence": 0.97},
                         {"outcome": "SUCCESS", "classification": "UNCERTAIN", "confidence": 0.4})
    issue_command(store.conn, "request_audit", {"locations": locations}, actor="operator")
    store.mode("NIGHT_SHIFT")
    store.run(until=lambda: (store.conn.execute("SELECT state FROM tasks WHERE task_type = 'AUDIT'").fetchone() or
                             [None])[0] == "COMPLETED", steps=80)
    plan = json.loads(store.conn.execute("SELECT plan_json FROM tasks WHERE task_type = 'AUDIT'").fetchone()[0])
    results = [step["result"]["action"] for step in plan["steps"] if step["op"] == "audit"]
    assert results == ["adjusted", "flagged"]
    assert store.engine.inventory.on_hand(locations[0]) == 0


def test_routine_restocking_leaves_half_the_fleet_for_orders(medium_store):
    store = medium_store
    inventory = store.engine.inventory
    # Drain several stocked shelf slots below their reorder points so restocking work queues up.
    slots = store.conn.execute(
        "SELECT b.location_id, b.sku_id, b.on_hand FROM inventory_balances b JOIN storage_locations l "
        "ON l.location_id = b.location_id WHERE l.location_type = 'SHELF_SLOT' AND b.on_hand > 0 "
        "ORDER BY b.location_id LIMIT 4").fetchall()
    for row in slots:
        inventory.adjust(location_id=row["location_id"], sku_id=row["sku_id"], delta=-row["on_hand"],
                         reason="test drain", actor="test")
    store.mode("FULFILLMENT_ACTIVE")
    busiest = []

    def restocking_robots():
        count = store.conn.execute(
            "SELECT COUNT(*) FROM robots r JOIN tasks k ON k.task_id = r.current_task_id "
            "WHERE k.task_type = 'REPLENISHMENT'").fetchone()[0]
        busiest.append(count)
        return False

    store.run(until=restocking_robots, steps=200)
    assert max(busiest) == 1  # two robots, share 0.5
    queued = store.conn.execute("SELECT COUNT(*) FROM tasks WHERE task_type = 'REPLENISHMENT'").fetchone()[0]
    assert queued >= 2
