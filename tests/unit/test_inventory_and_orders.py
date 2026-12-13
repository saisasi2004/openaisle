"""Inventory, orders, replenishment quantities, reconciliation and locks."""

import sqlite3

import pytest

from openaisle_orchestrator.aisle_locks import AisleLockManager
from openaisle_orchestrator.battery_policy import BatteryPolicy
from openaisle_orchestrator.inventory_manager import InventoryError, InventoryManager
from openaisle_orchestrator.order_manager import OrderError, OrderManager
from openaisle_orchestrator.replenishment_scheduler import ReplenishmentScheduler, replenishment_quantity
from openaisle_orchestrator.stock_reconciliation import StockReconciliation

from conftest import make_db


@pytest.fixture
def db(tmp_path):
    conn, config, artefacts = make_db(tmp_path)
    return conn, config, artefacts


def test_specification_replenishment_example():
    # on hand 3, reorder point 4, target 10, reserve 5, nothing inbound -> 5 units, shortage 2
    assert replenishment_quantity(on_hand=3, target=10, inbound=0, available_reserve=5, free_capacity=7) == (5, 2)
    assert replenishment_quantity(on_hand=10, target=10, inbound=0, available_reserve=5, free_capacity=0) == (0, 0)
    assert replenishment_quantity(on_hand=2, target=6, inbound=4, available_reserve=9, free_capacity=0) == (0, 0)
    assert replenishment_quantity(on_hand=-1 + 1, target=4, inbound=0, available_reserve=0, free_capacity=4) == (0, 4)


def test_movements_are_idempotent_non_negative_and_conserved(db):
    conn, _, artefacts = db
    inventory = InventoryManager(conn)
    slot = next(b for b in artefacts["seed"]["balances"] if b["location_id"].startswith("R01"))
    before = inventory.conservation_report()
    assert before["balanced"]
    inventory.move(event_id="m1", movement_type="TRANSFER", sku_id=slot["sku_id"], quantity=1,
                   source=slot["location_id"], destination="QUARANTINE_BIN")
    replay = inventory.move(event_id="m1", movement_type="TRANSFER", sku_id=slot["sku_id"], quantity=1,
                            source=slot["location_id"], destination="QUARANTINE_BIN")
    assert replay[0]["replayed"]
    assert inventory.on_hand(slot["location_id"]) == slot["on_hand"] - 1
    with pytest.raises(InventoryError):
        inventory.move(event_id="m2", movement_type="TRANSFER", sku_id=slot["sku_id"], quantity=999,
                       source=slot["location_id"], destination="QUARANTINE_BIN")
    with pytest.raises(sqlite3.IntegrityError):
        conn.execute("UPDATE inventory_balances SET on_hand = -1 WHERE location_id = ?", (slot["location_id"],))
    assert inventory.conservation_report()["balanced"]


def test_receipts_fefo_and_storefront_excludes_reserve(db):
    conn, _, _ = db
    inventory = InventoryManager(conn)
    sku = "SKU-MILK-1L"
    sellable_before = inventory.sellable(sku)[sku]
    inventory.receive(receipt_id="r1", sku_id=sku, quantity=5, lot="L-LATE", expiry="2027-03-01",
                      destination="RESERVE_BIN_01", received_by="op")
    inventory.receive(receipt_id="r2", sku_id=sku, quantity=2, lot="L-SOON", expiry="2027-01-10",
                      destination="RESERVE_BIN_01", received_by="op")
    assert inventory.receive(receipt_id="r2", sku_id=sku, quantity=2, lot="L-SOON", destination="RESERVE_BIN_01",
                             received_by="op")["replayed"]
    assert inventory.sellable(sku)[sku] == sellable_before
    legs = inventory.move(event_id="stage", movement_type="TRANSFER", sku_id=sku, quantity=3,
                          source="RESERVE_BIN_01", destination="REPLENISHMENT_1_BIN_1")
    assert [(leg["lot"], leg["quantity"]) for leg in legs][0] == ("L-SOON", 2)
    with pytest.raises(InventoryError, match="receipts go to"):
        inventory.receive(receipt_id="r3", sku_id=sku, quantity=1, lot="X", destination="R01_F1_B01_T1",
                          received_by="op")


def test_order_allocation_is_atomic_and_cancellation_releases(db):
    conn, _, _ = db
    inventory = InventoryManager(conn)
    orders = OrderManager(conn, inventory)
    sku, available = max(inventory.sellable().items(), key=lambda item: item[1])
    first = orders.create_order("Ada", [{"sku_id": sku, "quantity": 4}])
    assert first["status"] == "ALLOCATED"
    assert inventory.sellable(sku)[sku] == available - 4
    while inventory.sellable(sku)[sku] >= 4:
        orders.create_order("Drain", [{"sku_id": sku, "quantity": 4}])
    remaining = inventory.sellable(sku)[sku]
    with pytest.raises(OrderError) as error:
        orders.create_order("Bob", [{"sku_id": sku, "quantity": remaining + 1}])
    assert error.value.details["shortages"][sku] == {"requested": remaining + 1, "available": remaining}
    assert inventory.sellable(sku)[sku] == remaining
    available = remaining + 4
    with pytest.raises(OrderError, match="tote compartment"):
        other = next(name for name in inventory.sellable() if name != sku)
        orders.create_order("Cy", [{"sku_id": sku, "quantity": 4}, {"sku_id": other, "quantity": 3}])
    orders.cancel(first["order_id"], actor="Ada", access_code=first["access_code"])
    assert inventory.sellable(sku)[sku] == available
    with pytest.raises(OrderError):
        orders.get(first["order_id"], access_code="wrong")


def test_replenishment_tasks_reserve_and_deduplicate(db):
    conn, _, artefacts = db
    inventory = InventoryManager(conn)
    scheduler = ReplenishmentScheduler(conn, inventory)
    bin_sku = {loc["location_id"]: loc["permitted_sku"] for loc in artefacts["seed"]["locations"]
               if loc["location_type"] == "REPLENISHMENT_BIN"}
    sku = bin_sku["REPLENISHMENT_1_BIN_1"]
    slot = next(loc for loc in artefacts["seed"]["locations"]
                if loc["location_type"] == "SHELF_SLOT" and loc["permitted_sku"] == sku)
    on_hand = inventory.on_hand(slot["location_id"])
    if on_hand:
        inventory.adjust(location_id=slot["location_id"], sku_id=sku, delta=-on_hand, reason="test", actor="t")
    first = scheduler.create(slot["location_id"], trigger="MANUAL", t=0.0, request_key="k1")
    assert first["created"] and first["quantity"] == min(slot["capacity"], first["plan"]["available_reserve"])
    assert scheduler.create(slot["location_id"], trigger="MANUAL", t=1.0, request_key="k1")["duplicate"]
    assert scheduler.create(slot["location_id"], trigger="AUTOMATIC", t=1.0)["duplicate"]
    assert inventory.slot_state(slot["location_id"])["inbound"] == first["quantity"]
    scheduler.cancel(first["task_id"], actor="op", t=2.0)
    assert inventory.slot_state(slot["location_id"])["inbound"] == 0
    reserved = conn.execute("SELECT SUM(reserved) FROM inventory_balances WHERE location_id = ?",
                            (first["plan"]["source"],)).fetchone()[0]
    assert reserved == 0


def test_replenishment_reports_shortage_and_full_shelf(db):
    conn, _, artefacts = db
    inventory = InventoryManager(conn)
    scheduler = ReplenishmentScheduler(conn, inventory)
    accessible = {loc["permitted_sku"] for loc in artefacts["seed"]["locations"]
                  if loc["location_type"] == "REPLENISHMENT_BIN"}
    slot = next(loc for loc in artefacts["seed"]["locations"] if loc["location_type"] == "SHELF_SLOT"
                and loc["permitted_sku"] and loc["permitted_sku"] not in accessible)
    result = scheduler.create(slot["location_id"], trigger="MANUAL", t=0.0)
    assert not result["created"]
    full = next(loc for loc in artefacts["seed"]["locations"] if loc["location_type"] == "SHELF_SLOT"
                and loc["permitted_sku"] in accessible)
    gap = full["capacity"] - inventory.on_hand(full["location_id"])
    if gap:
        inventory.adjust(location_id=full["location_id"], sku_id=full["permitted_sku"], delta=gap, reason="fill",
                         actor="t")
    assert scheduler.create(full["location_id"], trigger="MANUAL", t=0.0)["reason"] == "shelf is full"
    alerts = conn.execute("SELECT message FROM alerts WHERE category = 'replenishment'").fetchall()
    assert any("no robot-accessible reserve" in row[0] for row in alerts)


def test_audit_observations_update_only_when_reliable(db):
    conn, _, artefacts = db
    inventory = InventoryManager(conn)
    rec = StockReconciliation(conn, inventory, auto_update_confidence=0.9)
    stocked = [b["location_id"] for b in artefacts["seed"]["balances"] if b["location_id"].startswith("R0")]
    empty_slot = next(loc["location_id"] for loc in artefacts["seed"]["locations"]
                      if loc["location_type"] == "SHELF_SLOT" and loc["permitted_sku"]
                      and loc["location_id"] not in stocked)
    assert rec.apply_observation(location_id=stocked[0], classification="EMPTY", confidence=0.97, robot_id=None,
                                 task_id=None, t=1.0)["action"] == "adjusted"
    assert inventory.on_hand(stocked[0]) == 0
    assert rec.apply_observation(location_id=stocked[1], classification="EMPTY", confidence=0.6, robot_id=None,
                                 task_id=None, t=1.0)["action"] == "flagged"
    assert inventory.on_hand(stocked[1]) > 0
    flagged = rec.apply_observation(location_id=empty_slot, classification="OCCUPIED", confidence=0.99,
                                    robot_id=None, task_id=None, t=1.0)
    assert flagged["action"] == "flagged"
    assert rec.apply_observation(location_id=stocked[2], classification="SENSOR_FAILURE", confidence=0.0,
                                 robot_id=None, task_id=None, t=1.0)["action"] == "flagged"
    rec.resolve(flagged["rec_id"], actor="op", resolution="ADJUST", counted_qty=2, note="counted")
    assert inventory.on_hand(empty_slot) == 2
    assert inventory.conservation_report()["balanced"]


def test_aisle_lock_lease_expiry_needs_clearance(db):
    conn, _, artefacts = db
    locks = AisleLockManager(conn, lease_s=10.0)
    a = locks.acquire("A01", "goose_bot_1", t=0.0)
    assert a["granted"]
    conn.execute("INSERT INTO robots (robot_id, store_id, namespace, registered_at) "
                 "VALUES ('goose_bot_2', 'openaisle-dev', '/goose_bot_2', 'now')")
    assert not locks.acquire("A01", "goose_bot_2", t=1.0)["granted"]
    assert locks.renew("A01", "goose_bot_1", a["token"], t=5.0)
    assert not locks.renew("A01", "goose_bot_1", "wrong-token", t=5.0)
    denied = locks.acquire("A01", "goose_bot_2", t=30.0)
    assert not denied["granted"] and "clearance" in denied["reason"]
    assert not locks.acquire("A01", "goose_bot_2", t=60.0)["granted"]
    # Owner reports a fresh, localised pose inside the aisle: still reserved.
    inside = artefacts["manifest"]["aisles"][1]["rect"]
    assert locks.verify_clearance_from_pose("goose_bot_1", inside["cx"], inside["cy"], 61.0, True, 61.0) == []
    # A stale pose outside does not count either.
    assert locks.verify_clearance_from_pose("goose_bot_1", 0.0, -5.0, 50.0, True, 61.0) == []
    assert locks.verify_clearance_from_pose("goose_bot_1", 0.0, -5.0, 61.0, True, 61.0) == ["A01"]
    assert locks.acquire("A01", "goose_bot_2", t=62.0)["granted"]
    with pytest.raises(ValueError):
        locks.operator_clear("A01", "op", "  ")
    assert locks.operator_clear("A01", "op", "walked the aisle, clear")
    override = locks.override("A01", "goose_bot_1", "op", "fire exit", t=70.0)
    assert override["granted"] and not locks.acquire("A01", "goose_bot_2", t=71.0)["granted"]
    assert conn.execute("SELECT COUNT(*) FROM audit_log WHERE action IN ('aisle_clearance', 'aisle_override')").fetchone()[0] == 2


def test_battery_policy():
    policy = BatteryPolicy(enabled=True, low_pct=20, recharge_pct=80, capacity_wh=960, idle_w=60,
                           drive_w_per_mps=180, arm_active_w=150)
    assert not policy.accepts_work(None) and not policy.accepts_work(20) and policy.accepts_work(21)
    assert policy.needs_charge(19.9) and not policy.charged(79) and policy.charged(80)
    assert policy.can_complete(60, 100, 8, 20) and not policy.can_complete(21, 2000, 40, 50)
