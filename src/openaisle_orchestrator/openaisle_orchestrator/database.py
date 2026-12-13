"""SQLite schema, migrations and seeding for one OpenAisle store run.

The database is the shared record between the orchestrator (the single
authority for task state and robot commands), the web backend (which submits
orders, receipts and operator requests and reads state) and the analytics
collector. SQLite in WAL mode supports this single-host prototype; a
distributed fleet needs a server database and a coordination service.

Conventions:
* ``*_at`` columns hold UTC wall-clock ISO-8601 strings for audit.
* ``*_t`` columns hold seconds on the run clock (simulation time when
  ``use_sim_time`` is true), which is what durations and leases use.
* Quantities are integers with non-negative CHECK constraints; every stock
  change goes through ``inventory_movements`` with a unique event ID.
"""

from __future__ import annotations

from contextlib import contextmanager
from datetime import datetime, timezone
import json
from pathlib import Path
import sqlite3

ORDER_STATUSES = ("PENDING", "ALLOCATED", "BATCHED", "PICKING", "READY_AT_COUNTER", "COMPLETED", "FAILED",
                  "CANCELLED")
ROBOT_STATUSES = ("OFFLINE", "IDLE", "NAVIGATING", "PICKING", "PLACING", "RESTOCKING", "AUDITING", "WAITING",
                  "CHARGING", "DOCKING", "DELIVERING", "MAPPING", "FAULT", "ESTOPPED")
OPERATING_MODES = ("IDLE", "EXPLORE_MAPPING", "FULFILLMENT_ACTIVE", "NIGHT_SHIFT", "EMERGENCY_STOP")
REPLENISHMENT_STATES = ("QUEUED", "RESERVED", "PICKING", "IN_TRANSIT", "PLACING", "VERIFYING", "COMPLETED",
                        "PARTIAL", "FAILED", "CANCELLED", "RECONCILIATION_REQUIRED")
REPLENISHMENT_TERMINAL = ("COMPLETED", "PARTIAL", "FAILED", "CANCELLED", "RECONCILIATION_REQUIRED")
LOCATION_TYPES = ("SHELF_SLOT", "RESERVE_BIN", "REPLENISHMENT_BIN", "QUARANTINE_BIN", "RECEIVING", "DISPATCH_BAY",
                  "TOTE_COMPARTMENT", "GRIPPER")


def _in(values) -> str:
    return "(" + ", ".join(f"'{value}'" for value in values) + ")"


MIGRATIONS: list[tuple[str, str]] = [
    ("core", f"""
CREATE TABLE stores (
    store_id TEXT PRIMARY KEY,
    name TEXT NOT NULL,
    profile TEXT NOT NULL,
    config_sha256 TEXT NOT NULL,
    run_dir TEXT,
    created_at TEXT NOT NULL
);

CREATE TABLE system_state (
    id INTEGER PRIMARY KEY CHECK (id = 1),
    store_id TEXT NOT NULL REFERENCES stores(store_id),
    operating_mode TEXT NOT NULL DEFAULT 'IDLE' CHECK (operating_mode IN {_in(OPERATING_MODES)}),
    mode_changed_at TEXT,
    mode_changed_by TEXT,
    mode_reason TEXT,
    orchestrator_heartbeat_at TEXT,
    clock_t REAL,
    clock_source TEXT,
    ros_connected INTEGER NOT NULL DEFAULT 0,
    current_run_id TEXT,
    map_version TEXT
);

CREATE TABLE robots (
    robot_id TEXT PRIMARY KEY,
    store_id TEXT NOT NULL REFERENCES stores(store_id),
    namespace TEXT UNIQUE NOT NULL,
    status TEXT NOT NULL DEFAULT 'OFFLINE' CHECK (status IN {_in(ROBOT_STATUSES)}),
    enabled INTEGER NOT NULL DEFAULT 1,
    battery_pct REAL CHECK (battery_pct IS NULL OR (battery_pct >= 0 AND battery_pct <= 100)),
    battery_source TEXT,
    charging INTEGER NOT NULL DEFAULT 0,
    pose_x REAL, pose_y REAL, pose_yaw REAL, pose_frame TEXT, pose_t REAL,
    localized INTEGER NOT NULL DEFAULT 0,
    nav_ready INTEGER NOT NULL DEFAULT 0,
    manip_ready INTEGER NOT NULL DEFAULT 0,
    active_tool TEXT,
    current_aisle TEXT,
    current_node TEXT,
    current_task_id TEXT,
    home_station TEXT,
    fault TEXT,
    crate_slots_json TEXT,
    last_heartbeat_t REAL,
    last_heartbeat_at TEXT,
    registered_at TEXT NOT NULL
);

CREATE TABLE aisles (
    aisle_id TEXT PRIMARY KEY,
    kind TEXT NOT NULL,
    single_lane INTEGER NOT NULL,
    lockable INTEGER NOT NULL,
    polygon_json TEXT NOT NULL,
    staging_json TEXT NOT NULL
);

CREATE TABLE aisle_locks (
    aisle_id TEXT PRIMARY KEY REFERENCES aisles(aisle_id),
    state TEXT NOT NULL CHECK (state IN ('HELD', 'EXPIRED_PENDING_CLEARANCE', 'OVERRIDE')),
    locked_by_robot_id TEXT REFERENCES robots(robot_id),
    lock_token TEXT NOT NULL,
    locked_t REAL NOT NULL,
    renewed_t REAL NOT NULL,
    lease_expires_t REAL NOT NULL,
    locked_at TEXT NOT NULL,
    override_by TEXT,
    note TEXT
);

CREATE TABLE aisle_lock_events (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    aisle_id TEXT NOT NULL,
    robot_id TEXT,
    event TEXT NOT NULL,
    t REAL,
    created_at TEXT NOT NULL,
    detail TEXT
);

CREATE TABLE storage_locations (
    location_id TEXT PRIMARY KEY,
    location_type TEXT NOT NULL CHECK (location_type IN {_in(LOCATION_TYPES)}),
    aisle_id TEXT, rack_id TEXT, face INTEGER, bay INTEGER, tier INTEGER,
    station_id TEXT, robot_id TEXT,
    marker_id INTEGER,
    standoff_node TEXT, approach_node TEXT,
    pose_json TEXT,
    capacity INTEGER NOT NULL DEFAULT 0 CHECK (capacity >= 0),
    enabled INTEGER NOT NULL DEFAULT 1,
    reachable_tools_json TEXT,
    label TEXT
);
CREATE INDEX idx_locations_type ON storage_locations(location_type);

CREATE TABLE shelf_markers (
    aruco_id INTEGER PRIMARY KEY,
    kind TEXT NOT NULL,
    ref TEXT NOT NULL,
    plan_x REAL, plan_y REAL, plan_z REAL, plan_yaw REAL,
    map_x REAL, map_y REAL, map_z REAL, map_yaw REAL,
    observations INTEGER NOT NULL DEFAULT 0,
    spread_m REAL,
    source TEXT NOT NULL DEFAULT 'PLAN' CHECK (source IN ('PLAN', 'OBSERVED')),
    approved INTEGER NOT NULL DEFAULT 0,
    approved_by TEXT,
    approved_at TEXT,
    map_version TEXT,
    updated_at TEXT
);

CREATE TABLE products (
    sku_id TEXT PRIMARY KEY,
    name TEXT NOT NULL,
    category TEXT,
    price REAL NOT NULL CHECK (price >= 0),
    grasp_type TEXT NOT NULL CHECK (grasp_type IN ('MECHANICAL_GRIP', 'PNEUMATIC_SUCTION')),
    grip_force TEXT NOT NULL DEFAULT 'MEDIUM' CHECK (grip_force IN ('LOW', 'MEDIUM', 'HIGH')),
    compatible_tools_json TEXT NOT NULL,
    shape TEXT, size_json TEXT, mass_kg REAL, fragile INTEGER NOT NULL DEFAULT 0, color_json TEXT,
    image_url TEXT,
    active INTEGER NOT NULL DEFAULT 1,
    updated_at TEXT
);

CREATE TABLE slot_policies (
    location_id TEXT PRIMARY KEY REFERENCES storage_locations(location_id),
    sku_id TEXT NOT NULL REFERENCES products(sku_id),
    reorder_point INTEGER NOT NULL CHECK (reorder_point >= 0),
    target_qty INTEGER NOT NULL CHECK (target_qty >= reorder_point),
    placement_pattern TEXT NOT NULL,
    updated_at TEXT
);

CREATE TABLE inventory_balances (
    location_id TEXT NOT NULL REFERENCES storage_locations(location_id),
    sku_id TEXT NOT NULL REFERENCES products(sku_id),
    lot TEXT NOT NULL DEFAULT '',
    expiry TEXT,
    on_hand INTEGER NOT NULL DEFAULT 0 CHECK (on_hand >= 0),
    reserved INTEGER NOT NULL DEFAULT 0 CHECK (reserved >= 0 AND reserved <= on_hand),
    inbound INTEGER NOT NULL DEFAULT 0 CHECK (inbound >= 0),
    updated_at TEXT,
    PRIMARY KEY (location_id, sku_id, lot)
);
CREATE INDEX idx_balances_sku ON inventory_balances(sku_id);

CREATE TABLE inventory_movements (
    event_id TEXT PRIMARY KEY,
    movement_type TEXT NOT NULL,
    source_location TEXT,
    destination_location TEXT,
    sku_id TEXT NOT NULL REFERENCES products(sku_id),
    lot TEXT NOT NULL DEFAULT '',
    quantity INTEGER NOT NULL CHECK (quantity > 0),
    task_id TEXT,
    order_id INTEGER,
    actor TEXT,
    t REAL,
    created_at TEXT NOT NULL,
    note TEXT,
    CHECK (source_location IS NOT NULL OR destination_location IS NOT NULL)
);
CREATE INDEX idx_movements_sku ON inventory_movements(sku_id, created_at);
CREATE INDEX idx_movements_task ON inventory_movements(task_id);

CREATE TABLE receipts (
    receipt_id TEXT PRIMARY KEY,
    sku_id TEXT NOT NULL REFERENCES products(sku_id),
    lot TEXT NOT NULL,
    expiry TEXT,
    quantity INTEGER NOT NULL CHECK (quantity > 0),
    destination_location TEXT NOT NULL REFERENCES storage_locations(location_id),
    received_by TEXT NOT NULL,
    note TEXT,
    created_at TEXT NOT NULL
);

CREATE TABLE orders (
    order_id INTEGER PRIMARY KEY AUTOINCREMENT,
    customer_name TEXT NOT NULL,
    access_code TEXT NOT NULL,
    pickup_code TEXT NOT NULL,
    status TEXT NOT NULL DEFAULT 'PENDING' CHECK (status IN {_in(ORDER_STATUSES)}),
    partial INTEGER NOT NULL DEFAULT 0,
    priority INTEGER NOT NULL DEFAULT 0,
    assigned_robot_id TEXT REFERENCES robots(robot_id),
    assigned_crate_slot TEXT,
    batch_task_id TEXT,
    dispatch_bay TEXT,
    created_at TEXT NOT NULL,
    created_t REAL,
    fulfillment_started_t REAL,
    ready_t REAL,
    completed_t REAL,
    completed_at TEXT,
    failure_reason TEXT,
    updated_at TEXT
);
CREATE INDEX idx_orders_status ON orders(status, priority, order_id);
CREATE INDEX idx_orders_robot ON orders(assigned_robot_id);

CREATE TABLE order_items (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    order_id INTEGER NOT NULL REFERENCES orders(order_id),
    sku_id TEXT NOT NULL REFERENCES products(sku_id),
    quantity INTEGER NOT NULL CHECK (quantity > 0),
    picked_qty INTEGER NOT NULL DEFAULT 0 CHECK (picked_qty >= 0 AND picked_qty <= quantity),
    item_status TEXT NOT NULL DEFAULT 'QUEUED',
    failure_reason TEXT
);
CREATE INDEX idx_order_items_order ON order_items(order_id);

CREATE TABLE order_allocations (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    order_item_id INTEGER NOT NULL REFERENCES order_items(id),
    location_id TEXT NOT NULL REFERENCES storage_locations(location_id),
    sku_id TEXT NOT NULL,
    lot TEXT NOT NULL,
    quantity INTEGER NOT NULL CHECK (quantity > 0),
    picked_qty INTEGER NOT NULL DEFAULT 0 CHECK (picked_qty >= 0 AND picked_qty <= quantity),
    state TEXT NOT NULL DEFAULT 'RESERVED' CHECK (state IN ('RESERVED', 'PICKED', 'RELEASED', 'FAILED'))
);
CREATE INDEX idx_allocations_item ON order_allocations(order_item_id);

CREATE TABLE order_status_history (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    order_id INTEGER NOT NULL REFERENCES orders(order_id),
    from_status TEXT,
    to_status TEXT NOT NULL,
    t REAL,
    created_at TEXT NOT NULL,
    reason TEXT
);

CREATE TABLE tasks (
    task_id TEXT PRIMARY KEY,
    task_type TEXT NOT NULL CHECK (task_type IN ('FULFILLMENT', 'REPLENISHMENT', 'AUDIT', 'CHARGE', 'MAPPING', 'RECOVERY')),
    robot_id TEXT REFERENCES robots(robot_id),
    state TEXT NOT NULL CHECK (state IN ('QUEUED', 'ACTIVE', 'WAITING', 'COMPLETED', 'PARTIAL', 'FAILED', 'CANCELLED')),
    priority INTEGER NOT NULL DEFAULT 0,
    plan_json TEXT NOT NULL,
    step_index INTEGER NOT NULL DEFAULT 0,
    created_t REAL, started_t REAL, finished_t REAL,
    created_at TEXT NOT NULL,
    updated_at TEXT,
    failure_reason TEXT,
    cancel_requested INTEGER NOT NULL DEFAULT 0
);
CREATE INDEX idx_tasks_state ON tasks(state, task_type);
CREATE INDEX idx_tasks_robot ON tasks(robot_id, state);

CREATE TABLE task_attempts (
    attempt_id TEXT PRIMARY KEY,
    task_id TEXT NOT NULL REFERENCES tasks(task_id),
    robot_id TEXT,
    step INTEGER,
    action TEXT NOT NULL,
    attempt_no INTEGER NOT NULL DEFAULT 1,
    outcome TEXT NOT NULL DEFAULT 'PENDING' CHECK (outcome IN ('PENDING', 'SUCCESS', 'FAILURE', 'UNKNOWN', 'CANCELLED')),
    failure_reason TEXT,
    started_t REAL,
    finished_t REAL,
    request_json TEXT,
    result_json TEXT
);
CREATE INDEX idx_attempts_task ON task_attempts(task_id);

CREATE TABLE replenishment_tasks (
    task_id TEXT PRIMARY KEY,
    source_location TEXT REFERENCES storage_locations(location_id),
    destination_location TEXT NOT NULL REFERENCES storage_locations(location_id),
    sku_id TEXT NOT NULL REFERENCES products(sku_id),
    lot TEXT,
    requested_qty INTEGER NOT NULL CHECK (requested_qty >= 0),
    completed_qty INTEGER NOT NULL DEFAULT 0 CHECK (completed_qty >= 0),
    in_transit_qty INTEGER NOT NULL DEFAULT 0 CHECK (in_transit_qty >= 0),
    failed_qty INTEGER NOT NULL DEFAULT 0 CHECK (failed_qty >= 0),
    shortage_qty INTEGER NOT NULL DEFAULT 0 CHECK (shortage_qty >= 0),
    priority INTEGER NOT NULL DEFAULT 0,
    trigger TEXT NOT NULL CHECK (trigger IN ('AUTOMATIC', 'NIGHT_SHIFT', 'PRIORITY', 'MANUAL')),
    state TEXT NOT NULL CHECK (state IN {_in(REPLENISHMENT_STATES)}),
    robot_id TEXT REFERENCES robots(robot_id),
    request_key TEXT,
    failure_reason TEXT,
    requested_by TEXT,
    created_at TEXT NOT NULL,
    updated_at TEXT,
    created_t REAL,
    completed_t REAL
);
CREATE UNIQUE INDEX uq_active_replenishment_slot ON replenishment_tasks(destination_location, sku_id)
    WHERE state NOT IN {_in(REPLENISHMENT_TERMINAL)};
CREATE UNIQUE INDEX uq_replenishment_request_key ON replenishment_tasks(request_key) WHERE request_key IS NOT NULL;

CREATE TABLE reconciliation_items (
    rec_id TEXT PRIMARY KEY,
    kind TEXT NOT NULL,
    location_id TEXT,
    sku_id TEXT,
    expected_qty INTEGER,
    observed TEXT,
    confidence REAL,
    task_id TEXT,
    robot_id TEXT,
    state TEXT NOT NULL DEFAULT 'OPEN' CHECK (state IN ('OPEN', 'RESOLVED', 'DISMISSED')),
    resolution TEXT,
    resolved_by TEXT,
    detail_json TEXT,
    created_at TEXT NOT NULL,
    resolved_at TEXT
);

CREATE TABLE alerts (
    alert_id INTEGER PRIMARY KEY AUTOINCREMENT,
    severity TEXT NOT NULL CHECK (severity IN ('INFO', 'WARNING', 'CRITICAL')),
    category TEXT NOT NULL,
    message TEXT NOT NULL,
    robot_id TEXT, task_id TEXT, order_id INTEGER,
    dedupe_key TEXT,
    t REAL,
    created_at TEXT NOT NULL,
    acknowledged INTEGER NOT NULL DEFAULT 0,
    acknowledged_by TEXT,
    acknowledged_at TEXT
);
CREATE INDEX idx_alerts_open ON alerts(acknowledged, alert_id);

CREATE TABLE commands (
    command_id INTEGER PRIMARY KEY AUTOINCREMENT,
    command TEXT NOT NULL,
    payload_json TEXT NOT NULL DEFAULT '{{}}',
    issued_by TEXT NOT NULL,
    state TEXT NOT NULL DEFAULT 'PENDING' CHECK (state IN ('PENDING', 'DONE', 'REJECTED')),
    result TEXT,
    created_at TEXT NOT NULL,
    processed_at TEXT
);

CREATE TABLE audit_log (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    actor TEXT NOT NULL,
    action TEXT NOT NULL,
    target TEXT,
    detail_json TEXT,
    created_at TEXT NOT NULL
);

-- Section 7 compatibility view of shelf slots.
CREATE VIEW shelf_slots AS
SELECT m.aruco_id, l.location_id, l.aisle_id, l.tier AS shelf_tier,
       COALESCE(m.map_x, m.plan_x) AS map_x, COALESCE(m.map_y, m.plan_y) AS map_y,
       json_extract(l.pose_json, '$.standoff_pose.x') AS standoff_x,
       json_extract(l.pose_json, '$.standoff_pose.y') AS standoff_y,
       json_extract(l.pose_json, '$.standoff_pose.yaw') AS standoff_yaw,
       m.source, m.approved
FROM storage_locations l JOIN shelf_markers m ON m.aruco_id = l.marker_id
WHERE l.location_type = 'SHELF_SLOT';
"""),
    ("analytics", """
CREATE TABLE runs (
    run_id TEXT PRIMARY KEY,
    store_id TEXT NOT NULL,
    config_sha256 TEXT NOT NULL,
    profile TEXT,
    clock_source TEXT NOT NULL,
    clock_epoch INTEGER NOT NULL DEFAULT 0,
    started_t REAL,
    started_at TEXT NOT NULL,
    ended_t REAL,
    ended_at TEXT,
    note TEXT
);

CREATE TABLE map_versions (
    map_version TEXT PRIMARY KEY,
    run_id TEXT NOT NULL REFERENCES runs(run_id),
    source TEXT NOT NULL,
    frame_id TEXT NOT NULL,
    resolution REAL NOT NULL,
    width INTEGER NOT NULL,
    height INTEGER NOT NULL,
    origin_x REAL NOT NULL,
    origin_y REAL NOT NULL,
    origin_yaw REAL NOT NULL,
    data BLOB,
    first_seen_t REAL,
    updated_t REAL
);

CREATE TABLE telemetry_events (
    event_id TEXT PRIMARY KEY,
    run_id TEXT NOT NULL,
    event_type TEXT NOT NULL,
    t REAL NOT NULL,
    created_at TEXT NOT NULL,
    robot_id TEXT,
    task_id TEXT,
    task_type TEXT,
    order_id INTEGER,
    sku_id TEXT,
    location_id TEXT,
    aisle_id TEXT,
    grasp_type TEXT,
    pick_id TEXT,
    attempt_id TEXT,
    attempt_no INTEGER,
    outcome TEXT,
    failure_reason TEXT,
    state TEXT,
    value REAL,
    map_version TEXT,
    payload_json TEXT
);
CREATE INDEX idx_events_run_type_t ON telemetry_events(run_id, event_type, t);
CREATE INDEX idx_events_robot ON telemetry_events(run_id, robot_id, t);
CREATE INDEX idx_events_sku ON telemetry_events(run_id, sku_id);

CREATE TABLE pose_samples (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    run_id TEXT NOT NULL,
    map_version TEXT,
    robot_id TEXT NOT NULL,
    t REAL NOT NULL,
    x REAL, y REAL, yaw REAL,
    valid INTEGER NOT NULL DEFAULT 1,
    state TEXT,
    UNIQUE (run_id, robot_id, t)
);
CREATE INDEX idx_pose_run_map ON pose_samples(run_id, map_version, robot_id, t);

CREATE TABLE recommendations (
    rec_id TEXT PRIMARY KEY,
    run_id TEXT,
    kind TEXT NOT NULL CHECK (kind IN ('SLOT_SWAP', 'GRASP_TOOL')),
    payload_json TEXT NOT NULL,
    status TEXT NOT NULL DEFAULT 'PROPOSED' CHECK (status IN ('PROPOSED', 'APPROVED', 'REJECTED', 'SUPERSEDED')),
    created_at TEXT NOT NULL,
    decided_by TEXT,
    decided_at TEXT,
    decision_note TEXT
);

-- Section 7 compatibility view of telemetry.
CREATE VIEW telemetry_logs AS
SELECT rowid AS id, robot_id, event_type, sku_id, grasp_type,
       CASE outcome WHEN 'SUCCESS' THEN 1 WHEN 'FAILURE' THEN 0 END AS success,
       json_extract(payload_json, '$.x') AS x, json_extract(payload_json, '$.y') AS y,
       created_at AS timestamp
FROM telemetry_events;
"""),
]


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def connect(path: str | Path, *, readonly: bool = False) -> sqlite3.Connection:
    """Open a connection with the pragmas every OpenAisle process relies on."""
    if readonly:
        conn = sqlite3.connect(f"file:{path}?mode=ro", uri=True, timeout=10.0, isolation_level=None,
                               check_same_thread=False)
    else:
        conn = sqlite3.connect(str(path), timeout=10.0, isolation_level=None, check_same_thread=False)
        conn.execute("PRAGMA journal_mode = WAL")
    conn.row_factory = sqlite3.Row
    conn.execute("PRAGMA foreign_keys = ON")
    conn.execute("PRAGMA busy_timeout = 10000")
    return conn


@contextmanager
def transaction(conn: sqlite3.Connection, *, immediate: bool = True):
    """BEGIN IMMEDIATE ... COMMIT; nested calls join the outer transaction."""
    if conn.in_transaction:
        yield conn
        return
    conn.execute("BEGIN IMMEDIATE" if immediate else "BEGIN")
    try:
        yield conn
    except BaseException:
        conn.execute("ROLLBACK")
        raise
    else:
        conn.execute("COMMIT")


def schema_version(conn: sqlite3.Connection) -> int:
    exists = conn.execute("SELECT 1 FROM sqlite_master WHERE name = 'schema_migrations'").fetchone()
    if not exists:
        return 0
    row = conn.execute("SELECT MAX(version) FROM schema_migrations").fetchone()
    return row[0] or 0


def migrate(conn: sqlite3.Connection) -> list[str]:
    """Apply pending migrations in order. Returns the names applied."""
    conn.execute("CREATE TABLE IF NOT EXISTS schema_migrations (version INTEGER PRIMARY KEY, name TEXT NOT NULL, "
                 "applied_at TEXT NOT NULL)")
    applied = []
    current = schema_version(conn)
    for version, (name, sql) in enumerate(MIGRATIONS, start=1):
        if version <= current:
            continue
        conn.execute("BEGIN IMMEDIATE")
        try:
            for statement in _statements(sql):
                conn.execute(statement)
            conn.execute("INSERT INTO schema_migrations VALUES (?, ?, ?)", (version, name, utc_now()))
            conn.execute("COMMIT")
        except BaseException:
            conn.execute("ROLLBACK")
            raise
        applied.append(name)
    return applied


def _statements(sql: str) -> list[str]:
    statements, current = [], []
    for line in sql.splitlines():
        if line.strip().startswith("--"):
            continue
        current.append(line)
        if line.rstrip().endswith(";"):
            statement = "\n".join(current).strip()
            if statement:
                statements.append(statement)
            current = []
    return statements


def dumps(value) -> str:
    return json.dumps(value, sort_keys=True, separators=(",", ":"))


def seed_store(conn: sqlite3.Connection, manifest: dict, seed: dict, *, run_dir: str | None = None,
               initial_mode: str = "IDLE") -> bool:
    """Load a generated store into an empty database.

    Returns False if the same configuration was already seeded. Raises if the
    database holds a different store or configuration: regenerating a layout
    never silently overwrites live inventory.
    """
    existing = conn.execute("SELECT store_id, config_sha256 FROM stores").fetchall()
    if existing:
        if len(existing) == 1 and existing[0]["config_sha256"] == manifest["config_sha256"]:
            return False
        raise RuntimeError(
            f"database already holds store {existing[0]['store_id']} with configuration "
            f"{existing[0]['config_sha256'][:12]}; create a new run database instead of reseeding")
    now = utc_now()
    with transaction(conn):
        conn.execute("INSERT INTO stores VALUES (?, ?, ?, ?, ?, ?)",
                     (manifest["store_id"], manifest["store_name"], manifest["profile"], manifest["config_sha256"],
                      run_dir, now))
        conn.execute("INSERT INTO system_state (id, store_id, operating_mode, mode_changed_at, mode_changed_by, "
                     "mode_reason) VALUES (1, ?, ?, ?, 'system', 'initial seed')",
                     (manifest["store_id"], initial_mode, now))
        for robot in manifest["robots"]:
            conn.execute("INSERT INTO robots (robot_id, store_id, namespace, home_station, crate_slots_json, "
                         "registered_at) VALUES (?, ?, ?, ?, ?, ?)",
                         (robot["id"], manifest["store_id"], robot["namespace"], robot["home_station"],
                          dumps({slot: None for slot in robot["tote_slots"]}), now))
        for aisle in manifest["aisles"]:
            conn.execute("INSERT INTO aisles VALUES (?, ?, ?, ?, ?, ?)",
                         (aisle["id"], aisle["kind"], int(aisle["single_lane"]), int(aisle["lockable"]),
                          dumps(aisle["polygon_m"]), dumps(aisle["staging"])))
        for marker in manifest["markers"]:
            x, y, z = marker["position_m"]
            conn.execute("INSERT INTO shelf_markers (aruco_id, kind, ref, plan_x, plan_y, plan_z, plan_yaw, updated_at) "
                         "VALUES (?, ?, ?, ?, ?, ?, ?, ?)",
                         (marker["id"], marker["kind"], marker["ref"], x, y, z, marker["normal_yaw"], now))
        for product in seed["products"]:
            conn.execute("INSERT INTO products (sku_id, name, category, price, grasp_type, grip_force, "
                         "compatible_tools_json, shape, size_json, mass_kg, fragile, color_json, updated_at) "
                         "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                         (product["sku_id"], product["name"], product["category"], product["price"],
                          product["grasp_type"], product["grip_force"], dumps(product["compatible_tools"]),
                          product["shape"], dumps(product["size_m"]), product["mass_kg"], int(product["fragile"]),
                          dumps(product["color"]), now))
        for location in seed["locations"]:
            pose = {key: location[key] for key in ("standoff_pose", "approach_pose", "position_m", "size_m")
                    if key in location}
            conn.execute(
                "INSERT INTO storage_locations (location_id, location_type, aisle_id, rack_id, face, bay, tier, "
                "station_id, robot_id, marker_id, standoff_node, approach_node, pose_json, capacity, enabled, "
                "reachable_tools_json, label) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)",
                (location["location_id"], location["location_type"], location.get("aisle_id"), location.get("rack_id"),
                 location.get("face"), location.get("bay"), location.get("tier"), location.get("station_id"),
                 location.get("robot_id"), location.get("marker_id"), location.get("standoff_node"),
                 location.get("approach_node"), dumps(pose), location.get("capacity", 0),
                 int(location.get("enabled", True)), dumps(location.get("reachable_tools", [])), location.get("label")))
            if location["location_type"] == "SHELF_SLOT" and location.get("permitted_sku"):
                conn.execute("INSERT INTO slot_policies VALUES (?, ?, ?, ?, ?, ?)",
                             (location["location_id"], location["permitted_sku"], location["reorder_point"],
                              location["target_qty"], location["placement_pattern"], now))
        for index, balance in enumerate(seed["balances"]):
            conn.execute("INSERT INTO inventory_balances (location_id, sku_id, lot, on_hand, updated_at) "
                         "VALUES (?, ?, ?, ?, ?)",
                         (balance["location_id"], balance["sku_id"], balance["lot"], balance["on_hand"], now))
            conn.execute("INSERT INTO inventory_movements (event_id, movement_type, source_location, "
                         "destination_location, sku_id, lot, quantity, actor, created_at, note) "
                         "VALUES (?, 'SEED', NULL, ?, ?, ?, ?, 'layout_generator', ?, ?)",
                         (f"seed-{manifest['config_sha256'][:12]}-{index}", balance["location_id"], balance["sku_id"],
                          balance["lot"], balance["on_hand"], now, "initial generated stock"))
    return True


def open_run_database(run_dir: str | Path, *, create: bool = False) -> sqlite3.Connection:
    """Open (and optionally create and seed) ``<run_dir>/openaisle.sqlite3``."""
    run_dir = Path(run_dir)
    path = run_dir / "openaisle.sqlite3"
    if not path.exists() and not create:
        raise FileNotFoundError(f"{path} does not exist; initialise it with "
                                f"`python -m openaisle_orchestrator init-db --run {run_dir}`")
    conn = connect(path)
    migrate(conn)
    if create:
        manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
        seed = json.loads((run_dir / "inventory_seed.json").read_text(encoding="utf-8"))
        initial_mode = "IDLE"
        if (run_dir / "resolved.yaml").exists():
            import yaml

            resolved = yaml.safe_load((run_dir / "resolved.yaml").read_text(encoding="utf-8"))
            initial_mode = resolved.get("fleet", {}).get("initial_mode", "IDLE")
        seed_store(conn, manifest, seed, run_dir=str(run_dir), initial_mode=initial_mode)
    return conn


def audit(conn: sqlite3.Connection, actor: str, action: str, target: str | None = None, detail=None) -> None:
    conn.execute("INSERT INTO audit_log (actor, action, target, detail_json, created_at) VALUES (?, ?, ?, ?, ?)",
                 (actor, action, target, dumps(detail) if detail is not None else None, utc_now()))


def raise_alert(conn: sqlite3.Connection, severity: str, category: str, message: str, *, robot_id=None,
                task_id=None, order_id=None, dedupe_key=None, t=None) -> int | None:
    """Insert an alert unless an unacknowledged one with the same dedupe key exists."""
    if dedupe_key:
        row = conn.execute("SELECT alert_id FROM alerts WHERE dedupe_key = ? AND acknowledged = 0",
                           (dedupe_key,)).fetchone()
        if row:
            return None
    cursor = conn.execute(
        "INSERT INTO alerts (severity, category, message, robot_id, task_id, order_id, dedupe_key, t, created_at) "
        "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)",
        (severity, category, message, robot_id, task_id, order_id, dedupe_key, t, utc_now()))
    return cursor.lastrowid
