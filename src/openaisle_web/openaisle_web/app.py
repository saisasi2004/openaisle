"""OpenAisle FastAPI backend: storefront, operations dashboard, AisleBuilder and analytics.

Run with ``python -m openaisle_web --run generated/small``. Interactive API
schemas are served at ``/docs``. Administrative endpoints require
``Authorization: Bearer <token>``; the token comes from the environment
variable named by ``web.admin_token_env`` or is generated at start-up and
written to ``<run>/admin_token`` (mode 0600). ``X-Operator`` names the person
acting, for the audit log.
"""

from __future__ import annotations

import asyncio
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import secrets
import shutil
from typing import Literal

from fastapi import Depends, FastAPI, Header, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.concurrency import run_in_threadpool
from fastapi.responses import FileResponse, JSONResponse, PlainTextResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field
import yaml

from openaisle_analytics import export as analytics_export
from openaisle_analytics import heatmap as analytics_heatmap
from openaisle_analytics import metrics as analytics_metrics
from openaisle_analytics import recommendations as analytics_recommendations
from openaisle_layout.config import ConfigError, deep_merge, profile_names, read_mapping, resolve, validate
from openaisle_layout.layout_validation import validate_layout
from openaisle_layout.store_layout_generator import build_manifest
from openaisle_orchestrator.aisle_locks import AisleLockManager
from openaisle_orchestrator.database import OPERATING_MODES, audit, transaction, utc_now
from openaisle_orchestrator.events import new_id
from openaisle_orchestrator.inventory_manager import InventoryError
from openaisle_orchestrator.order_manager import OrderError
from openaisle_orchestrator.task_engine import issue_command, set_mode

from .cameras import CameraHub
from .database import RunContext, Session

STATIC = Path(__file__).resolve().parent / "static"
VERSION = "0.2.0"


# ---------------------------------------------------------------- request models
class OrderLine(BaseModel):
    sku_id: str
    quantity: int = Field(gt=0)


class OrderRequest(BaseModel):
    customer_name: str = Field(min_length=1, max_length=80)
    items: list[OrderLine]


class CodeRequest(BaseModel):
    code: str


class ModeRequest(BaseModel):
    mode: Literal["IDLE", "EXPLORE_MAPPING", "FULFILLMENT_ACTIVE", "NIGHT_SHIFT", "EMERGENCY_STOP"]
    reason: str = ""


class NoteRequest(BaseModel):
    note: str = Field(min_length=1)


class OverrideRequest(BaseModel):
    robot_id: str
    note: str = Field(min_length=1)


class ReceiptRequest(BaseModel):
    sku_id: str
    quantity: int = Field(gt=0, le=10000)
    lot: str = Field(min_length=1, max_length=64)
    expiry: str | None = None
    destination: str
    note: str | None = None
    receipt_id: str | None = None


class TransferRequest(BaseModel):
    sku_id: str
    quantity: int = Field(gt=0)
    source: str
    destination: str
    note: str = Field(min_length=1)
    request_id: str | None = None


class RefillRequest(BaseModel):
    destination: str
    priority: Literal["MANUAL", "PRIORITY"] = "MANUAL"
    request_key: str | None = None


class ResolveRequest(BaseModel):
    resolution: Literal["ADJUST", "NO_CHANGE", "DISMISS"]
    counted_qty: int | None = Field(default=None, ge=0)
    note: str = ""


class ProductPatch(BaseModel):
    grasp_type: Literal["MECHANICAL_GRIP", "PNEUMATIC_SUCTION"] | None = None
    grip_force: Literal["LOW", "MEDIUM", "HIGH"] | None = None
    price: float | None = Field(default=None, ge=0)
    active: bool | None = None


class RobotRequest(BaseModel):
    robot_id: str


class AuditRequest(BaseModel):
    robot_id: str | None = None
    locations: list[str] | None = None


class DecisionRequest(BaseModel):
    approve: bool
    note: str = ""


class ConfigRequest(BaseModel):
    yaml_text: str = Field(max_length=500_000)
    profile: str | None = "small"
    target: str = "base"


# ------------------------------------------------------------------ helpers
def _age_s(iso: str | None) -> float | None:
    if not iso:
        return None
    try:
        then = datetime.fromisoformat(iso)
    except ValueError:
        return None
    return round((datetime.now(timezone.utc) - then).total_seconds(), 2)


def _rows(cursor) -> list[dict]:
    return [dict(row) for row in cursor]


def _page(limit: int, offset: int) -> tuple[int, int]:
    return max(1, min(limit, 500)), max(0, offset)


def _filters(run_id, t_from, t_to, robot_id, sku_id, aisle_id, grasp_type, task_type) -> analytics_metrics.Filters:
    return analytics_metrics.Filters(run_id=run_id, t_from=t_from, t_to=t_to, robot_id=robot_id, sku_id=sku_id,
                                     aisle_id=aisle_id, grasp_type=grasp_type, task_type=task_type)


def create_app(run_dir: Path, config_path: Path, *, admin_token: str) -> FastAPI:
    context = RunContext(run_dir, config_path)
    analytics_cfg = context.resolved["analytics"]
    max_speed = context.hardware["base"]["max_linear_mps"] * 1.5
    heartbeat_timeout = context.resolved["fleet"]["heartbeat_timeout_s"]
    fleet_kwargs = {"max_pose_gap_s": analytics_cfg["max_pose_gap_s"], "max_speed_mps": max_speed}
    app = FastAPI(title="OpenAisle", version=VERSION,
                  description="Dark-store fleet API. Administrative routes need a bearer token.")
    app.state.context = context
    cameras = CameraHub([robot["id"] for robot in context.manifest["robots"]])
    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    def session():
        with context.session() as s:
            try:
                yield s
            finally:
                s.close()

    def operator(authorization: str | None = Header(default=None),
                 x_operator: str | None = Header(default=None)) -> str:
        if not authorization or not authorization.startswith("Bearer ") or \
                not secrets.compare_digest(authorization[7:], admin_token):
            raise HTTPException(status_code=401, detail="administrative routes need a valid bearer token")
        name = (x_operator or "operator").strip()[:40] or "operator"
        return f"operator:{name}"

    def error(status: int, code: str, message: str, details=None) -> JSONResponse:
        return JSONResponse(status_code=status, content={"error": code, "message": message, "details": details or {}})

    @app.exception_handler(OrderError)
    async def _order_error(_: Request, exc: OrderError):
        return error(409 if "stock" in str(exc) else 400, "order_rejected", str(exc), exc.details)

    @app.exception_handler(InventoryError)
    async def _inventory_error(_: Request, exc: InventoryError):
        return error(409, "inventory_conflict", str(exc))

    @app.exception_handler(ConfigError)
    async def _config_error(_: Request, exc: ConfigError):
        return error(422, "invalid_configuration", "configuration is invalid", {"errors": exc.errors})

    @app.exception_handler(analytics_heatmap.HeatmapError)
    async def _heatmap_error(_: Request, exc: analytics_heatmap.HeatmapError):
        return error(404, "heatmap_unavailable", str(exc))

    @app.exception_handler(ValueError)
    async def _value_error(_: Request, exc: ValueError):
        return error(400, "invalid_request", str(exc))

    @app.exception_handler(KeyError)
    async def _key_error(_: Request, exc: KeyError):
        return error(404, "not_found", f"unknown {exc.args[0] if exc.args else 'resource'}")

    # ---------------------------------------------------------------- pages
    @app.get("/", include_in_schema=False)
    def index():
        return FileResponse(STATIC / "index.html")

    @app.get("/admin", include_in_schema=False)
    def admin_page():
        return FileResponse(STATIC / "admin.html")

    # --------------------------------------------------------------- public
    def _health(s: Session) -> dict:
        state = s.conn.execute("SELECT * FROM system_state WHERE id = 1").fetchone()
        age = _age_s(state["orchestrator_heartbeat_at"])
        return {"status": "ok", "version": VERSION, "store": context.manifest["store_name"],
                "profile": context.manifest["profile"], "mode": state["operating_mode"],
                "orchestrator": {"connected": age is not None and age < 5.0, "heartbeat_age_s": age,
                                 "clock_t": state["clock_t"], "clock_source": state["clock_source"]},
                "run_id": state["current_run_id"], "map_version": state["map_version"]}

    @app.get("/api/health")
    def health(s: Session = Depends(session)):
        return _health(s)

    @app.get("/api/products")
    def products(s: Session = Depends(session)):
        """Catalogue with sellable shelf stock only (reserve stock is never offered)."""
        sellable = s.inventory.sellable()
        rows = s.conn.execute("SELECT sku_id, name, category, price, shape, size_json, color_json, fragile "
                              "FROM products WHERE active = 1 ORDER BY category, name").fetchall()
        return [{**{k: row[k] for k in ("sku_id", "name", "category", "price", "shape")},
                 "size_m": json.loads(row["size_json"]), "color": json.loads(row["color_json"]),
                 "fragile": bool(row["fragile"]), "available": sellable.get(row["sku_id"], 0)} for row in rows]

    @app.post("/api/orders", status_code=201)
    def create_order(request: OrderRequest, s: Session = Depends(session)):
        result = s.orders.create_order(request.customer_name, [line.model_dump() for line in request.items])
        return {**result, "track_url": f"/?order={result['order_id']}&code={result['access_code']}"}

    @app.get("/api/orders/{order_id}")
    def order_status(order_id: int, code: str = Query(...), s: Session = Depends(session)):
        return s.orders.get(order_id, access_code=code)

    @app.post("/api/orders/{order_id}/cancel")
    def cancel_order(order_id: int, request: CodeRequest, s: Session = Depends(session)):
        s.orders.cancel(order_id, actor="customer", access_code=request.code, t=s.clock_t())
        return s.orders.get(order_id, access_code=request.code)

    @app.post("/api/orders/{order_id}/pickup")
    def pickup(order_id: int, request: CodeRequest, s: Session = Depends(session)):
        return s.orders.confirm_pickup(order_id, request.code, actor="customer", t=s.clock_t())

    # ---------------------------------------------------------------- fleet
    def _fleet(s: Session) -> dict:
        robots = []
        for row in s.conn.execute("SELECT * FROM robots ORDER BY robot_id"):
            robot = dict(row)
            robot["heartbeat_age_s"] = _age_s(row["last_heartbeat_at"])
            # Without a recent heartbeat the stored status is history, not live state.
            robot["stale"] = robot["heartbeat_age_s"] is None or robot["heartbeat_age_s"] > heartbeat_timeout
            robot["battery_label"] = ("simulated estimate" if row["battery_source"] not in (None, "BMS")
                                      else ("battery management system" if row["battery_source"] else "not reported"))
            robot["crate_slots"] = json.loads(row["crate_slots_json"] or "{}")
            robots.append(robot)
        return {"health": _health(s), "robots": robots,
                "aisles": AisleLockManager(s.conn).snapshot(),
                "open_alerts": s.conn.execute("SELECT COUNT(*) FROM alerts WHERE acknowledged = 0").fetchone()[0]}

    @app.get("/api/fleet")
    def fleet(_: str = Depends(operator), s: Session = Depends(session)):
        return _fleet(s)

    @app.get("/api/mode")
    def get_mode(_: str = Depends(operator), s: Session = Depends(session)):
        return dict(s.conn.execute("SELECT operating_mode, mode_changed_at, mode_changed_by, mode_reason "
                                   "FROM system_state WHERE id = 1").fetchone())

    @app.post("/api/mode")
    def post_mode(request: ModeRequest, actor: str = Depends(operator), s: Session = Depends(session)):
        return set_mode(s.conn, request.mode, actor=actor, reason=request.reason)

    @app.post("/api/estop")
    def estop(actor: str = Depends(operator), s: Session = Depends(session)):
        result = set_mode(s.conn, "EMERGENCY_STOP", actor=actor, reason="dashboard emergency stop")
        result["warning"] = ("Software stop only. It is not a safety-rated emergency stop; physical equipment needs a "
                             "hardware e-stop circuit.")
        return result

    @app.get("/api/aisles")
    def aisles(_: str = Depends(operator), s: Session = Depends(session)):
        return AisleLockManager(s.conn).snapshot()

    @app.post("/api/aisles/{aisle_id}/clearance")
    def aisle_clearance(aisle_id: str, request: NoteRequest, actor: str = Depends(operator),
                        s: Session = Depends(session)):
        cleared = AisleLockManager(s.conn).operator_clear(aisle_id, actor, request.note, s.clock_t())
        return {"aisle_id": aisle_id, "cleared": cleared}

    @app.post("/api/aisles/{aisle_id}/override")
    def aisle_override(aisle_id: str, request: OverrideRequest, actor: str = Depends(operator),
                       s: Session = Depends(session)):
        manager = AisleLockManager(s.conn, lease_s=context.resolved["store"]["aisles"]["lease_s"])
        result = manager.override(aisle_id, request.robot_id, actor, request.note, s.clock_t() or 0.0)
        return {"aisle_id": aisle_id, "granted": result["granted"], "robot_id": request.robot_id}

    @app.get("/api/layout")
    def layout(_: str = Depends(operator)):
        keep = ("store_name", "profile", "dimensions_m", "rack_geometry", "counts", "racks", "aisles", "cross_aisles",
                "stations", "robots", "aruco", "frames")
        manifest = {key: context.manifest[key] for key in keep}
        manifest["cubbies"] = [{key: cubby[key] for key in ("id", "rack_id", "face", "bay", "tier", "aisle_id",
                                                             "face_x_m", "center_y_m", "reachable", "marker_id")}
                               for cubby in context.manifest["cubbies"]]
        return manifest

    @app.get("/api/map")
    def occupancy(map_version: str | None = None, run_id: str | None = None, _: str = Depends(operator),
                  s: Session = Depends(session)):
        run = run_id or s.conn.execute("SELECT current_run_id FROM system_state WHERE id = 1").fetchone()[0]
        row = analytics_heatmap.map_row(s.conn, run, map_version) if run else None
        if row is None:
            raise analytics_heatmap.HeatmapError("no occupancy grid has been recorded for this run; the dashboard "
                                                 "shows the configured plan only")
        return analytics_heatmap.map_payload(row)

    # --------------------------------------------------------------- orders
    @app.get("/api/admin/cameras")
    def admin_cameras(_: str = Depends(operator)):
        return cameras.status()

    @app.get("/api/admin/cameras/{robot_id}/{feed}.jpg")
    def admin_camera_frame(robot_id: str, feed: str, _: str = Depends(operator)):
        frame = cameras.jpeg(robot_id, feed)
        if frame is None:
            return error(404, "no_frame", f"no frame from {robot_id}/{feed} yet")
        data, age = frame
        return Response(data, media_type="image/jpeg",
                        headers={"Cache-Control": "no-store", "X-Frame-Age": f"{age:.2f}"})

    @app.get("/api/admin/orders")
    def admin_orders(status: str | None = None, limit: int = 100, offset: int = 0, _: str = Depends(operator),
                     s: Session = Depends(session)):
        limit, offset = _page(limit, offset)
        query = ("SELECT order_id, customer_name, status, partial, assigned_robot_id, assigned_crate_slot, "
                 "dispatch_bay, created_at, failure_reason, pickup_code FROM orders")
        args: list = []
        if status:
            query += " WHERE status = ?"
            args.append(status)
        rows = _rows(s.conn.execute(query + " ORDER BY order_id DESC LIMIT ? OFFSET ?", (*args, limit, offset)))
        for row in rows:
            row["items"] = _rows(s.conn.execute("SELECT sku_id, quantity, picked_qty, item_status FROM order_items "
                                                "WHERE order_id = ?", (row["order_id"],)))
        return {"orders": rows, "limit": limit, "offset": offset}

    @app.post("/api/admin/orders/{order_id}/unload")
    def unload(order_id: int, actor: str = Depends(operator), s: Session = Depends(session)):
        return {"order_id": order_id, "dispatch_bay": s.orders.unload_to_bay(order_id, actor=actor, t=s.clock_t())}

    @app.post("/api/admin/orders/{order_id}/cancel")
    def admin_cancel(order_id: int, actor: str = Depends(operator), s: Session = Depends(session)):
        s.orders.cancel(order_id, actor=actor, t=s.clock_t())
        return {"order_id": order_id, "status": "CANCELLED"}

    # ---------------------------------------------------------------- tasks
    @app.get("/api/tasks")
    def tasks(state: str | None = None, limit: int = 100, offset: int = 0, _: str = Depends(operator),
              s: Session = Depends(session)):
        limit, offset = _page(limit, offset)
        query = "SELECT task_id, task_type, robot_id, state, priority, step_index, plan_json, created_at, " \
                "failure_reason FROM tasks"
        args: list = []
        if state:
            query += " WHERE state = ?"
            args.append(state)
        rows = _rows(s.conn.execute(query + " ORDER BY created_at DESC LIMIT ? OFFSET ?", (*args, limit, offset)))
        for row in rows:
            plan = json.loads(row.pop("plan_json"))
            steps = plan.get("steps", [])
            row["steps_total"] = len(steps)
            row["current_step"] = steps[row["step_index"]] if row["step_index"] < len(steps) else None
        return {"tasks": rows, "limit": limit, "offset": offset}

    for name in ("abort", "resume", "release-handover"):
        command = {"abort": "abort_task", "resume": "resume_task", "release-handover": "release_handover"}[name]

        def handler(task_id: str, actor: str = Depends(operator), s: Session = Depends(session), _command=command):
            command_id = issue_command(s.conn, _command, {"task_id": task_id}, actor=actor)
            return {"command_id": command_id, "status": "queued for the orchestrator"}

        app.post(f"/api/tasks/{{task_id}}/{name}")(handler)

    @app.post("/api/mapping/start")
    def start_mapping(request: RobotRequest, actor: str = Depends(operator), s: Session = Depends(session)):
        mode = s.conn.execute("SELECT operating_mode FROM system_state WHERE id = 1").fetchone()[0]
        if mode != "EXPLORE_MAPPING":
            raise ValueError("switch the operating mode to EXPLORE_MAPPING before starting exploration")
        return {"command_id": issue_command(s.conn, "start_mapping", {"robot_id": request.robot_id}, actor=actor)}

    @app.post("/api/audits")
    def request_audit(request: AuditRequest, actor: str = Depends(operator), s: Session = Depends(session)):
        return {"command_id": issue_command(s.conn, "request_audit", request.model_dump(exclude_none=True), actor=actor)}

    @app.post("/api/robots/{robot_id}/dock")
    def dock(robot_id: str, actor: str = Depends(operator), s: Session = Depends(session)):
        return {"command_id": issue_command(s.conn, "dock_robot", {"robot_id": robot_id}, actor=actor)}

    @app.get("/api/commands")
    def commands(limit: int = 50, _: str = Depends(operator), s: Session = Depends(session)):
        return _rows(s.conn.execute("SELECT * FROM commands ORDER BY command_id DESC LIMIT ?", (_page(limit, 0)[0],)))

    # ------------------------------------------------------ shelves/products
    @app.get("/api/shelves")
    def shelves(_: str = Depends(operator), s: Session = Depends(session)):
        return _rows(s.conn.execute(
            "SELECT m.*, l.location_id, l.aisle_id, l.rack_id, l.face, l.bay, l.tier, l.enabled, l.reachable_tools_json "
            "FROM shelf_markers m LEFT JOIN storage_locations l ON l.marker_id = m.aruco_id AND "
            "l.location_type = 'SHELF_SLOT' ORDER BY m.aruco_id, l.location_id"))

    @app.post("/api/shelves/{aruco_id}/approve")
    def approve_marker(aruco_id: int, actor: str = Depends(operator), s: Session = Depends(session)):
        with transaction(s.conn):
            row = s.conn.execute("SELECT * FROM shelf_markers WHERE aruco_id = ?", (aruco_id,)).fetchone()
            if row is None:
                raise KeyError("marker")
            if row["source"] != "OBSERVED":
                raise ValueError("only markers observed during mapping can be approved")
            s.conn.execute("UPDATE shelf_markers SET approved = 1, approved_by = ?, approved_at = ? WHERE aruco_id = ?",
                           (actor, utc_now(), aruco_id))
            audit(s.conn, actor, "approve_marker", str(aruco_id))
        return {"aruco_id": aruco_id, "approved": True}

    @app.get("/api/admin/products")
    def admin_products(_: str = Depends(operator), s: Session = Depends(session)):
        sellable = s.inventory.sellable()
        rows = _rows(s.conn.execute("SELECT * FROM products ORDER BY sku_id"))
        for row in rows:
            row["compatible_tools"] = json.loads(row.pop("compatible_tools_json"))
            row["size_m"] = json.loads(row.pop("size_json"))
            row["color"] = json.loads(row.pop("color_json"))
            row["sellable"] = sellable.get(row["sku_id"], 0)
        return rows

    @app.patch("/api/admin/products/{sku_id}")
    def patch_product(sku_id: str, patch: ProductPatch, actor: str = Depends(operator), s: Session = Depends(session)):
        with transaction(s.conn):
            row = s.conn.execute("SELECT * FROM products WHERE sku_id = ?", (sku_id,)).fetchone()
            if row is None:
                raise KeyError("product")
            changes = patch.model_dump(exclude_none=True)
            if "grasp_type" in changes and changes["grasp_type"] not in json.loads(row["compatible_tools_json"]):
                raise ValueError(f"{changes['grasp_type']} is not physically compatible with {sku_id}")
            if "active" in changes:
                changes["active"] = int(changes["active"])
            if changes:
                changes["updated_at"] = utc_now()
                s.conn.execute(f"UPDATE products SET {', '.join(f'{k} = ?' for k in changes)} WHERE sku_id = ?",
                               (*changes.values(), sku_id))
                audit(s.conn, actor, "update_product", sku_id, changes)
        return {"sku_id": sku_id, "updated": list(changes)}

    @app.get("/api/alerts")
    def alerts(open_only: bool = True, limit: int = 100, _: str = Depends(operator), s: Session = Depends(session)):
        query = "SELECT * FROM alerts" + (" WHERE acknowledged = 0" if open_only else "")
        return _rows(s.conn.execute(query + " ORDER BY alert_id DESC LIMIT ?", (_page(limit, 0)[0],)))

    @app.post("/api/alerts/{alert_id}/ack")
    def ack(alert_id: int, actor: str = Depends(operator), s: Session = Depends(session)):
        s.conn.execute("UPDATE alerts SET acknowledged = 1, acknowledged_by = ?, acknowledged_at = ? WHERE alert_id = ?",
                       (actor, utc_now(), alert_id))
        return {"alert_id": alert_id, "acknowledged": True}

    # ------------------------------------------------------------- inventory
    @app.post("/api/receipts", status_code=201)
    def receipt(request: ReceiptRequest, actor: str = Depends(operator), s: Session = Depends(session)):
        receipt_id = request.receipt_id or new_id("rcpt")
        return s.inventory.receive(receipt_id=receipt_id, sku_id=request.sku_id, quantity=request.quantity,
                                   lot=request.lot, destination=request.destination, received_by=actor,
                                   expiry=request.expiry, note=request.note, t=s.clock_t())

    @app.post("/api/inventory/transfer")
    def transfer(request: TransferRequest, actor: str = Depends(operator), s: Session = Depends(session)):
        allowed = {"RECEIVING", "RESERVE_BIN", "REPLENISHMENT_BIN", "QUARANTINE_BIN", "DISPATCH_BAY",
                   "TOTE_COMPARTMENT"}
        for location in (request.source, request.destination):
            if s.inventory.location(location)["location_type"] not in allowed:
                raise ValueError("manual transfers cover receiving, reserve, replenishment, quarantine, dispatch "
                                 "and tote locations; shelf stock changes go through audits or reconciliation")
        legs = s.inventory.move(event_id=request.request_id or new_id("xfer"), movement_type="TRANSFER",
                                sku_id=request.sku_id, quantity=request.quantity, source=request.source,
                                destination=request.destination, actor=actor, t=s.clock_t(), note=request.note)
        return {"legs": legs}

    @app.get("/api/inventory")
    def inventory(_: str = Depends(operator), s: Session = Depends(session)):
        rows = _rows(s.conn.execute(
            "SELECT l.location_id, l.location_type, l.aisle_id, l.rack_id, l.face, l.bay, l.tier, l.station_id, "
            "l.robot_id, l.capacity, l.enabled, p.sku_id AS permitted_sku, p.reorder_point, p.target_qty, "
            "COALESCE(SUM(b.on_hand), 0) AS on_hand, COALESCE(SUM(b.reserved), 0) AS reserved, "
            "COALESCE(SUM(b.inbound), 0) AS inbound, GROUP_CONCAT(DISTINCT b.sku_id) AS skus "
            "FROM storage_locations l LEFT JOIN slot_policies p ON p.location_id = l.location_id "
            "LEFT JOIN inventory_balances b ON b.location_id = l.location_id GROUP BY l.location_id "
            "ORDER BY l.location_type, l.location_id"))
        for row in rows:
            row["low"] = bool(row["permitted_sku"] and row["enabled"]
                              and row["on_hand"] - row["reserved"] <= row["reorder_point"])
        return {"locations": rows, "sellable": s.inventory.sellable(), "totals": s.inventory.totals_by_type(),
                "conservation": s.inventory.conservation_report()}

    @app.get("/api/inventory/movements")
    def movements(limit: int = 100, offset: int = 0, sku_id: str | None = None, location_id: str | None = None,
                  _: str = Depends(operator), s: Session = Depends(session)):
        limit, offset = _page(limit, offset)
        return {"movements": s.inventory.history(limit=limit, offset=offset, sku_id=sku_id, location_id=location_id),
                "limit": limit, "offset": offset}

    @app.get("/api/replenishment/tasks")
    def replenishment_tasks(state: str | None = None, limit: int = 100, offset: int = 0, _: str = Depends(operator),
                            s: Session = Depends(session)):
        limit, offset = _page(limit, offset)
        query = "SELECT * FROM replenishment_tasks"
        args: list = []
        if state:
            query += " WHERE state = ?"
            args.append(state)
        return {"tasks": _rows(s.conn.execute(query + " ORDER BY created_at DESC LIMIT ? OFFSET ?",
                                              (*args, limit, offset))), "limit": limit, "offset": offset}

    @app.post("/api/replenishment/tasks")
    def refill(request: RefillRequest, actor: str = Depends(operator), s: Session = Depends(session)):
        result = s.replenishment.create(request.destination, trigger=request.priority, t=s.clock_t(),
                                        requested_by=actor, request_key=request.request_key)
        if result.get("created"):
            audit(s.conn, actor, "manual_refill", request.destination, {"task_id": result["task_id"]})
        return JSONResponse(status_code=201 if result.get("created") else 200, content=result)

    @app.get("/api/replenishment/plan/{location_id}")
    def refill_plan(location_id: str, _: str = Depends(operator), s: Session = Depends(session)):
        return s.replenishment.plan(location_id)

    @app.post("/api/replenishment/tasks/{task_id}/cancel")
    def cancel_refill(task_id: str, actor: str = Depends(operator), s: Session = Depends(session)):
        s.replenishment.cancel(task_id, actor=actor, t=s.clock_t())
        return {"task_id": task_id, "state": "CANCELLED"}

    @app.get("/api/reconciliation")
    def reconciliation(state: str = "OPEN", _: str = Depends(operator), s: Session = Depends(session)):
        return _rows(s.conn.execute("SELECT * FROM reconciliation_items WHERE state = ? ORDER BY created_at DESC",
                                    (state,)))

    @app.post("/api/reconciliation/{rec_id}/resolve")
    def resolve_item(rec_id: str, request: ResolveRequest, actor: str = Depends(operator), s: Session = Depends(session)):
        return s.reconciliation.resolve(rec_id, actor=actor, resolution=request.resolution,
                                        counted_qty=request.counted_qty, note=request.note, t=s.clock_t())

    # ----------------------------------------------------------- AisleBuilder
    def _preview(data: dict, hardware: dict, profile: str) -> dict:
        try:
            config = validate(data, hardware, profile=profile)
            manifest = build_manifest(config)
            warnings = manifest["warnings"] + validate_layout(manifest, config.hardware)
        except ConfigError as exc:
            return {"valid": False, "errors": exc.errors}
        return {"valid": True, "errors": [], "warnings": warnings, "config_sha256": config.sha256,
                "counts": manifest["counts"], "dimensions_m": manifest["dimensions_m"],
                "preview": {"racks": [r["rect"] for r in manifest["racks"]],
                            "aisles": [{"id": a["id"], "rect": a["rect"], "lockable": a["lockable"]}
                                       for a in manifest["aisles"]],
                            "stations": [{"id": st["id"], "kind": st["kind"], "rect": st["rect"]}
                                         for st in manifest["stations"]],
                            "robots": [r["spawn_pose"] for r in manifest["robots"]]}}

    @app.get("/api/config")
    def get_config(profile: str = "small", _: str = Depends(operator)):
        base_text = context.config_path.read_text(encoding="utf-8")
        profile_path = context.config_path.parent / "profiles" / f"{profile}.yaml"
        data, hardware = resolve(context.config_path, profile)
        return {"config_path": str(context.config_path), "profiles": profile_names(context.config_path),
                "profile": profile, "base_yaml": base_text, "base_data": read_mapping(context.config_path),
                "profile_yaml": profile_path.read_text(encoding="utf-8") if profile_path.exists() else "{}\n",
                "profile_data": read_mapping(profile_path) if profile_path.exists() else {},
                "resolved": data, "preview": _preview(data, hardware, profile),
                "active_run": {"run_dir": str(context.run_dir), "profile": context.manifest["profile"],
                               "config_sha256": context.manifest["config_sha256"]}}

    def _parse(request: ConfigRequest) -> tuple[dict, dict, str, dict]:
        try:
            edited = yaml.safe_load(request.yaml_text) or {}
        except yaml.YAMLError as exc:
            raise ConfigError([f"YAML syntax error: {exc}"]) from exc
        if not isinstance(edited, dict):
            raise ConfigError(["the document must be a YAML mapping"])
        base = read_mapping(context.config_path)
        profile = request.profile or "small"
        if request.target == "base":
            data = edited
            profile_path = context.config_path.parent / "profiles" / f"{profile}.yaml"
            if profile_path.exists():
                data = deep_merge(edited, read_mapping(profile_path))
        else:
            data = deep_merge(base, edited)
            profile = request.target
        hardware_name = (data.get("fleet") or {}).get("hardware_profile", "")
        hardware = read_mapping(context.config_path.parent / "robots" / f"{hardware_name}.yaml")
        return data, hardware, profile, edited

    @app.post("/api/config/validate")
    def validate_config(request: ConfigRequest, _: str = Depends(operator)):
        try:
            data, hardware, profile, edited = _parse(request)
        except ConfigError as exc:
            return {"valid": False, "errors": exc.errors}
        return {**_preview(data, hardware, profile), "parsed": edited, "resolved": data}

    @app.put("/api/config")
    def save_config(request: ConfigRequest, actor: str = Depends(operator), s: Session = Depends(session)):
        if request.target != "base" and not request.target.replace("-", "").replace("_", "").isalnum():
            raise ValueError("target must be 'base' or a profile name")
        data, hardware, profile, _edited = _parse(request)
        result = _preview(data, hardware, profile)
        if not result["valid"]:
            raise ConfigError(result["errors"])
        path = context.config_path if request.target == "base" else \
            context.config_path.parent / "profiles" / f"{request.target}.yaml"
        history = context.config_path.parent / ".history"
        history.mkdir(exist_ok=True)
        if path.exists():
            stamp = utc_now().replace(":", "").replace("-", "")[:15]
            shutil.copy2(path, history / f"{path.stem}.{stamp}.yaml")
        path.write_text(request.yaml_text, encoding="utf-8")
        audit(s.conn, actor, "save_config", str(path), {"sha256": hashlib.sha256(request.yaml_text.encode()).hexdigest()})
        return {"saved": str(path), "counts": result["counts"], "warnings": result["warnings"],
                "note": "Saved to the configuration file only. The running world, fleet and database are unchanged; "
                        "generate a new run and relaunch to apply geometry or fleet-size changes."}

    @app.get("/api/config/export")
    def export_config(profile: str = "small", _: str = Depends(operator)):
        data, _hardware = resolve(context.config_path, profile)
        return PlainTextResponse(yaml.safe_dump(data, sort_keys=False), media_type="application/x-yaml",
                                 headers={"Content-Disposition": f'attachment; filename="openaisle-{profile}.yaml"'})

    # ------------------------------------------------------------- analytics
    def analytics_filters(run_id: str | None = None, t_from: float | None = None, t_to: float | None = None,
                          robot_id: str | None = None, sku_id: str | None = None, aisle_id: str | None = None,
                          grasp_type: str | None = None, task_type: str | None = None):
        return _filters(run_id, t_from, t_to, robot_id, sku_id, aisle_id, grasp_type, task_type)

    def _envelope(s: Session, f: analytics_metrics.Filters, data) -> dict:
        f.resolve(s.conn)
        last = s.conn.execute("SELECT MAX(created_at) FROM telemetry_events WHERE run_id = ?", (f.run_id,)).fetchone()[0]
        return {"filters": f.as_dict(), "active_filters": f.applied, "generated_at": utc_now(),
                "data_freshness": {"last_event_at": last, "age_s": _age_s(last)},
                "orchestrator_connected": _health(s)["orchestrator"]["connected"], "data": data}

    @app.get("/api/analytics/runs")
    def runs(_: str = Depends(operator), s: Session = Depends(session)):
        return _rows(s.conn.execute("SELECT r.*, (SELECT COUNT(*) FROM map_versions m WHERE m.run_id = r.run_id) "
                                    "AS map_versions FROM runs r ORDER BY started_at DESC"))

    @app.get("/api/analytics/maps")
    def maps(run_id: str | None = None, _: str = Depends(operator), s: Session = Depends(session)):
        run = run_id or s.conn.execute("SELECT current_run_id FROM system_state WHERE id = 1").fetchone()[0]
        return _rows(s.conn.execute("SELECT map_version, run_id, source, frame_id, resolution, width, height, origin_x, "
                                    "origin_y, origin_yaw, first_seen_t, updated_t FROM map_versions WHERE run_id = ? "
                                    "ORDER BY first_seen_t", (run,)))

    @app.get("/api/analytics/summary")
    def a_summary(f=Depends(analytics_filters), _: str = Depends(operator), s: Session = Depends(session)):
        f.resolve(s.conn)
        return _envelope(s, f, analytics_metrics.summary(s.conn, f, **fleet_kwargs))

    @app.get("/api/analytics/fulfillment")
    def a_fulfillment(bucket_s: float = Query(3600.0, gt=0), f=Depends(analytics_filters),
                      _: str = Depends(operator), s: Session = Depends(session)):
        f.resolve(s.conn)
        return _envelope(s, f, {**analytics_metrics.fulfillment(s.conn, f),
                                "throughput": analytics_metrics.throughput(s.conn, f, bucket_s)})

    @app.get("/api/analytics/grasp-success")
    def a_grasp(f=Depends(analytics_filters), _: str = Depends(operator), s: Session = Depends(session)):
        f.resolve(s.conn)
        return _envelope(s, f, analytics_metrics.grasp_success(s.conn, f))

    @app.get("/api/analytics/fleet")
    def a_fleet(f=Depends(analytics_filters), _: str = Depends(operator), s: Session = Depends(session)):
        f.resolve(s.conn)
        return _envelope(s, f, {**analytics_metrics.fleet(s.conn, f, **fleet_kwargs),
                                "aisles": analytics_metrics.aisles(s.conn, f)})

    @app.get("/api/analytics/inventory")
    def a_inventory(f=Depends(analytics_filters), _: str = Depends(operator), s: Session = Depends(session)):
        f.resolve(s.conn)
        return _envelope(s, f, analytics_metrics.inventory(s.conn, f))

    @app.get("/api/analytics/heatmap")
    def a_heatmap(mode: str = "dwell", map_version: str | None = None, cell_size: float | None = None,
                  scale_max: float | None = None, f=Depends(analytics_filters), _: str = Depends(operator),
                  s: Session = Depends(session)):
        f.resolve(s.conn)
        if f.run_id is None:
            raise analytics_heatmap.HeatmapError("no analytics run has started")
        data = analytics_heatmap.heatmap(s.conn, run_id=f.run_id, map_version=map_version, mode=mode,
                                         cell_size=cell_size or analytics_cfg["heatmap_cell_size_m"],
                                         robot_id=f.robot_id, t_from=f.t_from, t_to=f.t_to,
                                         max_pose_gap_s=analytics_cfg["max_pose_gap_s"], max_speed_mps=max_speed,
                                         scale_max=scale_max)
        return _envelope(s, f, data)

    @app.get("/api/analytics/recommendations")
    def a_recommendations(f=Depends(analytics_filters), _: str = Depends(operator), s: Session = Depends(session)):
        f.resolve(s.conn)
        data = analytics_recommendations.refresh(
            s.conn, context.manifest, f, min_attempts=analytics_cfg["min_grasp_attempts_for_recommendation"])
        return _envelope(s, f, data)

    @app.post("/api/analytics/recommendations/{rec_id}/decision")
    def a_decide(rec_id: str, request: DecisionRequest, actor: str = Depends(operator), s: Session = Depends(session)):
        return analytics_recommendations.decide(s.conn, rec_id, actor=actor, approve=request.approve, note=request.note)

    @app.get("/api/analytics/export")
    def a_export(format: Literal["csv", "json"] = "csv", dataset: Literal["metrics", "events"] = "metrics",
                 f=Depends(analytics_filters), _: str = Depends(operator), s: Session = Depends(session)):
        if format not in analytics_cfg["export_formats"]:
            raise ValueError(f"export format {format} is disabled in analytics.export_formats")
        f.resolve(s.conn)
        media, body = analytics_export.export(s.conn, f, fmt=format, dataset=dataset, **fleet_kwargs)
        name = f"openaisle-{dataset}-{f.run_id}.{format}"
        return Response(body, media_type=media, headers={"Content-Disposition": f'attachment; filename="{name}"'})

    # --------------------------------------------------------------- websocket
    def _snapshot(channel: str) -> dict:
        with context.session() as s:
            if channel == "fleet":
                data = _fleet(s)
            elif channel == "orders":
                data = _rows(s.conn.execute("SELECT status, COUNT(*) AS count FROM orders GROUP BY status"))
            elif channel == "inventory":
                low = s.conn.execute(
                    "SELECT COUNT(*) FROM (SELECT p.location_id FROM slot_policies p LEFT JOIN inventory_balances b ON "
                    "b.location_id = p.location_id GROUP BY p.location_id HAVING COALESCE(SUM(b.on_hand - b.reserved), 0) "
                    "<= MAX(p.reorder_point))").fetchone()[0]
                data = {"low_slots": low, "replenishment": _rows(s.conn.execute(
                    "SELECT state, COUNT(*) AS count FROM replenishment_tasks GROUP BY state")),
                        "open_reconciliation": s.conn.execute(
                            "SELECT COUNT(*) FROM reconciliation_items WHERE state = 'OPEN'").fetchone()[0]}
            elif channel == "tasks":
                data = _rows(s.conn.execute("SELECT task_id, task_type, robot_id, state, step_index, failure_reason "
                                            "FROM tasks WHERE state IN ('QUEUED', 'ACTIVE', 'WAITING') ORDER BY created_at"))
            elif channel == "alerts":
                data = _rows(s.conn.execute("SELECT * FROM alerts WHERE acknowledged = 0 ORDER BY alert_id DESC LIMIT 20"))
            else:
                f = analytics_metrics.Filters().resolve(s.conn)
                data = analytics_metrics.summary(s.conn, f, **fleet_kwargs) if f.run_id else None
            return data

    @app.websocket("/ws")
    async def websocket(ws: WebSocket, token: str = "", channels: str = "fleet,orders,inventory,tasks,alerts,analytics"):
        if not secrets.compare_digest(token, admin_token):
            await ws.close(code=4401)
            return
        await ws.accept()
        wanted = [name for name in channels.split(",") if name in ("fleet", "orders", "inventory", "tasks", "alerts",
                                                                   "analytics")]
        period = analytics_cfg["dashboard_refresh_s"]
        last: dict[str, str] = {}
        cycle = 0
        try:
            while True:
                for channel in wanted:
                    if channel == "analytics" and cycle % 5:
                        continue  # analytics aggregates are throttled to every fifth refresh
                    data = await run_in_threadpool(_snapshot, channel)
                    body = json.dumps(data, default=str, sort_keys=True)
                    if last.get(channel) != body:
                        last[channel] = body
                        await ws.send_text(json.dumps({"channel": channel, "at": utc_now(), "data": data}, default=str))
                cycle += 1
                await asyncio.sleep(period)
        except (WebSocketDisconnect, RuntimeError):
            return

    @app.get("/api/modes", include_in_schema=False)
    def modes():
        return list(OPERATING_MODES)

    return app


def load_token(run_dir: Path, env_name: str, environ: dict, user_file: Path | None = None) -> tuple[str, str]:
    """Return (token, source). Generates and stores one if the variable is unset.

    With ``user_file`` the token is kept per user rather than per run, so it stays the same across newly
    generated stores (and a browser's saved token keeps working); it is also copied to ``<run>/admin_token``.
    """
    token = environ.get(env_name)
    if token:
        return token, f"environment variable {env_name}"
    path = Path(run_dir) / "admin_token"
    if user_file is not None:
        user_file = Path(user_file)
        if not user_file.exists():
            seed = path.read_text(encoding="utf-8").strip() if path.exists() else secrets.token_urlsafe(24)
            _write_secret(user_file, seed)
        token = user_file.read_text(encoding="utf-8").strip()
        _write_secret(path, token)
        return token, str(user_file)
    if path.exists():
        return path.read_text(encoding="utf-8").strip(), str(path)
    token = secrets.token_urlsafe(24)
    _write_secret(path, token)
    return token, str(path)


def _write_secret(path: Path, value: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.touch(mode=0o600, exist_ok=True)
    path.chmod(0o600)
    path.write_text(value + "\n", encoding="utf-8")
