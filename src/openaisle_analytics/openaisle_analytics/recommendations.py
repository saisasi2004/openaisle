"""Slot-swap and grasp-tool recommendations (specification 18.3).

Recommendations are proposals only. Approving one records an operator
decision; it never moves inventory, edits the world or changes a product's
tool or force settings. Applying an approved change is a separate, explicit
operator action.

Slot swaps rank SKUs by fulfilled units in the evidence window and compare
round-trip corridor-path cost from the nearest dispatch bay, an aisle
congestion penalty (observed waiting) and the change in restocking travel.
Grasp recommendations compare observed success rates of physically
compatible tools and require a minimum number of attempts for each.
"""

from __future__ import annotations

import hashlib
import json
from math import floor
import sqlite3

from openaisle_layout.nav_graph import NavGraph
from openaisle_orchestrator.database import dumps, transaction, utc_now

from . import metrics

DEFAULT_GAPS = {"MECHANICAL_GRIP": 0.05, "PNEUMATIC_SUCTION": 0.02}
NOMINAL_SPEED_MPS = 0.5
GRASP_MARGIN = 0.10


def _capacity(product: dict, width: float, gaps: dict) -> int:
    gap = gaps[product["grasp_type"]]
    return max(0, floor((width - 0.06 + gap) / (product["size_m"][1] + gap)))


def slot_swaps(conn: sqlite3.Connection, manifest: dict, filters: metrics.Filters, *, limit: int = 10,
               gaps: dict | None = None) -> dict:
    gaps = gaps or DEFAULT_GAPS
    graph = NavGraph(manifest["nav_graph"])
    cubbies = {cubby["id"]: cubby for cubby in manifest["cubbies"]}
    dispatch = [f"approach_{s['id']}" for s in manifest["stations"] if s["kind"] == "dispatch"]
    restock = [f"approach_{b['id']}" for s in manifest["stations"] if s["kind"] == "replenishment" for b in s["bins"]]
    if not dispatch:
        return {"recommendations": [], "assumptions": ["no dispatch bays configured"]}

    inventory = metrics.inventory(conn, filters)
    demand_sku = {row["sku_id"]: row["units"] for row in inventory["sku_popularity"]}
    replenishments = {row[0]: row[1] for row in conn.execute(
        "SELECT destination_location, COUNT(*) FROM telemetry_events e JOIN replenishment_tasks r USING (task_id) "
        "WHERE e.run_id = ? AND e.event_type = 'REPLENISHMENT_STATE' AND e.state = 'COMPLETED' GROUP BY "
        "destination_location", (filters.run_id,))}
    aisle_stats = {row["aisle_id"]: row for row in metrics.aisles(conn, filters)}
    products = {row["sku_id"]: {**dict(row), "size_m": json.loads(row["size_json"]),
                                "compatible_tools": json.loads(row["compatible_tools_json"])}
                for row in conn.execute("SELECT * FROM products")}
    policies = [dict(row) for row in conn.execute(
        "SELECT p.location_id, p.sku_id, p.reorder_point, l.reachable_tools_json FROM slot_policies p "
        "JOIN storage_locations l USING (location_id) WHERE l.enabled = 1")]
    slots_per_sku: dict[str, int] = {}
    for policy in policies:
        slots_per_sku[policy["sku_id"]] = slots_per_sku.get(policy["sku_id"], 0) + 1

    def congestion_m(aisle: str) -> float:
        stats = aisle_stats.get(aisle)
        if not stats or not stats["entries"]:
            return 0.0
        return stats["wait_s"] / stats["entries"] * NOMINAL_SPEED_MPS

    def travel(location: str) -> float:
        node = cubbies[location]["standoff_node"]
        return 2 * min(graph.cost(bay, node) for bay in dispatch) + congestion_m(cubbies[location]["aisle_id"])

    def restock_travel(location: str) -> float:
        if not restock:
            return 0.0
        return min(graph.cost(node, cubbies[location]["standoff_node"]) for node in restock)

    def fits(sku: str, location: str, current_tier: int) -> bool:
        product, cubby = products[sku], cubbies[location]
        reachable = set(json.loads(next(p["reachable_tools_json"] for p in policies if p["location_id"] == location)))
        return (product["size_m"][2] + 0.02 <= cubby["clear_height_m"]
                and bool(reachable & set(product["compatible_tools"]))
                and _capacity(product, cubby["width_m"], gaps) >= 1
                and not (product["fragile"] and cubby["tier"] > current_tier))

    demand = {p["location_id"]: demand_sku.get(p["sku_id"], 0) / slots_per_sku[p["sku_id"]] for p in policies}
    cost = {p["location_id"]: travel(p["location_id"]) for p in policies}
    candidates = []
    for a in policies:
        for b in policies:
            la, lb = a["location_id"], b["location_id"]
            if a["sku_id"] == b["sku_id"] or demand[la] <= demand[lb] or cost[la] <= cost[lb]:
                continue
            if not (fits(a["sku_id"], lb, cubbies[la]["tier"]) and fits(b["sku_id"], la, cubbies[lb]["tier"])):
                continue
            current = demand[la] * cost[la] + demand[lb] * cost[lb]
            proposed = demand[la] * cost[lb] + demand[lb] * cost[la]
            restock_now = replenishments.get(la, 0) * restock_travel(la) + replenishments.get(lb, 0) * restock_travel(lb)
            restock_new = replenishments.get(la, 0) * restock_travel(lb) + replenishments.get(lb, 0) * restock_travel(la)
            benefit = (current - proposed) - (restock_new - restock_now)
            if benefit > 0:
                candidates.append({
                    "move": [{"sku_id": a["sku_id"], "from": la, "to": lb}, {"sku_id": b["sku_id"], "from": lb, "to": la}],
                    "demand_units": {a["sku_id"]: demand_sku.get(a["sku_id"], 0), b["sku_id"]: demand_sku.get(b["sku_id"], 0)},
                    "current_travel_m": round(current, 2), "proposed_travel_m": round(proposed, 2),
                    "restocking_travel_delta_m": round(restock_new - restock_now, 2),
                    "estimated_saving_m": round(benefit, 2),
                    "new_capacity": {a["sku_id"]: _capacity(products[a["sku_id"]], cubbies[lb]["width_m"], gaps),
                                     b["sku_id"]: _capacity(products[b["sku_id"]], cubbies[la]["width_m"], gaps)},
                })
    candidates.sort(key=lambda item: -item["estimated_saving_m"])
    chosen, used = [], set()
    for candidate in candidates:
        locations = {candidate["move"][0]["from"], candidate["move"][0]["to"]}
        if locations & used:
            continue
        used |= locations
        chosen.append(candidate)
        if len(chosen) == limit:
            break
    start, end = metrics.window(conn, filters)
    return {
        "recommendations": chosen,
        "evidence_window": {"run_id": filters.run_id, "t_from": start, "t_to": end,
                            "fulfilled_units": sum(demand_sku.values())},
        "assumptions": [
            "demand is fulfilled units in the evidence window, split evenly across a SKU's slots",
            "travel is the round trip from the nearest dispatch bay along the corridor graph",
            f"aisle congestion adds observed mean wait per entry at {NOMINAL_SPEED_MPS} m/s",
            "restocking travel uses completed replenishments from the nearest replenishment bin",
            "a swap needs fit in height, a reachable compatible tool, capacity of at least one facing, "
            "and never moves a fragile item to a higher tier",
        ],
    }


def grasp_tools(conn: sqlite3.Connection, filters: metrics.Filters, *, min_attempts: int) -> dict:
    data = metrics.grasp_success(conn, filters)
    products = {row["sku_id"]: (row["grasp_type"], json.loads(row["compatible_tools_json"]))
                for row in conn.execute("SELECT sku_id, grasp_type, compatible_tools_json FROM products")}
    by_sku: dict[str, dict] = {}
    for row in data["by_sku_tool"]:
        if row["sku_id"] in products and row["grasp_type"] in products[row["sku_id"]][1]:
            by_sku.setdefault(row["sku_id"], {})[row["grasp_type"]] = row
    recommendations, insufficient = [], []
    for sku, tools in sorted(by_sku.items()):
        default, compatible = products[sku]
        if len(compatible) < 2 or default not in tools:
            continue
        for alternative in compatible:
            if alternative == default or alternative not in tools:
                continue
            a, b = tools[default], tools[alternative]
            if a["attempts"] < min_attempts or b["attempts"] < min_attempts:
                insufficient.append({"sku_id": sku, "attempts": {default: a["attempts"], alternative: b["attempts"]}})
                continue
            if b["success_rate"] - a["success_rate"] >= GRASP_MARGIN:
                recommendations.append({
                    "sku_id": sku, "current_tool": default, "recommended_tool": alternative,
                    "current": {"attempts": a["attempts"], "success_rate": a["success_rate"]},
                    "alternative": {"attempts": b["attempts"], "success_rate": b["success_rate"]},
                    "note": "force presets are not changed; validate limits before applying",
                })
    return {"recommendations": recommendations, "insufficient_evidence": insufficient,
            "minimum_attempts": min_attempts, "margin": GRASP_MARGIN}


def _rec_id(kind: str, payload: dict) -> str:
    key = dumps(payload.get("move") or [payload.get("sku_id"), payload.get("recommended_tool")])
    return f"{kind.lower()}-{hashlib.sha256(key.encode()).hexdigest()[:12]}"


def refresh(conn: sqlite3.Connection, manifest: dict, filters: metrics.Filters, *, min_attempts: int) -> dict:
    """Compute recommendations and store new proposals; earlier proposals not repeated are superseded."""
    swaps = slot_swaps(conn, manifest, filters)
    tools = grasp_tools(conn, filters, min_attempts=min_attempts)
    current = {}
    for kind, items in (("SLOT_SWAP", swaps["recommendations"]), ("GRASP_TOOL", tools["recommendations"])):
        for item in items:
            current[_rec_id(kind, item)] = (kind, item)
    with transaction(conn):
        conn.execute(f"UPDATE recommendations SET status = 'SUPERSEDED' WHERE status = 'PROPOSED' AND rec_id NOT IN "
                     f"({','.join('?' * len(current)) or 'NULL'})", list(current))
        for rec_id, (kind, item) in current.items():
            conn.execute("INSERT INTO recommendations (rec_id, run_id, kind, payload_json, created_at) VALUES "
                         "(?, ?, ?, ?, ?) ON CONFLICT (rec_id) DO UPDATE SET payload_json = excluded.payload_json "
                         "WHERE status = 'PROPOSED'", (rec_id, filters.run_id, kind, dumps(item), utc_now()))
    stored = [{**dict(row), "payload": json.loads(row["payload_json"])} for row in conn.execute(
        "SELECT rec_id, kind, status, payload_json, created_at, decided_by, decided_at, decision_note "
        "FROM recommendations WHERE status != 'SUPERSEDED' ORDER BY created_at DESC")]
    for row in stored:
        row.pop("payload_json")
    return {"slot_swaps": swaps, "grasp_tools": tools, "stored": stored}


def decide(conn: sqlite3.Connection, rec_id: str, *, actor: str, approve: bool, note: str = "") -> dict:
    with transaction(conn):
        row = conn.execute("SELECT status FROM recommendations WHERE rec_id = ?", (rec_id,)).fetchone()
        if row is None or row["status"] != "PROPOSED":
            raise ValueError("recommendation not found or already decided")
        status = "APPROVED" if approve else "REJECTED"
        conn.execute("UPDATE recommendations SET status = ?, decided_by = ?, decided_at = ?, decision_note = ? "
                     "WHERE rec_id = ?", (status, actor, utc_now(), note, rec_id))
        conn.execute("INSERT INTO audit_log (actor, action, target, detail_json, created_at) VALUES (?, ?, ?, ?, ?)",
                     (actor, f"recommendation_{status.lower()}", rec_id, dumps({"note": note}), utc_now()))
    return {"rec_id": rec_id, "status": status,
            "note": "Decision recorded. No inventory, world geometry or product settings were changed."}
