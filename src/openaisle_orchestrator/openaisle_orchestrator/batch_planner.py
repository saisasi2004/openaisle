"""Batch selection, tote compartment assignment and shelf-visit ordering.

The route baseline is deterministic nearest-neighbour over corridor-graph
path costs, followed by a 2-opt pass. Several picks at one standoff pose
(different tiers of one bay) share a stop.
"""

from __future__ import annotations

import json
import sqlite3

from openaisle_layout.nav_graph import NavGraph


def select_orders(conn: sqlite3.Connection, limit: int) -> list[sqlite3.Row]:
    return conn.execute("SELECT * FROM orders WHERE status = 'ALLOCATED' ORDER BY priority DESC, order_id "
                        "LIMIT ?", (limit,)).fetchall()


def pick_lines(conn: sqlite3.Connection, order_ids: list[int]) -> list[dict]:
    if not order_ids:
        return []
    marks = ",".join("?" * len(order_ids))
    rows = conn.execute(
        f"SELECT a.id AS allocation_id, a.order_item_id, a.location_id, a.sku_id, a.lot, a.quantity - a.picked_qty "
        f"AS quantity, i.order_id, l.standoff_node, l.tier, l.marker_id, l.reachable_tools_json, p.grasp_type, "
        f"p.grip_force, p.compatible_tools_json, p.shape, p.size_json "
        f"FROM order_allocations a JOIN order_items i ON i.id = a.order_item_id "
        f"JOIN storage_locations l ON l.location_id = a.location_id JOIN products p ON p.sku_id = a.sku_id "
        f"WHERE i.order_id IN ({marks}) AND a.state = 'RESERVED' AND a.quantity > a.picked_qty "
        f"ORDER BY i.order_id, a.id", order_ids).fetchall()
    return [dict(row) for row in rows]


def choose_tool(line: dict, enabled_tools: set[str]) -> str | None:
    """Default tool if usable here, otherwise another compatible, reachable, enabled tool."""
    reachable = set(json.loads(line["reachable_tools_json"] or "[]"))
    compatible = json.loads(line["compatible_tools_json"])
    order = [line["grasp_type"]] + [tool for tool in compatible if tool != line["grasp_type"]]
    for tool in order:
        if tool in enabled_tools and tool in reachable and tool in compatible:
            return tool
    return None


def order_stops(graph: NavGraph, start: str, stops: list[str]) -> list[str]:
    """Nearest-neighbour tour from ``start`` over ``stops``, improved by 2-opt."""
    remaining = list(dict.fromkeys(stops))
    tour, current = [], start
    while remaining:
        best = min(remaining, key=lambda node: (graph.cost(current, node), node))
        tour.append(best)
        remaining.remove(best)
        current = best

    def length(sequence: list[str]) -> float:
        nodes = [start, *sequence]
        return sum(graph.cost(a, b) for a, b in zip(nodes, nodes[1:]))

    improved = True
    while improved and len(tour) > 2:
        improved = False
        for i in range(len(tour) - 1):
            for j in range(i + 1, len(tour)):
                candidate = tour[:i] + tour[i:j + 1][::-1] + tour[j + 1:]
                if length(candidate) + 1e-9 < length(tour):
                    tour, improved = candidate, True
    return tour


def tour_length(graph: NavGraph, start: str, tour: list[str], end: str | None = None) -> float:
    nodes = [start, *tour] + ([end] if end else [])
    return sum(graph.cost(a, b) for a, b in zip(nodes, nodes[1:]))
