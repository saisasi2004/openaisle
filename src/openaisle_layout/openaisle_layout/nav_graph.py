"""Corridor graph of the store for route costs and aisle-reservation planning.

Nodes sit on aisle centre lines, cross-aisle travel lines, staging poses,
station approach poses, docks and shelf standoff poses. Edge weights are the
lengths of corridor segments, so path costs follow navigable space rather
than straight lines through racks. Nodes inside an aisle carry its ID so a
planner knows which reservations a path needs.
"""

from __future__ import annotations

import heapq
from math import hypot


def build_nav_graph(manifest: dict, standoff: float) -> dict:
    nodes: dict[str, dict] = {}
    edges: list[list] = []

    def node(node_id: str, x: float, y: float, kind: str, aisle: str | None = None) -> str:
        nodes[node_id] = {"id": node_id, "x": round(x, 4), "y": round(y, 4), "kind": kind, "aisle": aisle}
        return node_id

    def edge(a: str, b: str) -> None:
        length = hypot(nodes[a]["x"] - nodes[b]["x"], nodes[a]["y"] - nodes[b]["y"])
        edges.append([a, b, round(length, 4)])

    travel = {cross["id"].split("_", 1)[1]: cross["travel_y_m"] for cross in manifest["cross_aisles"]}
    travel_nodes: dict[str, list[str]] = {"front": [], "rear": []}
    half = manifest["rack_geometry"]["length_m"] / 2
    bays = sorted({cubby["center_y_m"] for cubby in manifest["cubbies"]})

    for aisle in manifest["aisles"]:
        cx, aid = aisle["center_x_m"], aisle["id"]
        chain = [node(f"mouth_{aid}_front", cx, travel["front"], "mouth")]
        travel_nodes["front"].append(chain[0])
        chain.append(node(f"entry_{aid}_front", cx, -half, "entry", aid))
        for index, y in enumerate(bays):
            chain.append(node(f"cl_{aid}_{index + 1:02}", cx, y, "centerline", aid))
        chain.append(node(f"entry_{aid}_rear", cx, half, "entry", aid))
        chain.append(node(f"mouth_{aid}_rear", cx, travel["rear"], "mouth"))
        travel_nodes["rear"].append(chain[-1])
        for a, b in zip(chain, chain[1:]):
            edge(a, b)
        for side in ("front", "rear"):
            stage = aisle["staging"][side]
            stage_id = node(f"stage_{aid}_{side}", stage["x"], stage["y"], "staging")
            line = node(f"tl_stage_{aid}_{side}", stage["x"], travel[side], "travel")
            travel_nodes[side].append(line)
            edge(stage_id, line)

    aisle_of = {aisle["id"]: aisle for aisle in manifest["aisles"]}
    for cubby in manifest["cubbies"]:
        node_id = cubby["standoff_node"]
        if node_id in nodes:
            continue
        p = cubby["standoff_pose"]
        node(node_id, p["x"], p["y"], "standoff", cubby["aisle_id"])
        bay_index = bays.index(cubby["center_y_m"])
        edge(node_id, f"cl_{aisle_of[cubby['aisle_id']]['id']}_{bay_index + 1:02}")

    for station in manifest["stations"]:
        side = station["row"]
        approaches = []
        if "approach_pose" in station:
            p = station["approach_pose"]
            approaches.append(node(f"approach_{station['id']}", p["x"], p["y"], "approach"))
        for bin_ in station.get("bins", []):
            if "approach_pose" in bin_:
                p = bin_["approach_pose"]
                approaches.append(node(f"approach_{bin_['id']}", p["x"], p["y"], "approach"))
        if "dock_pose" in station:
            p = station["dock_pose"]
            dock = node(f"dock_{station['id']}", p["x"], p["y"], "dock")
            edge(dock, approaches[0])
        for approach in approaches:
            line = node(f"tl_{approach}", nodes[approach]["x"], travel[side], "travel")
            travel_nodes[side].append(line)
            edge(approach, line)

    for side, members in travel_nodes.items():
        ordered = sorted(set(members), key=lambda node_id: (nodes[node_id]["x"], node_id))
        for a, b in zip(ordered, ordered[1:]):
            edge(a, b)

    return {"nodes": sorted(nodes.values(), key=lambda item: item["id"]), "edges": edges}


class NavGraph:
    """Shortest paths over the corridor graph."""

    def __init__(self, graph: dict):
        self.nodes = {item["id"]: item for item in graph["nodes"]}
        self.adjacency: dict[str, list[tuple[str, float]]] = {node_id: [] for node_id in self.nodes}
        for a, b, length in graph["edges"]:
            self.adjacency[a].append((b, length))
            self.adjacency[b].append((a, length))
        self._cache: dict[str, tuple[dict, dict]] = {}

    def _search(self, source: str) -> tuple[dict, dict]:
        if source not in self._cache:
            distance = {source: 0.0}
            previous: dict[str, str] = {}
            queue = [(0.0, source)]
            while queue:
                cost, current = heapq.heappop(queue)
                if cost > distance.get(current, float("inf")):
                    continue
                for neighbour, length in self.adjacency[current]:
                    candidate = cost + length
                    if candidate < distance.get(neighbour, float("inf")):
                        distance[neighbour] = candidate
                        previous[neighbour] = current
                        heapq.heappush(queue, (candidate, neighbour))
            self._cache[source] = (distance, previous)
        return self._cache[source]

    def cost(self, source: str, target: str) -> float:
        return self._search(source)[0].get(target, float("inf"))

    def path(self, source: str, target: str) -> list[str]:
        distance, previous = self._search(source)
        if target not in distance:
            return []
        route = [target]
        while route[-1] != source:
            route.append(previous[route[-1]])
        return route[::-1]

    def aisles_on_path(self, path: list[str]) -> list[str]:
        """Aisles a path passes through, in order of entry."""
        order: list[str] = []
        for node_id in path:
            aisle = self.nodes[node_id]["aisle"]
            if aisle and (not order or order[-1] != aisle):
                order.append(aisle)
        return order

    def reachable_from(self, source: str) -> set[str]:
        return set(self._search(source)[0])

    def nearest(self, x: float, y: float, kinds: tuple[str, ...] | None = None) -> str:
        candidates = (item for item in self.nodes.values() if kinds is None or item["kind"] in kinds)
        return min(candidates, key=lambda item: (hypot(item["x"] - x, item["y"] - y), item["id"]))["id"]
