"""
================================================================================
SQLite Wormhole, Semantic Location & Distance-Weighted Dijkstra Database API
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
================================================================================
"""

import collections
import heapq
import json
import math
import sqlite3
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple


@dataclass
class RoomInfo:
    name: str
    label: str
    map_yaml: str
    spawn_x: float
    spawn_y: float
    xmin: float
    xmax: float
    ymin: float
    ymax: float


@dataclass
class WormholeEdge:
    edge_id: int
    from_map: str
    to_map: str
    entry_x: float
    entry_y: float
    entry_yaw: float
    target_x: float
    target_y: float
    target_yaw: float
    overlap_radius: float
    is_open: bool = True


@dataclass
class LocationInfo:
    name: str
    room_name: str
    x: float
    y: float
    yaw: float
    description: str


@dataclass
class ZoneInfo:
    name: str
    room_name: str
    zone_type: str
    vertices: List[Tuple[float, float]]
    speed_limit: float = 0.18
    enabled: bool = True


class WormholeDatabase:
    def __init__(self, db_path: str):
        self.db_path = db_path
        self.last_error = ""
        try:
            conn = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
            conn.close()
            self.open_ok = True
        except sqlite3.Error as exc:
            self.last_error = str(exc)
            self.open_ok = False

    def _connect_ro(self) -> sqlite3.Connection:
        return sqlite3.connect(f"file:{self.db_path}?mode=ro", uri=True)

    def room_exists(self, room_name: str) -> bool:
        return self.get_room_map_yaml(room_name) is not None

    def get_room_map_yaml(self, room_name: str) -> Optional[str]:
        info = self.get_room_info(room_name)
        return info.map_yaml if info else None

    def get_room_info(self, room_name: str) -> Optional[RoomInfo]:
        with self._connect_ro() as conn:
            r = conn.execute(
                "SELECT name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax "
                "FROM rooms WHERE name = ? LIMIT 1;",
                (room_name,),
            ).fetchone()
        if not r:
            return None
        return RoomInfo(r[0], r[1], r[2], float(r[3]), float(r[4]), float(r[5]), float(r[6]), float(r[7]), float(r[8]))

    def get_all_rooms(self) -> List[RoomInfo]:
        with self._connect_ro() as conn:
            rows = conn.execute(
                "SELECT name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax FROM rooms;"
            ).fetchall()
        return [
            RoomInfo(r[0], r[1], r[2], float(r[3]), float(r[4]), float(r[5]), float(r[6]), float(r[7]), float(r[8]))
            for r in rows
        ]

    def find_room_at_point(self, x: float, y: float) -> Optional[str]:
        for r in self.get_all_rooms():
            if r.xmin <= x <= r.xmax and r.ymin <= y <= r.ymax:
                return r.name
        return None

    def get_location(self, name: str) -> Optional[LocationInfo]:
        with self._connect_ro() as conn:
            row = conn.execute(
                "SELECT name, room_name, x, y, yaw, description FROM locations WHERE name = ? LIMIT 1;",
                (name,),
            ).fetchone()
        return (
            LocationInfo(row[0], row[1], float(row[2]), float(row[3]), float(row[4]), row[5] or "")
            if row
            else None
        )

    def get_all_locations(self) -> List[LocationInfo]:
        with self._connect_ro() as conn:
            rows = conn.execute(
                "SELECT name, room_name, x, y, yaw, description FROM locations;"
            ).fetchall()
        return [
            LocationInfo(r[0], r[1], float(r[2]), float(r[3]), float(r[4]), r[5] or "")
            for r in rows
        ]

    def get_all_edges(self, only_open: bool = False) -> List[WormholeEdge]:
        q = (
            "SELECT id, from_map, to_map, entry_x, entry_y, entry_yaw, "
            "target_x, target_y, target_yaw, overlap_radius, is_open FROM wormholes"
        )
        if only_open:
            q += " WHERE is_open = 1"
        q += ";"
        with self._connect_ro() as conn:
            rows = conn.execute(q).fetchall()
        return [
            WormholeEdge(
                r[0], r[1], r[2],
                float(r[3]), float(r[4]), float(r[5]),
                float(r[6]), float(r[7]), float(r[8]),
                float(r[9]), bool(r[10]),
            )
            for r in rows
        ]

    def set_wormhole_open(
        self, from_map: str, to_map: str, is_open: bool, bidirectional: bool
    ) -> Tuple[bool, str]:
        try:
            with sqlite3.connect(self.db_path) as conn:
                if bidirectional:
                    cur = conn.execute(
                        "UPDATE wormholes SET is_open = ? "
                        "WHERE (from_map = ? AND to_map = ?) OR (from_map = ? AND to_map = ?);",
                        (1 if is_open else 0, from_map, to_map, to_map, from_map),
                    )
                else:
                    cur = conn.execute(
                        "UPDATE wormholes SET is_open = ? WHERE from_map = ? AND to_map = ?;",
                        (1 if is_open else 0, from_map, to_map),
                    )
                conn.commit()
                if cur.rowcount == 0:
                    return False, f"No matching wormhole between '{from_map}' and '{to_map}'"
                return True, f"Updated '{from_map} -> {to_map}' is_open={is_open}"
        except sqlite3.Error as exc:
            return False, str(exc)

    def reset_all_doors_open(self) -> bool:
        try:
            with sqlite3.connect(self.db_path) as conn:
                conn.execute("UPDATE wormholes SET is_open = 1;")
                conn.commit()
            return True
        except sqlite3.Error as exc:
            self.last_error = str(exc)
            return False

    def reset_default_zones(self) -> bool:
        try:
            with sqlite3.connect(self.db_path) as conn:
                conn.execute("DELETE FROM zones WHERE name NOT IN ('hall_wet_floor', 'hall_caution_zone');")
                conn.execute("UPDATE zones SET enabled = 0 WHERE name IN ('hall_wet_floor', 'hall_caution_zone');")
                conn.commit()
            return True
        except sqlite3.Error as exc:
            self.last_error = str(exc)
            return False

    def find_shortest_path(
        self,
        from_map: str,
        to_map: str,
        start_x: float,
        start_y: float,
        goal_x: float,
        goal_y: float,
        only_open: bool = True,
    ) -> Tuple[List[WormholeEdge], float]:
        if from_map == to_map:
            return [], math.hypot(goal_x - start_x, goal_y - start_y)

        adj: Dict[str, List[WormholeEdge]] = collections.defaultdict(list)
        for e in self.get_all_edges(only_open=only_open):
            adj[e.from_map].append(e)

        pq: List[Tuple[float, str, float, float]] = [(0.0, from_map, start_x, start_y)]
        best_cost: Dict[str, float] = {from_map: 0.0}
        parent_edge: Dict[str, WormholeEdge] = {}
        best_goal_total = float("inf")
        door_penalty = 0.5

        while pq:
            cost, room, px, py = heapq.heappop(pq)
            if cost > best_cost.get(room, float("inf")) + 1e-6:
                continue
            if room == to_map:
                best_goal_total = cost + math.hypot(goal_x - px, goal_y - py)
                break
            for e in adj.get(room, []):
                next_cost = cost + math.hypot(e.entry_x - px, e.entry_y - py) + door_penalty
                if next_cost < best_cost.get(e.to_map, float("inf")):
                    best_cost[e.to_map] = next_cost
                    parent_edge[e.to_map] = e
                    heapq.heappush(pq, (next_cost, e.to_map, e.target_x, e.target_y))

        if not math.isfinite(best_goal_total):
            return [], float("inf")

        path: List[WormholeEdge] = []
        cur = to_map
        while cur != from_map:
            edge = parent_edge[cur]
            path.append(edge)
            cur = edge.from_map
        path.reverse()
        return path, best_goal_total

    @staticmethod
    def point_in_polygon(x: float, y: float, poly: List[Tuple[float, float]]) -> bool:
        if len(poly) < 3:
            return False
        inside = False
        j = len(poly) - 1
        for i, (xi, yi) in enumerate(poly):
            xj, yj = poly[j]
            if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi):
                inside = not inside
            j = i
        return inside

    def get_all_zones(self, only_enabled: bool = False) -> List[ZoneInfo]:
        q = "SELECT name, room_name, zone_type, polygon_json, speed_limit, enabled FROM zones"
        if only_enabled:
            q += " WHERE enabled = 1"
        q += ";"
        with self._connect_ro() as conn:
            rows = conn.execute(q).fetchall()
        out: List[ZoneInfo] = []
        for r in rows:
            raw_pts = json.loads(r[3] or "[]")
            pts = [(float(p[0]), float(p[1])) for p in raw_pts if len(p) >= 2]
            out.append(ZoneInfo(r[0], r[1], r[2], pts, float(r[4]), bool(r[5])))
        return out

    def get_zone(self, name: str) -> Optional[ZoneInfo]:
        for z in self.get_all_zones(only_enabled=False):
            if z.name == name:
                return z
        return None

    def upsert_zone(self, zone: ZoneInfo) -> Tuple[bool, str]:
        try:
            poly_json = json.dumps([[round(x, 3), round(y, 3)] for x, y in zone.vertices])
            with sqlite3.connect(self.db_path) as conn:
                conn.execute(
                    "INSERT OR REPLACE INTO zones (name, room_name, zone_type, polygon_json, speed_limit, enabled) "
                    "VALUES (?, ?, ?, ?, ?, ?);",
                    (zone.name, zone.room_name, zone.zone_type, poly_json, float(zone.speed_limit), 1 if zone.enabled else 0),
                )
                conn.commit()
            return True, f"Saved zone '{zone.name}' ({zone.zone_type}) in '{zone.room_name}' enabled={zone.enabled}"
        except sqlite3.Error as exc:
            return False, str(exc)

    def set_zone_enabled(self, name: str, enabled: bool) -> Tuple[bool, str]:
        try:
            with sqlite3.connect(self.db_path) as conn:
                cur = conn.execute("UPDATE zones SET enabled = ? WHERE name = ?;", (1 if enabled else 0, name))
                conn.commit()
                if cur.rowcount == 0:
                    return False, f"No zone named '{name}' found"
            return True, f"Zone '{name}' enabled={enabled}"
        except sqlite3.Error as exc:
            return False, str(exc)

    def remove_zone(self, name: str) -> Tuple[bool, str]:
        try:
            with sqlite3.connect(self.db_path) as conn:
                cur = conn.execute("DELETE FROM zones WHERE name = ?;", (name,))
                conn.commit()
                if cur.rowcount == 0:
                    return False, f"No zone named '{name}' found"
            return True, f"Removed zone '{name}'"
        except sqlite3.Error as exc:
            return False, str(exc)
