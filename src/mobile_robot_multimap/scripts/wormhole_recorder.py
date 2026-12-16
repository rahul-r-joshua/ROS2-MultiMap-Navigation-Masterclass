#!/usr/bin/env python3
"""
================================================================================
Workshop 4: Interactive Wormhole, Location & Zone Recorder CLI Tool (Python)
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Records new rooms, doorway wormholes (from live TF or RViz /clicked_point),
named semantic locations, or toggles dynamic door/zone states in wormholes.db.
================================================================================
"""

import argparse
import math
import os
import sqlite3
import sys

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PointStamped
from mobile_robot_msgs.srv import ProbeDoor, SetWormholeState, SetZone
from mobile_robot_multimap.wormhole_db import WormholeDatabase
from tf2_ros import Buffer, TransformException, TransformListener


def default_db_path() -> str:
    try:
        return os.path.join(get_package_share_directory("mobile_robot_multimap"), "database", "wormholes.db")
    except Exception:
        for rel in ("src/mobile_robot_multimap/database/wormholes.db", "database/wormholes.db"):
            if os.path.isfile(rel):
                return os.path.abspath(rel)
        return os.path.expanduser(
            "~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db"
        )


def capture_live_pose(use_clicked_point: bool = False):
    rclpy.init()
    node = Node("wormhole_recorder")
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    if use_clicked_point:
        result = []
        node.create_subscription(PointStamped, "/clicked_point", lambda m: result.append(m), 10)
        node.get_logger().info("Waiting for RViz 'Publish Point' click on /clicked_point...")
        while rclpy.ok() and not result:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if not result:
            return None
        pt = result[0].point
        return float(pt.x), float(pt.y), 0.0

    node.get_logger().info("Reading live robot pose (map -> base_footprint)...")
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            x, y = float(tf.transform.translation.x), float(tf.transform.translation.y)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            return x, y, yaw
        except TransformException:
            pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return None


def main():
    parser = argparse.ArgumentParser(description="Workshop 4 SQLite Wormhole & Location Recorder")
    parser.add_argument("--db", default=default_db_path(), help="Path to wormholes.db")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="List rooms, wormholes, and semantic locations")

    p_room = sub.add_parser("add-room", help="Register a room in rooms table")
    p_room.add_argument("name")
    p_room.add_argument("map_yaml")
    p_room.add_argument("--label", default="")
    p_room.add_argument("--spawn", nargs=2, type=float, default=[0.0, 0.0])

    p_wh = sub.add_parser("record-wormhole", help="Record a doorway wormhole from live TF or RViz click")
    p_wh.add_argument("from_map")
    p_wh.add_argument("to_map")
    p_wh.add_argument("--click", action="store_true", help="Wait for RViz /clicked_point instead of live TF")
    p_wh.add_argument("--coords", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="Explicit coordinates")
    p_wh.add_argument("--entry-x", type=float, default=None, help="Explicit entry X coordinate")
    p_wh.add_argument("--entry-y", type=float, default=None, help="Explicit entry Y coordinate")
    p_wh.add_argument("--entry-yaw", type=float, default=None, help="Explicit entry yaw (rad)")
    p_wh.add_argument("--bidirectional", action="store_true", default=True)
    p_wh.add_argument("--one-way", action="store_true", default=False)

    p_loc = sub.add_parser("record-location", help="Record a named semantic waypoint")
    p_loc.add_argument("name")
    p_loc.add_argument("room_name")
    p_loc.add_argument("--desc", default="")
    p_loc.add_argument("--click", action="store_true")
    p_loc.add_argument("--coords", nargs=3, type=float, metavar=("X", "Y", "YAW"))

    p_door = sub.add_parser("set-door", help="Open or close a doorway dynamically via /set_wormhole_state")
    p_door.add_argument("from_map")
    p_door.add_argument("to_map")
    p_door.add_argument("state", choices=["open", "closed"])

    p_probe = sub.add_parser("probe-door", help="Probe a doorway on LiDAR via /probe_door and auto-update DB")
    p_probe.add_argument("from_map")
    p_probe.add_argument("to_map")

    p_add_z = sub.add_parser("add-zone", help="Add or update a NO_GO or SLOW_ZONE polygon")
    p_add_z.add_argument("name")
    p_add_z.add_argument("room_name")
    p_add_z.add_argument("zone_type", choices=["NO_GO", "SLOW_ZONE"])
    p_add_z.add_argument("--poly", nargs="+", type=float, default=None, help="Flat list X1 Y1 X2 Y2 X3 Y3 ...")
    p_add_z.add_argument("--click", action="store_true", help="Trace polygon corners via RViz Publish Point (/clicked_point)")
    p_add_z.add_argument("--points", type=int, default=4, help="Number of corner clicks when --click is set (default: 4)")
    p_add_z.add_argument("--speed", type=float, default=0.18)
    p_add_z.add_argument("--disabled", action="store_true", default=False)

    p_set_z = sub.add_parser("set-zone", help="Enable or disable an existing semantic zone")
    p_set_z.add_argument("name")
    p_set_z.add_argument("state", choices=["enabled", "disabled"])

    p_rm_z = sub.add_parser("remove-zone", help="Remove a semantic zone")
    p_rm_z.add_argument("name")

    p_rm_room = sub.add_parser("remove-room", help="Remove a room from rooms table")
    p_rm_room.add_argument("name")

    p_rm_loc = sub.add_parser("remove-location", help="Remove a semantic location from locations table")
    p_rm_loc.add_argument("name")

    p_rm_wh = sub.add_parser("remove-wormhole", help="Remove doorway wormhole(s) between two rooms")
    p_rm_wh.add_argument("from_map")
    p_rm_wh.add_argument("to_map")

    args = parser.parse_args()

    if args.cmd == "list":
        with sqlite3.connect(args.db) as conn:
            print("=== ROOMS ===")
            for r in conn.execute("SELECT name, label, map_yaml FROM rooms;"):
                print(f"  {r[0]:15s} | {r[1]:22s} | {r[2]}")
            print("\n=== WORMHOLES ===")
            for w in conn.execute("SELECT id, from_map, to_map, entry_x, entry_y, is_open FROM wormholes;"):
                st = "OPEN" if w[5] else "CLOSED"
                print(f"  #{w[0]:2d} {w[1]:12s} -> {w[2]:12s} @ ({w[3]:6.2f}, {w[4]:6.2f}) [{st}]")
            print("\n=== SEMANTIC LOCATIONS ===")
            for l in conn.execute("SELECT name, room_name, x, y, description FROM locations;"):
                print(f"  {l[0]:16s} | {l[1]:12s} @ ({l[2]:6.2f}, {l[3]:6.2f}) | {l[4]}")
            print("\n=== SEMANTIC ZONES ===")
            for z in conn.execute("SELECT name, room_name, zone_type, speed_limit, enabled FROM zones;"):
                st = "ENABLED" if z[4] else "DISABLED"
                print(f"  {z[0]:18s} | {z[1]:12s} | {z[2]:9s} | limit={z[3]:.2f}m/s | [{st}]")
        return

    if args.cmd == "add-room":
        label = args.label or args.name.replace("_", " ").title()
        with sqlite3.connect(args.db) as conn:
            conn.execute(
                "INSERT OR REPLACE INTO rooms (name, label, map_yaml, spawn_x, spawn_y) VALUES (?, ?, ?, ?, ?);",
                (args.name, label, args.map_yaml, args.spawn[0], args.spawn[1]),
            )
            conn.commit()
        print(f"Saved room '{args.name}' ({args.map_yaml}) to {args.db}")
        return

    if args.cmd == "record-wormhole":
        if args.coords:
            pose = tuple(args.coords)
        elif args.entry_x is not None or args.entry_y is not None or args.entry_yaw is not None:
            pose = (
                float(args.entry_x if args.entry_x is not None else 0.0),
                float(args.entry_y if args.entry_y is not None else 0.0),
                float(args.entry_yaw if args.entry_yaw is not None else 0.0),
            )
        else:
            pose = capture_live_pose(args.click)
        if not pose:
            print("Failed to capture pose.", file=sys.stderr)
            sys.exit(1)
        x, y, yaw = pose
        bidir = args.bidirectional and (not args.one_way)
        with sqlite3.connect(args.db) as conn:
            conn.execute(
                "INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) "
                "VALUES (?, ?, ?, ?, ?, ?, ?, ?, 0.65, 1);",
                (args.from_map, args.to_map, x, y, yaw, x, y, yaw),
            )
            if bidir:
                rev_yaw = math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi))
                conn.execute(
                    "INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) "
                    "VALUES (?, ?, ?, ?, ?, ?, ?, ?, 0.65, 1);",
                    (args.to_map, args.from_map, x, y, rev_yaw, x, y, rev_yaw),
                )
            conn.commit()
        print(f"Recorded wormhole {args.from_map} <-> {args.to_map} at ({x:.2f}, {y:.2f}, yaw={yaw:.2f})")
        return

    if args.cmd == "record-location":
        pose = tuple(args.coords) if args.coords else capture_live_pose(args.click)
        if not pose:
            print("Failed to capture pose.", file=sys.stderr)
            sys.exit(1)
        x, y, yaw = pose
        with sqlite3.connect(args.db) as conn:
            conn.execute(
                "INSERT OR REPLACE INTO locations (name, room_name, x, y, yaw, description) VALUES (?, ?, ?, ?, ?, ?);",
                (args.name, args.room_name, x, y, yaw, args.desc),
            )
            conn.commit()
        print(f"Recorded semantic location '{args.name}' in '{args.room_name}' at ({x:.2f}, {y:.2f})")
        return

    if args.cmd == "set-door":
        rclpy.init()
        node = Node("wormhole_door_client")
        cli = node.create_client(SetWormholeState, "/set_wormhole_state")
        if not cli.wait_for_service(timeout_sec=5.0):
            print("Error: /set_wormhole_state service unavailable.", file=sys.stderr)
            sys.exit(1)
        req = SetWormholeState.Request()
        req.from_map = args.from_map
        req.to_map = args.to_map
        req.is_open = (args.state == "open")
        req.bidirectional = True
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut)
        res = fut.result()
        print(f"Result: success={res.success} | {res.message}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if not res.success:
            sys.exit(1)
        return

    if args.cmd == "remove-room":
        with sqlite3.connect(args.db) as conn:
            cur = conn.execute("DELETE FROM rooms WHERE name = ?;", (args.name,))
            conn.commit()
        print(f"Removed room '{args.name}' (rows={cur.rowcount}) from {args.db}")
        return

    if args.cmd == "remove-location":
        with sqlite3.connect(args.db) as conn:
            cur = conn.execute("DELETE FROM locations WHERE name = ?;", (args.name,))
            conn.commit()
        print(f"Removed location '{args.name}' (rows={cur.rowcount}) from {args.db}")
        return

    if args.cmd == "remove-wormhole":
        with sqlite3.connect(args.db) as conn:
            cur = conn.execute(
                "DELETE FROM wormholes WHERE (from_map = ? AND to_map = ?) OR (from_map = ? AND to_map = ?);",
                (args.from_map, args.to_map, args.to_map, args.from_map),
            )
            conn.commit()
        print(f"Removed wormhole '{args.from_map} <-> {args.to_map}' (rows={cur.rowcount}) from {args.db}")
        return

    if args.cmd == "probe-door":
        rclpy.init()
        node = Node("wormhole_probe_client")
        cli = node.create_client(ProbeDoor, "/probe_door")
        if not cli.wait_for_service(timeout_sec=5.0):
            print("Error: /probe_door service unavailable.", file=sys.stderr)
            sys.exit(1)
        req = ProbeDoor.Request(from_map=args.from_map, to_map=args.to_map)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut)
        res = fut.result()
        print(f"Result: success={res.success} is_open={res.is_open} clearance={res.min_clearance:.2f}m | {res.message}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if not res.success:
            sys.exit(1)
        return

    if args.cmd in ("add-zone", "set-zone", "remove-zone"):
        import json as _json
        rclpy.init()
        node = Node("wormhole_zone_client")
        cli = node.create_client(SetZone, "/set_zone")
        if args.cmd == "add-zone":
            if args.click:
                target = max(3, int(args.points))
                pts = []
                def _on_pt(msg):
                    if len(pts) < target:
                        pts.append((float(msg.point.x), float(msg.point.y)))
                        print(f"  [{len(pts)}/{target}] Captured corner ({msg.point.x:.3f}, {msg.point.y:.3f})")
                node.create_subscription(PointStamped, "/clicked_point", _on_pt, 10)
                print(f"Click {target} polygon corners in RViz using 'Publish Point'...")
                while rclpy.ok() and len(pts) < target:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if len(pts) < 3:
                    node.destroy_node()
                    if rclpy.ok():
                        rclpy.shutdown()
                    sys.exit(1)
            else:
                if not args.poly or len(args.poly) < 6 or len(args.poly) % 2 != 0:
                    print("Error: --poly requires even number of floats (>= 6) or pass --click.", file=sys.stderr)
                    node.destroy_node()
                    if rclpy.ok():
                        rclpy.shutdown()
                    sys.exit(1)
                pts = [(args.poly[i], args.poly[i + 1]) for i in range(0, len(args.poly), 2)]
            live = cli.wait_for_service(timeout_sec=1.0)
            cx = sum(p[0] for p in pts) / len(pts)
            cy = sum(p[1] for p in pts) / len(pts)
            resolved_room = args.room_name
            db_obj = WormholeDatabase(args.db)
            detected = db_obj.find_room_at_point(cx, cy) if db_obj.open_ok else None
            if resolved_room.lower() in ("auto", "current"):
                resolved_room = detected or ""
                if resolved_room:
                    print(f"Auto-detected room '{resolved_room}' from polygon center ({cx:.2f}, {cy:.2f}).")
            elif args.click and detected and detected != resolved_room:
                print(
                    f"Note: Clicked points center ({cx:.2f}, {cy:.2f}) is inside '{detected}' "
                    f"(not '{resolved_room}') -> assigning zone to '{detected}'."
                )
                resolved_room = detected
            if live:
                req = SetZone.Request(
                    name=args.name, room_name=resolved_room, zone_type=args.zone_type,
                    vertices=[Point(x=float(px), y=float(py), z=0.0) for px, py in pts],
                    speed_limit=float(args.speed), enabled=(not args.disabled), remove=False,
                )
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(node, fut)
                res = fut.result()
                print(res.message)
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                sys.exit(0 if res.success else 1)
            with sqlite3.connect(args.db) as conn:
                conn.execute(
                    "INSERT OR REPLACE INTO zones (name, room_name, zone_type, polygon_json, speed_limit, enabled) "
                    "VALUES (?, ?, ?, ?, ?, ?);",
                    (args.name, resolved_room, args.zone_type, _json.dumps(pts), float(args.speed), 0 if args.disabled else 1),
                )
                conn.commit()
            print(f"Saved zone '{args.name}' ({args.zone_type}) to {args.db}")
        elif args.cmd == "set-zone":
            live = cli.wait_for_service(timeout_sec=1.0)
            en = (args.state == "enabled")
            if live:
                req = SetZone.Request(name=args.name, enabled=en, remove=False)
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(node, fut)
                res = fut.result()
                print(res.message)
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                sys.exit(0 if res.success else 1)
            with sqlite3.connect(args.db) as conn:
                cur = conn.execute("UPDATE zones SET enabled = ? WHERE name = ?;", (1 if en else 0, args.name))
                conn.commit()
                if cur.rowcount == 0:
                    print(f"No zone named '{args.name}' found", file=sys.stderr)
                    sys.exit(1)
            print(f"Updated zone '{args.name}' enabled={en} in {args.db}")
        else:
            live = cli.wait_for_service(timeout_sec=1.0)
            if live:
                req = SetZone.Request(name=args.name, remove=True)
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(node, fut)
                res = fut.result()
                print(res.message)
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                sys.exit(0 if res.success else 1)
            with sqlite3.connect(args.db) as conn:
                cur = conn.execute("DELETE FROM zones WHERE name = ?;", (args.name,))
                conn.commit()
                if cur.rowcount == 0:
                    print(f"No zone named '{args.name}' found", file=sys.stderr)
                    sys.exit(1)
            print(f"Removed zone '{args.name}' from {args.db}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
