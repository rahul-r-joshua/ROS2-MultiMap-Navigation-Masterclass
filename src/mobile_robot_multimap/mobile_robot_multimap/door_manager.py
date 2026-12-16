"""
================================================================================
Milestone 7 — Python DoorManager Module
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Dynamic door control (/set_wormhole_state, /probe_door), RViz interactive
doorway cubes, /closed_doors_cloud barriers, and LiDAR auto-reopen.
================================================================================
"""

import math
import threading
import time
from typing import Dict, Optional, Set, Tuple

import rclpy
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker

from mobile_robot_msgs.srv import ProbeDoor, SetWormholeState

from mobile_robot_multimap.rviz_markers import build_closed_doors_cloud
from mobile_robot_multimap.wormhole_db import WormholeEdge


class DoorManager:
    """Handles /set_wormhole_state, /probe_door, /closed_doors_cloud, interactive cubes & auto-reopen."""

    def __init__(self, host, auto_door_detect: bool = True):
        self.host = host
        self.auto_door_detect = auto_door_detect
        self.auto_closed_edges: Set[str] = set()
        self.auto_clear_since: Dict[str, float] = {}
        with host._db_lock:
            edges = list(host.cached_edges)
        self.door_angles: Dict[str, float] = {
            f"{e.from_map}|{e.to_map}": (0.0 if e.is_open else 1.0)
            for e in edges
            if e.from_map < e.to_map
        }

        self.set_wormhole_srv = host.create_service(
            SetWormholeState,
            "/set_wormhole_state",
            self.handle_set_wormhole_state,
            callback_group=host.cb_group,
        )
        self.probe_door_srv = host.create_service(
            ProbeDoor,
            "/probe_door",
            self.handle_probe_door,
            callback_group=host.cb_group,
        )
        self.closed_doors_pub = host.create_publisher(PointCloud2, "/closed_doors_cloud", 10)
        self.interactive_server = InteractiveMarkerServer(host, "wormhole_interactive_markers")
        self.sync_interactive_door_markers()

    def is_edge_still_open(self, from_map: str, to_map: str) -> bool:
        with self.host._db_lock:
            for e in self.host.cached_edges:
                if e.from_map == from_map and e.to_map == to_map:
                    return bool(e.is_open)
        return True

    def publish_closed_doors_cloud(self) -> None:
        with self.host._db_lock:
            edges = list(self.host.cached_edges)
        cloud = build_closed_doors_cloud(edges, self.host.get_clock().now().to_msg())
        self.closed_doors_pub.publish(cloud)

    def sync_interactive_door_markers(self) -> None:
        with self.host._db_lock:
            edges = list(self.host.cached_edges)
        stamp = self.host.get_clock().now().to_msg()
        for e in edges:
            if e.from_map > e.to_map:
                continue
            key = f"{e.from_map}|{e.to_map}"
            im = InteractiveMarker()
            im.header.frame_id = "map"
            im.header.stamp = stamp
            im.name = key
            im.description = ""
            im.pose.position.x = float(e.entry_x)
            im.pose.position.y = float(e.entry_y)
            im.pose.position.z = 1.35
            im.scale = 0.65

            ctrl = InteractiveMarkerControl()
            ctrl.name = "toggle_btn"
            ctrl.interaction_mode = InteractiveMarkerControl.BUTTON
            ctrl.always_visible = True

            box = Marker()
            box.type = Marker.CUBE
            box.scale.x, box.scale.y, box.scale.z = 0.48, 0.48, 0.28
            box.color.r = 0.00 if e.is_open else 0.95
            box.color.g = 0.72 if e.is_open else 0.08
            box.color.b = 0.28 if e.is_open else 0.08
            box.color.a = 0.95
            ctrl.markers.append(box)

            lbl = Marker()
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.pose.position.y = -0.48
            lbl.pose.position.z = 0.25
            lbl.scale.z = 0.34
            lbl.color.r = 0.00 if e.is_open else 0.90
            lbl.color.g = 0.52 if e.is_open else 0.05
            lbl.color.b = 0.18 if e.is_open else 0.05
            lbl.color.a = 1.0
            lbl.text = "OPEN" if e.is_open else "CLOSED"
            ctrl.markers.append(lbl)
            im.controls.append(ctrl)
            self.interactive_server.insert(im, feedback_callback=self.on_interactive_door_feedback)
        self.interactive_server.applyChanges()

    def on_interactive_door_feedback(self, fb) -> None:
        if fb.event_type != InteractiveMarkerFeedback.BUTTON_CLICK or "|" not in fb.marker_name:
            return
        from_map, to_map = fb.marker_name.split("|", 1)
        new_open = True
        updated = False
        with self.host._db_lock:
            for e in self.host.cached_edges:
                if e.from_map == from_map and e.to_map == to_map:
                    new_open = not e.is_open
                    ok, _ = self.host.db.set_wormhole_open(from_map, to_map, new_open, True)
                    if ok:
                        self.host.cached_edges = self.host.db.get_all_edges(only_open=False)
                        self.auto_closed_edges.discard(f"{from_map}|{to_map}")
                        self.auto_closed_edges.discard(f"{to_map}|{from_map}")
                        self.auto_clear_since.pop(f"{from_map}|{to_map}", None)
                        self.auto_clear_since.pop(f"{to_map}|{from_map}", None)
                        updated = True
                    break
        if updated:
            self.host.get_logger().info(
                f"[RViz Interactive Door] Clicked '{from_map} <-> {to_map}' -> marked {'OPEN' if new_open else 'CLOSED'}"
            )
            self.publish_closed_doors_cloud()
            self.host._publish_current_map_and_markers()
            self.sync_interactive_door_markers()
            if new_open:
                threading.Thread(target=self.host._clear_costmaps, daemon=True).start()

    def handle_set_wormhole_state(self, req, res):
        with self.host._db_lock:
            ok, msg = self.host.db.set_wormhole_open(req.from_map, req.to_map, req.is_open, req.bidirectional)
            if ok:
                self.host.cached_edges = self.host.db.get_all_edges(only_open=False)
                self.auto_closed_edges.discard(f"{req.from_map}|{req.to_map}")
                self.auto_clear_since.pop(f"{req.from_map}|{req.to_map}", None)
                if req.bidirectional:
                    self.auto_closed_edges.discard(f"{req.to_map}|{req.from_map}")
                    self.auto_clear_since.pop(f"{req.to_map}|{req.from_map}", None)
        res.success = ok
        res.message = msg
        if ok:
            self.host.get_logger().info(f"[Dynamic Door] {msg}")
            self.publish_closed_doors_cloud()
            self.host._publish_current_map_and_markers()
            self.sync_interactive_door_markers()
            if req.is_open:
                threading.Thread(target=self.host._clear_costmaps, daemon=True).start()
        else:
            self.host.get_logger().warn(f"[Dynamic Door] Failed: {msg}")
        return res

    def probe_door_with_scan(self, edge: WormholeEdge) -> Tuple[bool, float, int]:
        scan = self.host._get_latest_scan()
        if scan is None:
            return False, 10.0, 0
        try:
            frame = scan.header.frame_id or "lidar_link"
            tf = self.host.tf_buffer.lookup_transform("map", frame, rclpy.time.Time())
        except Exception:
            return False, 10.0, 0

        sx = tf.transform.translation.x
        sy = tf.transform.translation.y
        q = tf.transform.rotation
        syaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ux = math.cos(edge.entry_yaw)
        uy = math.sin(edge.entry_yaw)
        tx, ty = -uy, ux

        hits = 0
        min_clr = 10.0
        min_lat = 10.0
        max_lat = -10.0
        r_min = max(0.18, float(scan.range_min))
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < r_min or r > scan.range_max:
                continue
            ang = syaw + scan.angle_min + i * scan.angle_increment
            px = sx + r * math.cos(ang)
            py = sy + r * math.sin(ang)
            dx = px - edge.entry_x
            dy = py - edge.entry_y
            d_along = dx * ux + dy * uy
            d_lat = dx * tx + dy * ty
            if abs(d_along) <= 0.45 and abs(d_lat) <= 0.65:
                hits += 1
                min_clr = min(min_clr, float(r))
                min_lat = min(min_lat, d_lat)
                max_lat = max(max_lat, d_lat)
        return (hits >= 4) and ((max_lat - min_lat) >= 0.25), min_clr, hits

    def is_doorway_visibly_clear_with_scan(self, edge: WormholeEdge) -> bool:
        blocked, _, hits = self.probe_door_with_scan(edge)
        if blocked or hits > 0:
            return False
        scan = self.host._get_latest_scan()
        if scan is None:
            return False
        try:
            frame = scan.header.frame_id or "lidar_link"
            tf = self.host.tf_buffer.lookup_transform("map", frame, rclpy.time.Time())
        except Exception:
            return False

        sx = tf.transform.translation.x
        sy = tf.transform.translation.y
        q = tf.transform.rotation
        syaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        vx = edge.entry_x - sx
        vy = edge.entry_y - sy
        dist_door = math.hypot(vx, vy)
        if dist_door < 0.35 or dist_door > 6.5:
            return False

        through_rays = 0
        r_min = max(0.18, float(scan.range_min))
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < r_min:
                continue
            ang = syaw + scan.angle_min + i * scan.angle_increment
            rx_dir = math.cos(ang)
            ry_dir = math.sin(ang)
            proj = vx * rx_dir + vy * ry_dir
            perp = abs(vx * (-ry_dir) + vy * rx_dir)
            if proj > 0.30 and perp <= 0.45 and float(r) >= dist_door + 0.45:
                through_rays += 1
                if through_rays >= 3:
                    return True
        return False

    def handle_probe_door(self, req, res):
        target_edge: Optional[WormholeEdge] = None
        with self.host._db_lock:
            for e in self.host.cached_edges:
                if (e.from_map == req.from_map and e.to_map == req.to_map) or (
                    not req.from_map and e.from_map == self.host.current_map and e.to_map == req.to_map
                ):
                    target_edge = e
                    break
        if target_edge is None:
            res.success = False
            res.is_open = False
            res.min_clearance = 0.0
            res.message = f"No matching wormhole edge for '{req.from_map} -> {req.to_map}'"
            return res

        blocked, min_clr, hits = self.probe_door_with_scan(target_edge)
        new_open = not blocked
        with self.host._db_lock:
            self.host.db.set_wormhole_open(target_edge.from_map, target_edge.to_map, new_open, True)
            self.host.cached_edges = self.host.db.get_all_edges(only_open=False)
            self.auto_closed_edges.discard(f"{target_edge.from_map}|{target_edge.to_map}")
            self.auto_closed_edges.discard(f"{target_edge.to_map}|{target_edge.from_map}")
            self.auto_clear_since.pop(f"{target_edge.from_map}|{target_edge.to_map}", None)
            self.auto_clear_since.pop(f"{target_edge.to_map}|{target_edge.from_map}", None)
        self.publish_closed_doors_cloud()
        self.host._publish_current_map_and_markers()
        self.sync_interactive_door_markers()
        if new_open:
            threading.Thread(target=self.host._clear_costmaps, daemon=True).start()

        res.success = True
        res.is_open = new_open
        res.min_clearance = float(min_clr)
        res.message = (
            f"Doorway '{target_edge.from_map} <-> {target_edge.to_map}' blocked on LiDAR ({hits} hits, min={min_clr:.2f}m) -> marked CLOSED"
            if blocked
            else f"Doorway '{target_edge.from_map} <-> {target_edge.to_map}' clear on LiDAR -> marked OPEN"
        )
        self.host.get_logger().info(f"[Probe Door] {res.message}")
        return res

    def mark_auto_closed(self, edge: WormholeEdge) -> None:
        with self.host._db_lock:
            self.host.db.set_wormhole_open(edge.from_map, edge.to_map, False, True)
            self.host.cached_edges = self.host.db.get_all_edges(only_open=False)
            self.auto_closed_edges.add(f"{edge.from_map}|{edge.to_map}")
            self.auto_closed_edges.add(f"{edge.to_map}|{edge.from_map}")
        self.publish_closed_doors_cloud()
        self.host._publish_current_map_and_markers()
        self.sync_interactive_door_markers()

    def check_blocked_during_approach(
        self, edge: WormholeEdge, trigger_radius: float, dist_to_entry: float,
        blocked_since: Optional[float], status_cb
    ) -> Tuple[bool, Optional[float]]:
        if not self.auto_door_detect or not (trigger_radius < dist_to_entry <= 6.0):
            return False, blocked_since
        blocked, min_clr, hits = self.probe_door_with_scan(edge)
        if blocked:
            now = time.monotonic()
            if blocked_since is None:
                return False, now
            if (now - blocked_since) >= 1.5:
                self.host.get_logger().warn(
                    f"[AUTO-DOOR DETECT] LiDAR confirms '{edge.from_map} <-> {edge.to_map}' physically blocked "
                    f"({hits} hits, min={min_clr:.2f}m) -> auto-closing & replanning!"
                )
                self.mark_auto_closed(edge)
                if status_cb:
                    status_cb(
                        "AUTO-DOOR DETECT: Physical door closed -> replanning!",
                        0.0, self.host._current_battery_pct(),
                    )
                return True, blocked_since
            return False, blocked_since
        return False, None

    def check_blocked_after_failure(self, edge: WormholeEdge, dist_to_entry: float) -> bool:
        if not self.auto_door_detect or dist_to_entry > 6.5:
            return False
        blocked, _min_clr, hits = self.probe_door_with_scan(edge)
        if blocked:
            self.host.get_logger().warn(
                f"[AUTO-DOOR DETECT] Nav2 failed at '{edge.from_map} <-> {edge.to_map}' "
                f"with LiDAR blockage ({hits} hits) -> closing & replanning!"
            )
            self.mark_auto_closed(edge)
            return True
        return False

    def check_auto_reopen(self, rx: float, ry: float, edges) -> None:
        if not self.auto_door_detect:
            return
        with self.host._db_lock:
            auto_closed = set(self.auto_closed_edges)
        if not auto_closed:
            return
        now = time.monotonic()
        for edge in edges:
            if edge.is_open or edge.from_map != self.host.current_map:
                continue
            key = f"{edge.from_map}|{edge.to_map}"
            if key not in auto_closed:
                continue
            dist_door = math.hypot(rx - edge.entry_x, ry - edge.entry_y)
            if dist_door <= 6.5 and self.is_doorway_visibly_clear_with_scan(edge):
                if key not in self.auto_clear_since:
                    self.auto_clear_since[key] = now
                elif (now - self.auto_clear_since[key]) >= 1.5:
                    self.host.get_logger().info(
                        f"[AUTO-DOOR DETECT] LiDAR confirms '{edge.from_map} <-> {edge.to_map}' is physically clear again -> auto-reopening!"
                    )
                    with self.host._db_lock:
                        self.host.db.set_wormhole_open(edge.from_map, edge.to_map, True, True)
                        self.host.cached_edges = self.host.db.get_all_edges(only_open=False)
                        self.auto_closed_edges.discard(f"{edge.from_map}|{edge.to_map}")
                        self.auto_closed_edges.discard(f"{edge.to_map}|{edge.from_map}")
                    self.auto_clear_since.pop(key, None)
                    self.publish_closed_doors_cloud()
                    self.host._publish_current_map_and_markers()
                    self.sync_interactive_door_markers()
                    threading.Thread(target=self.host._clear_costmaps, daemon=True).start()
                    break
            else:
                self.auto_clear_since.pop(key, None)

    def wait_at_closed_door(self, target_map: str, target_pose, status_cb, is_canceled) -> Tuple[bool, bool, str]:
        pose = self.host._get_robot_pose()
        rx, ry = (pose[0], pose[1]) if pose else (0.0, 0.0)
        with self.host._db_lock:
            any_path, _ = self.host.db.find_shortest_path(
                self.host.current_map, target_map, rx, ry,
                target_pose.pose.position.x, target_pose.pose.position.y, only_open=False
            )
        if not any_path:
            return False, False, f"No wormhole path found from '{self.host.current_map}' to '{target_map}'."

        wait_edge = any_path[0]
        dist_to_door = math.hypot(rx - wait_edge.entry_x, ry - wait_edge.entry_y)
        wait_msg = f"Door '{wait_edge.from_map} <-> {wait_edge.to_map}' CLOSED -> waiting near doorway until opened"

        def has_open_path() -> bool:
            p = self.host._get_robot_pose()
            px, py = (p[0], p[1]) if p else (0.0, 0.0)
            with self.host._db_lock:
                op, _ = self.host.db.find_shortest_path(
                    self.host.current_map, target_map, px, py,
                    target_pose.pose.position.x, target_pose.pose.position.y, only_open=True
                )
            return bool(op)

        self.host.get_logger().warn(
            f"[WAIT-AT-DOOR] Path to '{target_map}' blocked by closed door "
            f"'{wait_edge.from_map} <-> {wait_edge.to_map}' -> approaching doorway & waiting..."
        )

        if dist_to_door > 1.20 and self.host.nav2_client.wait_for_server(timeout_sec=2.0):
            wx = wait_edge.entry_x - 0.85 * math.cos(wait_edge.entry_yaw)
            wy = wait_edge.entry_y - 0.85 * math.sin(wait_edge.entry_yaw)
            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = self.host._make_pose_stamped(wx, wy, wait_edge.entry_yaw)

            def on_fb(fb_msg):
                if status_cb:
                    status_cb(wait_msg, fb_msg.feedback.distance_remaining, self.host._current_battery_pct())

            send_fut = self.host.nav2_client.send_goal_async(nav_goal, feedback_callback=on_fb)
            while rclpy.ok() and not send_fut.done():
                if is_canceled():
                    return False, True, "Canceled"
                if has_open_path():
                    break
                time.sleep(0.05)
            nav_handle = send_fut.result() if send_fut.done() else None
            if nav_handle and nav_handle.accepted:
                res_fut = nav_handle.get_result_async()
                while rclpy.ok() and not res_fut.done():
                    if is_canceled():
                        self.host._cancel_nav2_and_wait(nav_handle, res_fut)
                        return False, True, "Canceled"
                    if has_open_path():
                        self.host._cancel_nav2_and_wait(nav_handle, res_fut)
                        self.publish_closed_doors_cloud()
                        self.host._clear_costmaps()
                        time.sleep(0.25)
                        self.host.get_logger().info(
                            f"[WAIT-AT-DOOR] Door reopened during approach! Resuming route to '{target_map}'."
                        )
                        return True, False, ""
                    if self.host._is_low_battery_detour_active():
                        self.host._cancel_nav2_and_wait(nav_handle, res_fut)
                        ok_d, can_d, err_d = self.host._detour_and_charge(status_cb, is_canceled)
                        if not ok_d:
                            return False, can_d, err_d
                        return self.host._should_auto_resume_after_charge(), False, ""
                    time.sleep(0.05)

        while rclpy.ok():
            if is_canceled():
                return False, True, "Canceled"
            wait_res = self.host._wait_for_battery_swap_if_depleted(status_cb, is_canceled, f"door wait -> {target_map}")
            if wait_res == "canceled":
                return False, True, "Canceled"
            if wait_res != "resumed":
                return False, False, "Failed waiting for battery swap."
            if self.host._is_low_battery_detour_active():
                ok_d, can_d, err_d = self.host._detour_and_charge(status_cb, is_canceled)
                if not ok_d:
                    return False, can_d, err_d
                if not self.host._should_auto_resume_after_charge():
                    return False, False, "Docked on low battery while waiting at closed door."
                return True, False, ""
            if has_open_path():
                self.publish_closed_doors_cloud()
                self.host._clear_costmaps()
                time.sleep(0.25)
                self.host.get_logger().info(
                    f"[WAIT-AT-DOOR] Door '{wait_edge.from_map} <-> {wait_edge.to_map}' opened! Resuming route to '{target_map}'."
                )
                return True, False, ""
            if status_cb:
                p = self.host._get_robot_pose()
                px, py = (p[0], p[1]) if p else (0.0, 0.0)
                rem = math.hypot(px - wait_edge.entry_x, py - wait_edge.entry_y)
                status_cb(wait_msg, rem, self.host._current_battery_pct())
            time.sleep(0.2)
        return False, False, "ROS shutting down"
