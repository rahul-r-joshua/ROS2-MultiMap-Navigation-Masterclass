#!/usr/bin/env python3
"""
================================================================================
Milestone 5 — Python MultiMapNavigator Action Server
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Distance-weighted Dijkstra routing across open SQLite wormholes,
semantic location lookup, /navigate_to_pose + /goal_pose RViz bridge,
live max_speed dynamic reconfigure, and 5 Hz Auto-Wormhole map switching.
================================================================================
"""

import math
import os
import threading
import time
from typing import Optional, Tuple

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import SetParameters

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Quaternion
from mobile_robot_msgs.action import MultiMapNavigate
from mobile_robot_multimap.rviz_markers import build_wormhole_markers
from mobile_robot_multimap.wormhole_db import WormholeDatabase, WormholeEdge
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap, LoadMap
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

try:
    from mobile_robot_multimap.door_manager import DoorManager
except ImportError:
    DoorManager = None

try:
    from mobile_robot_multimap.zone_manager import ZoneManager
except ImportError:
    ZoneManager = None

try:
    from mobile_robot_multimap.battery_guard import BatteryGuard
except ImportError:
    BatteryGuard = None

try:
    from mobile_robot_multimap.patrol_manager import PatrolManager
except ImportError:
    PatrolManager = None


def quat_to_yaw(q: Quaternion) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MultiMapNavigatorPy(Node):
    def __init__(self):
        super().__init__("multi_map_navigator")
        self.cb_group = ReentrantCallbackGroup()

        db_path = self.declare_parameter("database_path", "").value
        self.maps_dir = self.declare_parameter("maps_directory", "").value
        self.current_map = self.declare_parameter("initial_map", "hall").value
        self.bt_nav_action_name = self.declare_parameter(
            "bt_nav_action_name", "/bt_navigator/navigate_to_pose"
        ).value
        self.auto_wormhole_switch = bool(self.declare_parameter("auto_wormhole_switch", True).value)
        self.auto_door_detect = bool(self.declare_parameter("auto_door_detect", True).value)
        self.full_runtime_minutes = float(self.declare_parameter("full_runtime_minutes", 7.0).value)
        self.charge_time_seconds = float(self.declare_parameter("charge_time_seconds", 30.0).value)
        self.low_battery_threshold = float(self.declare_parameter("low_battery_threshold", 15.0).value)
        self.dock_resume_threshold = float(self.declare_parameter("dock_resume_threshold", 95.0).value)
        self.safety_margin_pct = float(self.declare_parameter("safety_margin_pct", 5.0).value)
        self.max_speed = max(0.05, min(1.0, float(self.declare_parameter("max_speed", 0.35).value)))
        self.user_max_speed = self.max_speed
        self.robot_nominal_speed = float(self.declare_parameter("robot_nominal_speed", self.max_speed).value)
        self.auto_resume_after_charge = bool(self.declare_parameter("auto_resume_after_charge", True).value)
        self.reset_doors_on_startup = bool(self.declare_parameter("reset_doors_on_startup", True).value)
        self.reset_zones_on_startup = bool(self.declare_parameter("reset_zones_on_startup", True).value)
        self.force_goal_param = bool(self.declare_parameter("force_goal", False).value)

        if not db_path or not self.maps_dir:
            raise RuntimeError("Both 'database_path' and 'maps_directory' parameters must be set.")

        self.db = WormholeDatabase(db_path)
        if not self.db.open_ok:
            raise RuntimeError(f"Failed to open SQLite DB '{db_path}': {self.db.last_error}")

        if self.reset_doors_on_startup:
            if self.db.reset_all_doors_open():
                self.get_logger().info("Reset all wormhole doors to OPEN on startup.")
            else:
                self.get_logger().warn(f"Failed resetting doors on startup: {self.db.last_error}")
        if self.reset_zones_on_startup:
            if self.db.reset_default_zones():
                self.get_logger().info(
                    "[Startup] Cleared session zones & disabled default zones (set reset_zones_on_startup:=false to persist)."
                )
            else:
                self.get_logger().warn(f"Failed resetting zones on startup: {self.db.last_error}")

        self._db_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._worker_lock = threading.Lock()
        self._scan_lock = threading.Lock()
        self._marker_lock = threading.Lock()
        self._latest_scan = None
        self._preempt_requested = False
        self.cached_edges = self.db.get_all_edges(only_open=False)
        self.cached_zones = self.db.get_all_zones(only_enabled=False)
        self._cleared_legacy_markers = False
        self._marker_tick_div = 10
        self._last_marker_sig = ""
        self._cloud_tick_div = 0
        self._goal_active = False
        self._switching_map = False

        self.add_on_set_parameters_callback(self._on_param_change)

        self.nav2_client = ActionClient(self, NavigateToPose, self.bt_nav_action_name, callback_group=self.cb_group)
        self.self_client = ActionClient(self, MultiMapNavigate, "multi_map_navigate", callback_group=self.cb_group)
        self.load_map_client = self.create_client(LoadMap, "/map_server/load_map", callback_group=self.cb_group)
        self.clear_global_client = self.create_client(
            ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap", callback_group=self.cb_group
        )
        self.clear_local_client = self.create_client(
            ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap", callback_group=self.cb_group
        )
        self.controller_param_client = self.create_client(
            SetParameters, "/controller_server/set_parameters", callback_group=self.cb_group
        )
        self.diff_drive_param_client = self.create_client(
            SetParameters, "/diff_drive_controller/set_parameters", callback_group=self.cb_group
        )

        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data, callback_group=self.cb_group)
        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal_pose_bridge, 10, callback_group=self.cb_group)

        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.current_map_pub = self.create_publisher(String, "/current_map", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/wormhole_markers", 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.battery_guard = BatteryGuard(self) if BatteryGuard is not None else None
        self.door_mgr = DoorManager(self, auto_door_detect=self.auto_door_detect) if DoorManager is not None else None
        self.zone_mgr = ZoneManager(self) if ZoneManager is not None else None
        self.patrol_mgr = PatrolManager(self) if PatrolManager is not None else None

        self.action_server = ActionServer(
            self,
            MultiMapNavigate,
            "multi_map_navigate",
            execute_callback=self.execute_goal,
            goal_callback=self.handle_goal,
            cancel_callback=self.handle_cancel,
            callback_group=self.cb_group,
        )
        self.nav2_proxy_server = ActionServer(
            self,
            NavigateToPose,
            "navigate_to_pose",
            execute_callback=self.execute_nav2_proxy_goal,
            goal_callback=self.handle_nav2_proxy_goal,
            cancel_callback=self.handle_nav2_proxy_cancel,
            callback_group=self.cb_group,
        )

        self.create_timer(0.1, self._publish_current_map_and_markers, callback_group=self.cb_group)
        self.create_timer(0.2, self._auto_wormhole_monitor, callback_group=self.cb_group)
        threading.Thread(target=self._apply_max_speed, args=(self.max_speed, True), daemon=True).start()

        self.get_logger().info(
            f"MultiMapNavigator (Python Modular Dijkstra) ready | map='{self.current_map}', "
            f"max_speed={self.max_speed:.2f}m/s | modules="
            f"[doors={'on' if self.door_mgr else 'off'}, zones={'on' if self.zone_mgr else 'off'}, "
            f"battery={'on' if self.battery_guard else 'off'}, patrol={'on' if self.patrol_mgr else 'off'}]"
        )

    def _apply_max_speed(self, speed: float, wait_long: bool = False, update_user_speed: bool = True) -> None:
        clamped = max(0.05, min(1.0, float(speed)))
        self.max_speed = clamped
        if update_user_speed:
            self.user_max_speed = clamped
        self.robot_nominal_speed = clamped

        timeout = 2.0 if wait_long else 0.3
        if self.diff_drive_param_client.wait_for_service(timeout_sec=timeout):
            dd_req = SetParameters.Request()
            for name, val in (
                ("linear.x.max_velocity", max(1.0, clamped)),
                ("linear.x.min_velocity", -max(1.0, clamped)),
            ):
                p = Parameter()
                p.name = name
                p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=val)
                dd_req.parameters.append(p)
            self.diff_drive_param_client.call_async(dd_req)

        if not self.controller_param_client.wait_for_service(timeout_sec=timeout):
            return
        req = SetParameters.Request()
        p = Parameter()
        p.name = "FollowPath.desired_linear_vel"
        p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=clamped)
        req.parameters.append(p)
        self.controller_param_client.call_async(req)
        self.get_logger().info(
            f"[Dynamic Speed] FollowPath.desired_linear_vel = {clamped:.2f} m/s (diff_drive limit unlocked)"
        )

    def _on_param_change(self, params) -> SetParametersResult:
        for p in params:
            if p.name == "full_runtime_minutes" and p.value > 0.0:
                self.full_runtime_minutes = float(p.value)
            elif p.name == "charge_time_seconds" and p.value > 0.0:
                self.charge_time_seconds = float(p.value)
            elif p.name == "low_battery_threshold":
                self.low_battery_threshold = float(p.value)
            elif p.name == "dock_resume_threshold":
                self.dock_resume_threshold = float(p.value)
            elif p.name == "safety_margin_pct":
                self.safety_margin_pct = float(p.value)
            elif p.name == "max_speed":
                if float(p.value) < 0.05 or float(p.value) > 1.0:
                    return SetParametersResult(successful=False, reason="max_speed must be in [0.05, 1.0] m/s")
                self.max_speed = float(p.value)
                self.user_max_speed = self.max_speed
                self.robot_nominal_speed = self.max_speed
                threading.Thread(
                    target=self._apply_max_speed, args=(self.max_speed, False, True), daemon=True
                ).start()
            elif p.name == "robot_nominal_speed" and p.value > 0.0:
                self.robot_nominal_speed = float(p.value)
            elif p.name == "auto_resume_after_charge":
                self.auto_resume_after_charge = bool(p.value)
            elif p.name == "auto_wormhole_switch":
                self.auto_wormhole_switch = bool(p.value)
            elif p.name == "auto_door_detect":
                self.auto_door_detect = bool(p.value)
                if self.door_mgr is not None:
                    self.door_mgr.auto_door_detect = self.auto_door_detect
            elif p.name == "reset_doors_on_startup":
                self.reset_doors_on_startup = bool(p.value)
            elif p.name == "reset_zones_on_startup":
                self.reset_zones_on_startup = bool(p.value)
            elif p.name == "force_goal":
                self.force_goal_param = bool(p.value)
        return SetParametersResult(successful=True)

    def _on_scan(self, msg: LaserScan) -> None:
        with self._scan_lock:
            self._latest_scan = msg

    def _get_latest_scan(self) -> Optional[LaserScan]:
        with self._scan_lock:
            return self._latest_scan

    def _current_battery_pct(self) -> float:
        return self.battery_guard.current_battery_pct() if self.battery_guard is not None else 100.0

    def _is_battery_depleted(self) -> bool:
        return self.battery_guard.is_depleted() if self.battery_guard is not None else False

    def _is_low_battery_detour_active(self) -> bool:
        return self.battery_guard.is_low_battery_detour_active() if self.battery_guard is not None else False

    def _wait_for_battery_swap_if_depleted(self, status_cb, is_canceled, phase_label: str) -> str:
        if self.battery_guard is None:
            return "resumed"
        return self.battery_guard.wait_for_battery_swap_if_depleted(status_cb, is_canceled, phase_label)

    def _detour_and_charge(self, status_cb, is_canceled) -> Tuple[bool, bool, str]:
        if self.battery_guard is None:
            return True, False, ""
        return self.battery_guard.detour_and_charge(status_cb, is_canceled)

    def _should_auto_resume_after_charge(self) -> bool:
        return self.auto_resume_after_charge

    def _on_goal_pose_bridge(self, msg: PoseStamped) -> None:
        with self._db_lock:
            target_room = self.db.find_room_at_point(msg.pose.position.x, msg.pose.position.y)
        if not target_room:
            self.get_logger().warn(
                f"[RViz /goal_pose Bridge] Point ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) outside rooms."
            )
            return
        self.get_logger().info(
            f"[RViz /goal_pose Bridge] Clicked ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) "
            f"-> room '{target_room}'; dispatching MultiMapNavigate!"
        )
        if not self.self_client.wait_for_server(timeout_sec=1.0):
            return
        g = MultiMapNavigate.Goal()
        g.target_map = target_room
        g.target_pose = msg
        if not g.target_pose.header.frame_id:
            g.target_pose.header.frame_id = "map"
        self.self_client.send_goal_async(g)

    def handle_goal(self, goal_request: MultiMapNavigate.Goal) -> GoalResponse:
        with self._db_lock:
            if goal_request.target_location:
                if (
                    not self.db.get_location(goal_request.target_location)
                    and not self.db.get_room_info(goal_request.target_location)
                ):
                    self.get_logger().warn(
                        f"Rejecting goal: unknown semantic location or room '{goal_request.target_location}'."
                    )
                    return GoalResponse.REJECT
            elif not goal_request.target_map or not self.db.room_exists(goal_request.target_map):
                self.get_logger().warn(f"Rejecting goal: unknown target_map '{goal_request.target_map}'.")
                return GoalResponse.REJECT
        with self._state_lock:
            if self._goal_active:
                self._preempt_requested = True
                self.get_logger().warn("Preempting active navigation task for incoming MultiMapNavigate goal.")
        return GoalResponse.ACCEPT

    def handle_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def execute_goal(self, goal_handle) -> MultiMapNavigate.Result:
        with self._worker_lock:
            with self._state_lock:
                self._goal_active = True
                self._preempt_requested = False
            try:
                return self._execute_goal_impl(goal_handle)
            finally:
                if self.battery_guard is not None:
                    self.battery_guard.publish_force_override(False)
                with self._state_lock:
                    self._goal_active = False

    def _is_edge_still_open(self, from_map: str, to_map: str) -> bool:
        if self.door_mgr is not None:
            return self.door_mgr.is_edge_still_open(from_map, to_map)
        with self._db_lock:
            for e in self.cached_edges:
                if e.from_map == from_map and e.to_map == to_map:
                    return e.is_open
        return False

    def _resolve_target(
        self, target_location: str, requested_map: str, requested_pose: PoseStamped
    ) -> Tuple[bool, str, PoseStamped, str, str]:
        if target_location:
            with self._db_lock:
                loc = self.db.get_location(target_location)
                room = None if loc else self.db.get_room_info(target_location)
            if loc:
                return True, loc.room_name, self._make_pose_stamped(loc.x, loc.y, loc.yaw), f"{loc.name} ({loc.room_name})", ""
            if room:
                return True, room.name, self._make_pose_stamped(room.spawn_x, room.spawn_y, 0.0), f"{room.label} ({room.name})", ""
            return False, "", PoseStamped(), "", f"Unknown target_location or room '{target_location}'"

        with self._db_lock:
            room = self.db.get_room_info(requested_map)
        if not room:
            return False, "", PoseStamped(), "", f"Unknown target_map '{requested_map}'"
        pose = requested_pose
        label = requested_map
        if (
            math.hypot(pose.pose.position.x, pose.pose.position.y) < 1e-4
            and abs(pose.pose.orientation.w) < 1e-4
        ):
            pose = self._make_pose_stamped(room.spawn_x, room.spawn_y, 0.0)
            label = f"{room.label} ({room.name})"
        if not pose.header.frame_id:
            pose.header.frame_id = "map"
        return True, requested_map, pose, label, ""

    def _execute_goal_impl(self, goal_handle) -> MultiMapNavigate.Result:
        goal = goal_handle.request
        result = MultiMapNavigate.Result()

        ok, resolved_map, resolved_pose, target_label, err = self._resolve_target(
            goal.target_location, goal.target_map, goal.target_pose
        )
        if not ok:
            result.success = False
            result.final_map = self.current_map
            result.message = err
            goal_handle.abort()
            return result

        skip_battery = (goal.target_location == "charging_dock") or (
            resolved_map == "hall"
            and math.hypot(resolved_pose.pose.position.x - 5.40, resolved_pose.pose.position.y + 1.20) <= 0.85
        )
        force_goal = bool(getattr(goal, "force_goal", False) or self.force_goal_param)
        if self.battery_guard is not None:
            self.battery_guard.publish_force_override(force_goal)
            self.battery_guard.publish_dock_approach(skip_battery)

        def status_cb(status_str: str, dist_rem: float, bat_pct: float):
            fb = MultiMapNavigate.Feedback()
            fb.current_map = self.current_map
            fb.status = status_str
            fb.distance_remaining = float(dist_rem)
            fb.battery_percentage = float(bat_pct)
            goal_handle.publish_feedback(fb)

        ok, canceled, err = self._execute_navigation_task(
            resolved_map, resolved_pose, target_label, skip_battery, force_goal,
            status_cb, lambda: goal_handle.is_cancel_requested or self._preempt_requested
        )
        if not ok:
            if canceled:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.message = "Goal canceled."
                else:
                    goal_handle.abort()
                    result.message = "Preempted by new goal."
            else:
                goal_handle.abort()
                result.message = err
                self.get_logger().error(err)
            result.success = False
            result.final_map = self.current_map
            return result

        result.success = True
        result.final_map = self.current_map
        result.message = f"Reached '{target_label}' in '{self.current_map}'."
        self.get_logger().info(result.message)
        goal_handle.succeed()
        return result

    def _execute_navigation_task(
        self,
        resolved_map: str,
        resolved_pose: PoseStamped,
        target_label: str,
        skip_battery: bool,
        force_goal: bool,
        status_cb,
        is_canceled,
    ) -> Tuple[bool, bool, str]:
        if self.battery_guard is not None:
            return self.battery_guard.execute_navigation_task(
                resolved_map, resolved_pose, target_label, skip_battery, force_goal, status_cb, is_canceled
            )
        return self._route_and_navigate(resolved_map, resolved_pose, status_cb, is_canceled)

    def _route_and_navigate(
        self, target_map: str, target_pose: PoseStamped, status_cb, is_canceled
    ) -> Tuple[bool, bool, str]:
        replan_guard = 0
        while self.current_map != target_map and replan_guard < 16:
            replan_guard += 1
            pose = self._get_robot_pose()
            rx, ry = (pose[0], pose[1]) if pose else (0.0, 0.0)
            with self._db_lock:
                path, est_dist = self.db.find_shortest_path(
                    self.current_map, target_map, rx, ry,
                    target_pose.pose.position.x, target_pose.pose.position.y,
                )
            if path:
                next_edge = path[0]
                hop_count = len(path)
            else:
                if self.door_mgr is not None:
                    with self._db_lock:
                        any_path, est_dist = self.db.find_shortest_path(
                            self.current_map, target_map, rx, ry,
                            target_pose.pose.position.x, target_pose.pose.position.y, only_open=False
                        )
                    if any_path and any_path[0].is_open:
                        next_edge = any_path[0]
                        hop_count = len(any_path)
                        self.get_logger().info(
                            f"[WAIT-AT-DOOR] Traversing open corridor '{next_edge.from_map} -> {next_edge.to_map}' "
                            f"toward closed doorway on route to '{target_map}'."
                        )
                    else:
                        ok_wait, canceled_wait, err_wait = self.door_mgr.wait_at_closed_door(
                            target_map, target_pose, status_cb, is_canceled
                        )
                        if ok_wait:
                            replan_guard = 0
                            continue
                        return False, canceled_wait, err_wait
                else:
                    return False, False, f"No open wormhole path found from '{self.current_map}' to '{target_map}'."

            self.get_logger().info(
                f"Dijkstra planned {hop_count}-hop route ({self.current_map} -> {target_map}, est_dist={est_dist:.2f}m)"
            )
            status, err = self._drive_through_wormhole(next_edge, status_cb, is_canceled)
            if status == "replan":
                self.get_logger().warn(
                    f"[MID-RUN REPLAN] Recomputing shortest open route '{self.current_map}' -> '{target_map}'..."
                )
                continue
            if status == "canceled":
                return False, True, "Canceled"
            if status != "switched":
                return False, False, err

        if self.current_map != target_map:
            return False, False, f"Exceeded maximum replanning attempts for '{target_map}'."

        final_pose = PoseStamped()
        final_pose.header = target_pose.header
        if not final_pose.header.frame_id:
            final_pose.header.frame_id = "map"
        final_pose.header.stamp = self.get_clock().now().to_msg()
        final_pose.pose = target_pose.pose
        return self._navigate_to_pose(
            final_pose, status_cb, is_canceled, f"Navigating to goal in '{self.current_map}'"
        )

    def _drive_through_wormhole(self, edge: WormholeEdge, status_cb, is_canceled) -> Tuple[str, str]:
        if not self.nav2_client.wait_for_server(timeout_sec=5.0):
            return "failed", "/navigate_to_pose action server unavailable"

        lookahead_x = edge.entry_x + 0.45 * math.cos(edge.entry_yaw)
        lookahead_y = edge.entry_y + 0.45 * math.sin(edge.entry_yaw)

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = self._make_pose_stamped(lookahead_x, lookahead_y, edge.entry_yaw)
        status_str = f"Driving continuously through wormhole ({edge.from_map} -> {edge.to_map})"

        def on_fb(fb_msg):
            if status_cb:
                status_cb(status_str, fb_msg.feedback.distance_remaining, self._current_battery_pct())

        send_fut = self.nav2_client.send_goal_async(nav_goal, feedback_callback=on_fb)
        while rclpy.ok() and not send_fut.done():
            if is_canceled():
                return "canceled", "Canceled"
            time.sleep(0.05)
        if not rclpy.ok():
            return "failed", "ROS shutting down"

        nav_handle = send_fut.result()
        if not nav_handle or not nav_handle.accepted:
            return "failed", "Nav2 rejected NavigateToPose wormhole approach goal"

        res_fut = nav_handle.get_result_async()
        trigger_radius = max(0.45, edge.overlap_radius)
        blocked_since = None

        while rclpy.ok():
            if is_canceled():
                self._cancel_nav2_and_wait(nav_handle, res_fut)
                return "canceled", "Canceled"

            if self._is_battery_depleted():
                self._cancel_nav2_and_wait(nav_handle, res_fut)
                wait_res = self._wait_for_battery_swap_if_depleted(status_cb, is_canceled, status_str)
                if wait_res == "canceled":
                    return "canceled", "Canceled"
                if wait_res == "resumed":
                    return "replan", ""
                return "failed", "Battery depleted wait aborted"

            if not self._is_edge_still_open(edge.from_map, edge.to_map):
                self.get_logger().warn(
                    f"[MID-RUN REPLAN] Door '{edge.from_map} <-> {edge.to_map}' closed mid-navigation! "
                    f"Cancelling approach and detouring!"
                )
                if status_cb:
                    status_cb("MID-RUN REPLAN: Door closed -> re-routing!", 0.0, self._current_battery_pct())
                self._cancel_nav2_and_wait(nav_handle, res_fut)
                return "replan", ""

            pose = self._get_robot_pose()
            dist_to_entry = 99.0
            if pose:
                rx, ry, ryaw = pose
                dist_to_entry = math.hypot(rx - edge.entry_x, ry - edge.entry_y)
                if dist_to_entry <= trigger_radius:
                    self.get_logger().info(
                        f"Wormhole overlap entered (dist={dist_to_entry:.2f}m <= {trigger_radius:.2f}m): "
                        f"switching '{edge.from_map}' -> '{edge.to_map}' on the fly!"
                    )
                    ok, err = self._switch_map_on_the_fly(edge, ryaw)
                    return ("switched" if ok else "failed"), err

            if self.door_mgr is not None:
                auto_replan, blocked_since = self.door_mgr.check_blocked_during_approach(
                    edge, trigger_radius, dist_to_entry, blocked_since, status_cb
                )
                if auto_replan:
                    self._cancel_nav2_and_wait(nav_handle, res_fut)
                    return "replan", ""

            if res_fut.done():
                wrapped = res_fut.result()
                if wrapped and wrapped.status == 4:
                    ok, err = self._switch_map_on_the_fly(edge, edge.entry_yaw)
                    return ("switched" if ok else "failed"), err
                if not self._is_edge_still_open(edge.from_map, edge.to_map):
                    return "replan", ""
                if self.door_mgr is not None and self.door_mgr.check_blocked_after_failure(edge, dist_to_entry):
                    return "replan", ""
                return "failed", f"Nav2 wormhole approach ended with status {wrapped.status if wrapped else -1}"

            time.sleep(0.05)

        return "failed", "ROS shutting down"

    def _cancel_nav2_and_wait(self, nav_handle, res_fut) -> None:
        cancel_fut = nav_handle.cancel_goal_async()
        deadline = time.monotonic() + 0.6
        while rclpy.ok() and (not res_fut.done() or not cancel_fut.done()) and time.monotonic() < deadline:
            time.sleep(0.03)
        time.sleep(0.15)

    def _navigate_to_pose(
        self, pose: PoseStamped, status_cb, is_canceled, phase_status: str
    ) -> Tuple[bool, bool, str]:
        if not self.nav2_client.wait_for_server(timeout_sec=5.0):
            return False, False, "/navigate_to_pose action server unavailable"

        while rclpy.ok():
            if self._is_battery_depleted():
                wait_res = self._wait_for_battery_swap_if_depleted(status_cb, is_canceled, phase_status)
                if wait_res == "canceled":
                    return False, True, "Canceled"
                if wait_res != "resumed":
                    return False, False, "Battery depleted wait aborted"

            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = PoseStamped()
            nav_goal.pose.header = pose.header
            nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
            nav_goal.pose.pose = pose.pose

            def on_fb(fb_msg):
                if status_cb:
                    status_cb(phase_status, fb_msg.feedback.distance_remaining, self._current_battery_pct())

            send_fut = self.nav2_client.send_goal_async(nav_goal, feedback_callback=on_fb)
            while rclpy.ok() and not send_fut.done():
                if is_canceled():
                    return False, True, "Canceled"
                time.sleep(0.05)
            if not rclpy.ok():
                return False, False, "ROS shutting down"

            nav_handle = send_fut.result()
            if not nav_handle or not nav_handle.accepted:
                return False, False, "Nav2 rejected NavigateToPose goal"

            res_fut = nav_handle.get_result_async()
            resumed_from_swap = False
            while rclpy.ok() and not res_fut.done():
                if is_canceled():
                    self._cancel_nav2_and_wait(nav_handle, res_fut)
                    return False, True, "Canceled"
                if self._is_battery_depleted():
                    self._cancel_nav2_and_wait(nav_handle, res_fut)
                    wait_res = self._wait_for_battery_swap_if_depleted(status_cb, is_canceled, phase_status)
                    if wait_res == "canceled":
                        return False, True, "Canceled"
                    if wait_res == "resumed":
                        resumed_from_swap = True
                        break
                    return False, False, "Battery depleted wait aborted"
                time.sleep(0.05)
            if resumed_from_swap:
                continue
            if not rclpy.ok():
                return False, False, "ROS shutting down"

            wrapped = res_fut.result()
            if wrapped and wrapped.status == 4:
                return True, False, ""
            return False, False, f"Nav2 NavigateToPose ended with status {wrapped.status if wrapped else -1}"

        return False, False, "ROS shutting down"

    def _switch_map_on_the_fly(self, edge: WormholeEdge, current_yaw: float) -> Tuple[bool, str]:
        with self._db_lock:
            yaml_name = self.db.get_room_map_yaml(edge.to_map)
        if not yaml_name:
            return False, f"Missing map_yaml entry for '{edge.to_map}'"

        full_yaml = os.path.join(self.maps_dir, yaml_name)
        if not os.path.exists(full_yaml):
            return False, f"Map YAML does not exist on disk: {full_yaml}"

        if not self.load_map_client.wait_for_service(timeout_sec=5.0):
            return False, "/map_server/load_map service unavailable"

        req = LoadMap.Request()
        req.map_url = full_yaml
        fut = self.load_map_client.call_async(req)
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not fut.done():
            return False, "Timed out waiting for /map_server/load_map"

        resp = fut.result()
        if not resp or resp.result != LoadMap.Response.RESULT_SUCCESS:
            return False, f"map_server returned LoadMap error {resp.result if resp else -1}"

        origin_shift = math.hypot(edge.target_x - edge.entry_x, edge.target_y - edge.entry_y)
        if origin_shift > 0.05:
            time.sleep(0.25)
            self._publish_initial_pose(edge.target_x, edge.target_y, current_yaw)
            time.sleep(0.65)
            self._clear_costmaps()
            time.sleep(0.50)
        else:
            time.sleep(0.35)
            self._clear_costmaps()
            time.sleep(0.40)

        self.current_map = edge.to_map
        self._publish_current_map_and_markers()
        self.get_logger().info(
            f"On-the-fly map switch '{edge.from_map}' -> '{edge.to_map}' completed (origin_shift={origin_shift:.3f}m)"
        )
        return True, ""

    def _publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
        msg.pose.covariance[0] = 0.08
        msg.pose.covariance[7] = 0.08
        msg.pose.covariance[35] = 0.05
        self.initial_pose_pub.publish(msg)

    def _clear_costmaps(self) -> None:
        for client in (self.clear_global_client, self.clear_local_client):
            if client.wait_for_service(timeout_sec=2.0):
                fut = client.call_async(ClearEntireCostmap.Request())
                deadline = time.monotonic() + 3.0
                while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
                    time.sleep(0.02)

    def _publish_current_map_and_markers(self) -> None:
        with self._marker_lock:
            msg = String()
            msg.data = self.current_map
            self.current_map_pub.publish(msg)

            self._cloud_tick_div += 1
            if self._cloud_tick_div >= 2:
                self._cloud_tick_div = 0
                if self.door_mgr is not None:
                    self.door_mgr.publish_closed_doors_cloud()
                if self.zone_mgr is not None:
                    self.zone_mgr.publish_zones_cloud()

            with self._db_lock:
                edges = list(self.cached_edges) if self.door_mgr is not None else []
                rooms = self.db.get_all_rooms()
                zones = list(self.cached_zones) if self.zone_mgr is not None else []
                dock_loc = self.db.get_location("charging_dock")

            clear_legacy = not self._cleared_legacy_markers
            self._cleared_legacy_markers = True
            door_angles = self.door_mgr.door_angles if self.door_mgr is not None else {}
            prev_angles = dict(door_angles)
            sig = f"{self.current_map}|" + "".join("1" if e.is_open else "0" for e in edges if e.from_map <= e.to_map)
            sig += "".join(
                f";{z.name}:{z.zone_type}:{len(z.vertices)}"
                for z in zones
                if z.enabled and z.room_name == self.current_map and len(z.vertices) >= 3
            )
            arr = build_wormhole_markers(
                self.current_map, rooms, edges, dock_loc,
                door_angles, self.get_clock().now().to_msg(), clear_legacy, zones=zones
            )
            animating = any(abs(door_angles.get(k, 0.0) - prev_angles.get(k, 0.0)) > 1e-6 for k in door_angles)
            self._marker_tick_div += 1
            if clear_legacy or animating or sig != self._last_marker_sig or self._marker_tick_div >= 10:
                self._last_marker_sig = sig
                self._marker_tick_div = 0
                self.marker_pub.publish(arr)

    def _auto_wormhole_monitor(self) -> None:
        pose = self._get_robot_pose()
        if not pose:
            return
        rx, ry, ryaw = pose
        if self.zone_mgr is not None:
            self.zone_mgr.update_zone_speed_throttle(rx, ry)

        with self._db_lock:
            edges = list(self.cached_edges)

        if self.door_mgr is not None:
            self.door_mgr.check_auto_reopen(rx, ry, edges)

        if not self.auto_wormhole_switch:
            return
        with self._state_lock:
            if self._goal_active or self._switching_map:
                return

        for edge in edges:
            if not edge.is_open or edge.from_map != self.current_map:
                continue
            dx = rx - edge.entry_x
            dy = ry - edge.entry_y
            ux = math.cos(edge.entry_yaw)
            uy = math.sin(edge.entry_yaw)
            forward_dist = dx * ux + dy * uy
            lateral_dist = abs(-dx * uy + dy * ux)
            if 0.15 <= forward_dist <= 0.85 and lateral_dist <= 0.85:
                with self._state_lock:
                    if self._goal_active or self._switching_map:
                        return
                    self._switching_map = True

                self.get_logger().info(
                    f"[Auto-Wormhole] Detected doorway crossing '{edge.from_map}' -> '{edge.to_map}' "
                    f"(forward={forward_dist:.2f}m); loading next map..."
                )

                def worker(e=edge, yaw=ryaw):
                    try:
                        ok, err = self._switch_map_on_the_fly(e, yaw)
                        if not ok:
                            self.get_logger().warn(f"[Auto-Wormhole] Map switch failed: {err}")
                    finally:
                        with self._state_lock:
                            self._switching_map = False

                threading.Thread(target=worker, daemon=True).start()
                return

    def handle_nav2_proxy_goal(self, goal_request: NavigateToPose.Goal) -> GoalResponse:
        gx = float(goal_request.pose.pose.position.x)
        gy = float(goal_request.pose.pose.position.y)
        with self._db_lock:
            target_room = self.db.find_room_at_point(gx, gy)
        if not target_room:
            self.get_logger().warn(f"[RViz Nav2 Goal] Rejecting ({gx:.2f}, {gy:.2f}): outside mapped rooms.")
            return GoalResponse.REJECT
        with self._state_lock:
            if self._goal_active:
                self._preempt_requested = True
                self.get_logger().info("[Preempt] New /navigate_to_pose goal -> preempting active mission.")
        return GoalResponse.ACCEPT

    def handle_nav2_proxy_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def execute_nav2_proxy_goal(self, goal_handle) -> NavigateToPose.Result:
        with self._worker_lock:
            with self._state_lock:
                self._goal_active = True
                self._preempt_requested = False
            try:
                return self._execute_nav2_proxy_impl(goal_handle)
            finally:
                with self._state_lock:
                    self._goal_active = False

    def _execute_nav2_proxy_impl(self, goal_handle) -> NavigateToPose.Result:
        goal = goal_handle.request
        result = NavigateToPose.Result()
        gx = float(goal.pose.pose.position.x)
        gy = float(goal.pose.pose.position.y)
        with self._db_lock:
            target_room = self.db.find_room_at_point(gx, gy)
            dock_loc = self.db.get_location("charging_dock")
        if not target_room:
            goal_handle.abort()
            return result

        target_pose = goal.pose
        if not target_pose.header.frame_id:
            target_pose.header.frame_id = "map"
        target_label = f"Nav2 Goal ({target_room})"
        is_dock_goal = False
        if (
            dock_loc is not None
            and target_room == dock_loc.room_name
            and math.hypot(gx - (dock_loc.x + 0.15), gy - dock_loc.y) <= 0.85
        ):
            target_pose = self._make_pose_stamped(dock_loc.x, dock_loc.y, dock_loc.yaw)
            target_label = "charging_dock"
            is_dock_goal = True
            self.get_logger().info(
                f"[RViz Nav2 Goal] Clicked ({gx:.2f}, {gy:.2f}) near charging_dock -> routing to dock ({dock_loc.x:.2f}, {dock_loc.y:.2f})!"
            )
        else:
            self.get_logger().info(
                f"[RViz Nav2 Goal] Routing across maps to ({gx:.2f}, {gy:.2f}) inside '{target_room}'."
            )

        if self.battery_guard is not None:
            self.battery_guard.publish_dock_approach(is_dock_goal)

        def status_cb(_st: str, dist_rem: float, _bat: float):
            fb = NavigateToPose.Feedback()
            rpose = self._get_robot_pose()
            if rpose is not None:
                fb.current_pose = self._make_pose_stamped(rpose[0], rpose[1], rpose[2])
            fb.distance_remaining = float(dist_rem)
            goal_handle.publish_feedback(fb)

        ok, canceled, err = self._execute_navigation_task(
            target_room,
            target_pose,
            target_label,
            is_dock_goal,
            self.force_goal_param,
            status_cb,
            lambda: goal_handle.is_cancel_requested or self._preempt_requested,
        )
        if not ok:
            if canceled and goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                self.get_logger().error(f"[RViz Nav2 Goal] Failed: {err}")
                goal_handle.abort()
            return result

        self.get_logger().info(f"[RViz Nav2 Goal] Goal succeeded -> reached '{target_label}' in '{self.current_map}'.")
        goal_handle.succeed()
        return result

    def _get_robot_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            return (
                tf.transform.translation.x,
                tf.transform.translation.y,
                quat_to_yaw(tf.transform.rotation),
            )
        except TransformException:
            return None

    def _make_pose_stamped(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        return pose


def main():
    rclpy.init()
    node = MultiMapNavigatorPy()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
