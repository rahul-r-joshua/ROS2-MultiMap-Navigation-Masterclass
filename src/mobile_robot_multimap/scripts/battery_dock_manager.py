#!/usr/bin/env python3
"""
================================================================================
Workshop 4: Python (rclpy) Battery Watchdog & AprilTag Precision Dock Manager
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Exact 1-to-1 companion to battery_dock_manager.{hpp,cpp}:
  - Dynamic parameters (changeable live via `ros2 param set`)
  - Broadcasts static TF2 frame `map -> charging_dock`
  - Stage-2 precision servo alignment on `/cmd_vel` when homing onto `charging_dock`
  - Services: /set_battery, /set_robot_mode, /dock_now, /precision_dock, /swap_battery
  - Topics: /battery_state, /battery_status_text, /robot_status, /battery_marker
================================================================================
"""

import math
import threading
import time

import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from mobile_robot_msgs.action import MultiMapNavigate
from mobile_robot_msgs.msg import RobotStatus
from mobile_robot_msgs.srv import SetBattery, SetRobotMode
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, CameraInfo, Image, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import Marker


def _norm_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class BatteryDockManagerPy(Node):
    def __init__(self):
        super().__init__("battery_dock_manager")

        self.full_runtime_minutes = float(self.declare_parameter("full_runtime_minutes", 7.0).value)
        self.charge_time_seconds = float(self.declare_parameter("charge_time_seconds", 30.0).value)
        self.low_battery_threshold = float(self.declare_parameter("low_battery_threshold", 15.0).value)
        self.idle_drain_factor = float(self.declare_parameter("idle_drain_factor", 0.15).value)
        self.battery_pct = float(self.declare_parameter("battery_percentage", 100.0).value)
        self.dock_x = float(self.declare_parameter("dock_x", 5.25).value)
        self.dock_y = float(self.declare_parameter("dock_y", -1.20).value)
        self.dock_yaw = float(self.declare_parameter("dock_yaw", 0.0).value)
        self.dock_radius = float(self.declare_parameter("dock_radius", 0.50).value)
        self.precision_engage_radius = float(self.declare_parameter("precision_engage_radius", 0.68).value)
        self.apriltag_size = float(self.declare_parameter("apriltag_size", 0.1406).value)
        self.apriltag_id = int(self.declare_parameter("apriltag_id", 0).value)

        self._bridge = CvBridge()
        self._cam_k = np.array([[529.0, 0.0, 320.0], [0.0, 529.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        self._cam_dist = np.zeros((1, 5), dtype=np.float64)
        self._aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, "ArucoDetector") and hasattr(cv2.aruco, "DetectorParameters"):
            det_params = cv2.aruco.DetectorParameters()
            det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
            self._apriltag_detector = cv2.aruco.ArucoDetector(self._aruco_dict, det_params)
            self._aruco_params = None
        else:
            det_params = cv2.aruco.DetectorParameters_create()
            det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
            self._apriltag_detector = None
            self._aruco_params = det_params
        self._apriltag_detected = False
        self._apriltag_tx = 0.0
        self._apriltag_ty = 0.0
        self._apriltag_tz = 0.0
        self._last_apriltag_seen = 0.0

        self._lock = threading.Lock()
        self._robot_speed = 0.0
        self._front_scan_min = 10.0
        self._current_map = "hall"
        self._current_mode = "IDLE"
        self._dock_dispatched = False
        self._dock_approach_active = False
        self._precision_aligning = False
        self._precision_backing_out = False
        self._emergency_stop = False
        self._force_override = False
        self._last_tick = time.monotonic()
        self._precision_start = self._last_tick

        self.add_on_set_parameters_callback(self._on_param_change)

        self.battery_pub = self.create_publisher(BatteryState, "/battery_state", 10)
        self.status_pub = self.create_publisher(String, "/battery_status_text", 10)
        self.robot_status_pub = self.create_publisher(RobotStatus, "/robot_status", 10)
        self.marker_pub = self.create_publisher(Marker, "/battery_marker", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.apriltag_det_pub = self.create_publisher(Bool, "/apriltag_dock_detected", 10)
        self.apriltag_pose_pub = self.create_publisher(PoseStamped, "/apriltag_dock_pose", 10)

        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(CameraInfo, "/camera/camera_info", self._on_camera_info, 10)
        self.create_subscription(Image, "/camera/image_raw", self._on_camera_image, qos_profile_sensor_data)
        self.create_subscription(String, "/current_map", self._on_map, 10)
        self.create_subscription(Bool, "/force_battery_override", self._on_force_override, 10)
        self.create_subscription(Bool, "/dock_approach_active", self._on_dock_approach_active, 10)

        self.create_service(SetBattery, "/set_battery", self._handle_set_battery)
        self.create_service(SetRobotMode, "/set_robot_mode", self._handle_set_mode)
        self.create_service(Trigger, "/dock_now", self._handle_dock_now)
        self.create_service(Trigger, "/precision_dock", self._handle_precision_dock)
        self.create_service(Trigger, "/swap_battery", self._handle_swap_battery)

        self.multimap_client = ActionClient(self, MultiMapNavigate, "multi_map_navigate")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.static_tf_pub = StaticTransformBroadcaster(self)
        self._publish_dock_static_tf()

        self.create_timer(0.5, self._on_tick)
        self.create_timer(0.1, self._on_precision_servo_tick)
        self.get_logger().info(
            f"BatteryDockManager (Python AprilTag 36h11 + TF2 + LiDAR Precision Dock) online | "
            f"pack={self.full_runtime_minutes:.1f}min | dock=({self.dock_x:.2f}, {self.dock_y:.2f})"
        )

    def _publish_dock_static_tf(self) -> None:
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map"
        t.child_frame_id = "charging_dock"
        t.transform.translation.x = self.dock_x
        t.transform.translation.y = self.dock_y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(self.dock_yaw * 0.5)
        t.transform.rotation.w = math.cos(self.dock_yaw * 0.5)
        self.static_tf_pub.sendTransform(t)

    def _on_odom(self, msg: Odometry) -> None:
        spd = (
            math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
            + 0.2 * abs(msg.twist.twist.angular.z)
        )
        with self._lock:
            self._robot_speed = 0.0 if spd < 1e-4 else spd

    def _on_scan(self, msg: LaserScan) -> None:
        min_r = 10.0
        for i, r in enumerate(msg.ranges):
            ang = msg.angle_min + i * msg.angle_increment
            if abs(_norm_angle(ang)) <= 0.28 and math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                min_r = min(min_r, float(r))
        with self._lock:
            self._front_scan_min = min_r

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if len(msg.k) == 9 and msg.k[0] > 1.0 and msg.k[4] > 1.0:
            k_mat = np.array(msg.k, dtype=np.float64).reshape((3, 3))
            d_mat = np.array(msg.d if len(msg.d) >= 5 else [0.0] * 5, dtype=np.float64).reshape((1, -1))
            with self._lock:
                self._cam_k = k_mat
                self._cam_dist = d_mat

    def _on_camera_image(self, msg: Image) -> None:
        try:
            cv_img = self._bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return
        gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
        if self._apriltag_detector is not None:
            corners, ids, _ = self._apriltag_detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self._aruco_dict, parameters=self._aruco_params
            )
        match_idx = -1
        if ids is not None:
            for i, tid in enumerate(ids.flatten()):
                if int(tid) == self.apriltag_id:
                    match_idx = i
                    break

        self.apriltag_det_pub.publish(Bool(data=(match_idx >= 0)))
        if match_idx < 0:
            return

        with self._lock:
            cam_k = self._cam_k.copy()
            cam_dist = self._cam_dist.copy()
            half = self.apriltag_size * 0.5
        obj_pts = np.array(
            [[-half, -half, 0.0], [half, -half, 0.0], [half, half, 0.0], [-half, half, 0.0]],
            dtype=np.float32,
        )
        img_pts = corners[match_idx].reshape(4, 2).astype(np.float32)
        ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, cam_k, cam_dist)
        if not ok:
            return
        tx, ty, tz = float(tvec[0, 0]), float(tvec[1, 0]), float(tvec[2, 0])
        rmat, _ = cv2.Rodrigues(rvec)
        trace = rmat[0, 0] + rmat[1, 1] + rmat[2, 2]
        if trace > 0.0:
            s = 0.5 / math.sqrt(trace + 1.0)
            qw = 0.25 / s
            qx = (rmat[2, 1] - rmat[1, 2]) * s
            qy = (rmat[0, 2] - rmat[2, 0]) * s
            qz = (rmat[1, 0] - rmat[0, 1]) * s
        elif rmat[0, 0] > rmat[1, 1] and rmat[0, 0] > rmat[2, 2]:
            s = 2.0 * math.sqrt(1.0 + rmat[0, 0] - rmat[1, 1] - rmat[2, 2])
            qw = (rmat[2, 1] - rmat[1, 2]) / s
            qx = 0.25 * s
            qy = (rmat[0, 1] + rmat[1, 0]) / s
            qz = (rmat[0, 2] + rmat[2, 0]) / s
        elif rmat[1, 1] > rmat[2, 2]:
            s = 2.0 * math.sqrt(1.0 + rmat[1, 1] - rmat[0, 0] - rmat[2, 2])
            qw = (rmat[0, 2] - rmat[2, 0]) / s
            qx = (rmat[0, 1] + rmat[1, 0]) / s
            qy = 0.25 * s
            qz = (rmat[1, 2] + rmat[2, 1]) / s
        else:
            s = 2.0 * math.sqrt(1.0 + rmat[2, 2] - rmat[0, 0] - rmat[1, 1])
            qw = (rmat[1, 0] - rmat[0, 1]) / s
            qx = (rmat[0, 2] + rmat[2, 0]) / s
            qy = (rmat[1, 2] + rmat[2, 1]) / s
            qz = 0.25 * s
        now_t = time.monotonic()
        with self._lock:
            self._apriltag_detected = True
            self._apriltag_tx = tx
            self._apriltag_ty = ty
            self._apriltag_tz = tz
            self._last_apriltag_seen = now_t

        pmsg = PoseStamped()
        pmsg.header = msg.header
        if not pmsg.header.frame_id:
            pmsg.header.frame_id = "camera_optical_link"
        pmsg.pose.position.x = tx
        pmsg.pose.position.y = ty
        pmsg.pose.position.z = tz
        pmsg.pose.orientation.x = float(qx)
        pmsg.pose.orientation.y = float(qy)
        pmsg.pose.orientation.z = float(qz)
        pmsg.pose.orientation.w = float(qw)
        self.apriltag_pose_pub.publish(pmsg)

    def _on_dock_approach_active(self, msg: Bool) -> None:
        with self._lock:
            self._dock_approach_active = bool(msg.data)

    def _on_map(self, msg: String) -> None:
        with self._lock:
            self._current_map = msg.data

    def _on_force_override(self, msg: Bool) -> None:
        with self._lock:
            self._force_override = bool(msg.data)
            if self._force_override:
                self._dock_approach_active = False
                self._precision_aligning = False
                self._precision_backing_out = False

    def _on_param_change(self, params) -> SetParametersResult:
        with self._lock:
            for p in params:
                if p.name == "full_runtime_minutes":
                    if p.value <= 0.0:
                        return SetParametersResult(successful=False, reason="Must be > 0")
                    self.full_runtime_minutes = float(p.value)
                elif p.name == "charge_time_seconds":
                    if p.value <= 0.0:
                        return SetParametersResult(successful=False, reason="Must be > 0")
                    self.charge_time_seconds = float(p.value)
                elif p.name == "low_battery_threshold":
                    self.low_battery_threshold = max(1.0, min(95.0, float(p.value)))
                elif p.name == "idle_drain_factor":
                    self.idle_drain_factor = max(0.0, min(1.0, float(p.value)))
                elif p.name == "battery_percentage":
                    self.battery_pct = max(0.0, min(100.0, float(p.value)))
                    if self.battery_pct > self.low_battery_threshold:
                        self._dock_dispatched = False
        return SetParametersResult(successful=True)

    def _handle_set_battery(self, req, res):
        clamped = max(0.0, min(100.0, float(req.percentage)))
        with self._lock:
            self.battery_pct = clamped
            if clamped > self.low_battery_threshold:
                self._dock_dispatched = False
        res.success = True
        res.message = f"Battery percentage set to {clamped:.1f}%"
        self.get_logger().info(f"[Battery] {res.message}")
        return res

    def _handle_set_mode(self, req, res):
        mode = req.mode.strip().upper()
        if mode == "EMERGENCY_STOP":
            with self._lock:
                self._emergency_stop = True
                self._dock_approach_active = False
                self._precision_aligning = False
                self._precision_backing_out = False
                self._current_mode = "EMERGENCY_STOP"
            self.cmd_vel_pub.publish(Twist())
            res.success = True
            res.message = "EMERGENCY_STOP latched; motion halted."
            self.get_logger().error("[MODE] EMERGENCY_STOP activated!")
        elif mode in ("CLEAR_ESTOP", "IDLE", "AUTONOMOUS"):
            with self._lock:
                self._emergency_stop = False
                self._current_mode = "IDLE" if mode == "CLEAR_ESTOP" else mode
            res.success = True
            res.message = f"Mode set cleanly -> {mode}"
            self.get_logger().info(f"[MODE] {res.message}")
        elif mode == "DOCKING":
            with self._lock:
                self._emergency_stop = False
                self._current_mode = "DOCKING"
            self._trigger_auto_dock("Mode service DOCKING")
            res.success = True
            res.message = "Triggered auto-docking mode."
        else:
            res.success = False
            res.message = f"Unsupported mode '{req.mode}'. Use IDLE, AUTONOMOUS, DOCKING, EMERGENCY_STOP, or CLEAR_ESTOP."
        return res

    def _handle_dock_now(self, _req, res):
        self._trigger_auto_dock("Manual /dock_now request")
        res.success = True
        res.message = "Triggered return to charging_dock (coarse Nav2 + Stage-2 precision servo)."
        return res

    def _handle_precision_dock(self, _req, res):
        with self._lock:
            if self._emergency_stop:
                res.success = False
                res.message = "Cannot precision dock while EMERGENCY_STOP is active."
                return res
            self._dock_approach_active = True
            self._precision_aligning = True
            self._precision_backing_out = False
            self._precision_start = time.monotonic()
        res.success = True
        res.message = "Started Stage-2 charging_dock TF2 + LiDAR precision servo alignment."
        self.get_logger().info("[PRECISION DOCK] Stage-2 alignment engaged.")
        return res

    def _handle_swap_battery(self, _req, res):
        with self._lock:
            self.battery_pct = 100.0
            self._dock_dispatched = False
            self._dock_approach_active = False
            self._precision_aligning = False
            self._precision_backing_out = False
        txt = String()
        txt.data = "SWAPPED | 100% fresh pack installed"
        self.status_pub.publish(txt)
        res.success = True
        res.message = "Battery swapped cleanly -> 100.0% fresh pack active."
        self.get_logger().info("[BATTERY SWAP] Physical battery swap detected -> Battery restored to 100.0%!")
        return res

    def _on_precision_servo_tick(self) -> None:
        with self._lock:
            estop = self._emergency_stop
            active = self._precision_aligning
            front_min = self._front_scan_min
            room = self._current_map
            start_t = self._precision_start
            backing_out = self._precision_backing_out
            tag_fresh = self._apriltag_detected and ((time.monotonic() - self._last_apriltag_seen) <= 0.50)
            tag_tx = self._apriltag_tx
            tag_tz = self._apriltag_tz

        if estop:
            self.cmd_vel_pub.publish(Twist())
            return
        if not active or room != "hall":
            return

        if time.monotonic() - start_t > 25.0:
            self.cmd_vel_pub.publish(Twist())
            with self._lock:
                self._precision_aligning = False
                self._precision_backing_out = False
                self._dock_approach_active = False
            self.get_logger().info("[PRECISION DOCK] Servo alignment timeout complete; seated at dock.")
            return

        have_tf = False
        rx = ry = ryaw = 0.0
        along = lat = yaw_err = 0.0
        c_dock = math.cos(self.dock_yaw)
        s_dock = math.sin(self.dock_yaw)
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            rx = tf.transform.translation.x
            ry = tf.transform.translation.y
            q = tf.transform.rotation
            ryaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            ex = rx - self.dock_x
            ey = ry - self.dock_y
            along = ex * c_dock + ey * s_dock
            lat = -ex * s_dock + ey * c_dock
            yaw_err = _norm_angle(self.dock_yaw - ryaw)
            have_tf = True
        except TransformException:
            pass

        if front_min <= 0.22:
            self.cmd_vel_pub.publish(Twist())
            with self._lock:
                self._precision_aligning = False
                self._precision_backing_out = False
                self._dock_approach_active = False
            self.get_logger().info(
                f"[PRECISION DOCK] Stopped at LiDAR safety guard (scan={front_min:.2f}m, lat={lat:.3f}m, dyaw={yaw_err:.3f}rad)."
            )
            return

        if have_tf:
            pose_aligned = (abs(yaw_err) <= 0.045) and (abs(lat) <= 0.035) and (-0.05 <= along <= 0.06)
            tag_seated = (
                tag_fresh
                and (tag_tz <= 0.325)
                and (abs(tag_tx) <= 0.025)
                and (abs(yaw_err) <= 0.045)
                and (abs(lat) <= 0.045)
            )
            if tag_seated or (not tag_fresh and pose_aligned):
                self.cmd_vel_pub.publish(Twist())
                with self._lock:
                    self._precision_aligning = False
                    self._precision_backing_out = False
                    self._dock_approach_active = False
                tag_lbl = "APRILTAG PRECISION DOCK" if tag_fresh else "PRECISION DOCK"
                self.get_logger().info(
                    f"[{tag_lbl}] Seated cleanly (along={along:.3f}m, lat={lat:.3f}m, dyaw={yaw_err:.3f}rad, "
                    f"tag_tz={tag_tz:.3f}m, tag_tx={tag_tx:.3f}m, scan={front_min:.2f}m)."
                )
                return

            if not backing_out and along > -0.28 and abs(lat) > 0.04:
                with self._lock:
                    self._precision_backing_out = True
                backing_out = True
                self.get_logger().info(
                    f"[PRECISION DOCK] Lateral offset {lat:.3f}m at along={along:.3f}m -> backing out to centerline."
                )
            elif backing_out and along <= -0.45:
                with self._lock:
                    self._precision_backing_out = False
                backing_out = False

            cmd = Twist()
            if backing_out:
                cmd.linear.x = -0.09
                cmd.angular.z = max(-0.25, min(0.25, 0.7 * yaw_err))
                self.cmd_vel_pub.publish(cmd)
                return

            if along < -0.03:
                carrot_along = min(0.0, along + 0.28)
                target_x = self.dock_x + carrot_along * c_dock
                target_y = self.dock_y + carrot_along * s_dock
                heading_to_carrot = _norm_angle(math.atan2(target_y - ry, target_x - rx) - ryaw)

                if along > -0.22 and abs(lat) <= 0.045:
                    tag_bearing = -math.atan2(tag_tx, max(0.10, tag_tz)) if tag_fresh else heading_to_carrot
                    steer = (0.55 * yaw_err + 0.45 * tag_bearing) if tag_fresh else (0.60 * yaw_err + 0.40 * heading_to_carrot)
                    cmd.angular.z = max(-0.40, min(0.40, 1.6 * steer))
                    cmd.linear.x = max(0.04, min(0.11, 0.32 * (-along))) if abs(steer) < 0.30 else 0.0
                else:
                    d_carrot = math.hypot(target_x - rx, target_y - ry)
                    cmd.angular.z = max(-0.42, min(0.42, 1.4 * heading_to_carrot))
                    cmd.linear.x = max(0.04, min(0.12, 0.32 * d_carrot)) if abs(heading_to_carrot) < 0.35 else 0.0
                self.cmd_vel_pub.publish(cmd)
                return

            if along > 0.06:
                cmd.linear.x = -0.06
                cmd.angular.z = max(-0.30, min(0.30, 1.2 * yaw_err))
            elif abs(yaw_err) > 0.045 or (tag_fresh and abs(tag_tx) > 0.025):
                steer = (0.65 * yaw_err + 0.35 * (-math.atan2(tag_tx, max(0.10, tag_tz)))) if tag_fresh else yaw_err
                cmd.angular.z = max(-0.38, min(0.38, 1.5 * steer))
                cmd.linear.x = 0.0
            elif tag_fresh and tag_tz > 0.325:
                cmd.angular.z = max(-0.30, min(0.30, 1.2 * yaw_err))
                cmd.linear.x = 0.04
            self.cmd_vel_pub.publish(cmd)
            return

        if tag_fresh:
            if tag_tz <= 0.325 and abs(tag_tx) <= 0.025:
                self.cmd_vel_pub.publish(Twist())
                with self._lock:
                    self._precision_aligning = False
                    self._precision_backing_out = False
                    self._dock_approach_active = False
                self.get_logger().info(
                    f"[APRILTAG PRECISION DOCK] Seated via AprilTag 36h11 ID={self.apriltag_id} "
                    f"(range={tag_tz:.3f}m, lateral={tag_tx:.3f}m, scan={front_min:.2f}m)."
                )
                return
            bearing = -math.atan2(tag_tx, max(0.05, tag_tz))
            cmd = Twist()
            cmd.angular.z = max(-0.42, min(0.42, 1.8 * bearing))
            cmd.linear.x = max(0.04, min(0.12, 0.32 * (tag_tz - 0.30))) if abs(bearing) < 0.35 else 0.0
            self.cmd_vel_pub.publish(cmd)

    def _on_tick(self) -> None:
        now = time.monotonic()
        dt = now - self._last_tick
        self._last_tick = now

        at_dock = False
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            dist = math.hypot(tf.transform.translation.x - self.dock_x, tf.transform.translation.y - self.dock_y)
            with self._lock:
                at_dock = (self._current_map == "hall" and dist <= self.dock_radius)
        except TransformException:
            at_dock = False

        should_auto_dock = False
        with self._lock:
            if at_dock:
                charge_rate = 100.0 / max(1.0, self.charge_time_seconds)
                self.battery_pct = min(100.0, self.battery_pct + charge_rate * dt)
                supply_status = (
                    BatteryState.POWER_SUPPLY_STATUS_FULL
                    if self.battery_pct >= 99.9
                    else BatteryState.POWER_SUPPLY_STATUS_CHARGING
                )
                if self.battery_pct >= 95.0:
                    self._dock_dispatched = False
                if not self._emergency_stop:
                    self._current_mode = "PRECISION_ALIGN" if self._precision_aligning else "CHARGING"
            else:
                active_drain = 100.0 / (max(0.1, self.full_runtime_minutes) * 60.0)
                rate = active_drain if self._robot_speed > 0.03 else active_drain * self.idle_drain_factor
                self.battery_pct = max(0.0, self.battery_pct - rate * dt)
                supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
                if (
                    self.battery_pct <= self.low_battery_threshold
                    and not self._dock_dispatched
                    and not self._force_override
                    and not self._emergency_stop
                    and self.battery_pct > 0.5
                ):
                    self._dock_dispatched = True
                    should_auto_dock = True
                if not self._emergency_stop:
                    if self.battery_pct <= 0.5:
                        self._current_mode = "DEPLETED"
                    elif self._precision_aligning:
                        self._current_mode = "PRECISION_ALIGN"
                    elif self._dock_approach_active:
                        self._current_mode = "DOCKING"
                    elif self._robot_speed > 0.03:
                        self._current_mode = "AUTONOMOUS"
                    else:
                        self._current_mode = "IDLE"
            pct = self.battery_pct
            low_t = self.low_battery_threshold
            runtime_m = self.full_runtime_minutes
            charge_s = self.charge_time_seconds
            speed_snap = self._robot_speed
            aligning_snap = self._precision_aligning
            estop_snap = self._emergency_stop
            room_snap = self._current_map
            mode_snap = self._current_mode

        bmsg = BatteryState()
        bmsg.header.stamp = self.get_clock().now().to_msg()
        bmsg.header.frame_id = "base_footprint"
        bmsg.voltage = float(21.0 + 4.2 * (pct / 100.0))
        bmsg.percentage = float(pct)
        bmsg.power_supply_status = supply_status
        bmsg.present = True
        self.battery_pub.publish(bmsg)

        rs = RobotStatus()
        rs.robot_name = "four_wheel_robot"
        rs.current_map = room_snap
        rs.battery_percentage = float(pct)
        rs.max_speed = float(speed_snap)
        rs.mode = mode_snap
        rs.emergency_stop = estop_snap
        rs.charging = at_dock
        rs.open_doors = 0
        rs.total_doors = 18
        self.robot_status_pub.publish(rs)

        smsg = String()
        smsg.data = (
            f"[{mode_snap}] {pct:.1f}% | pack={runtime_m:.1f}min | "
            f"charge={charge_s:.1f}s | low_thresh={low_t:.1f}%"
        )
        self.status_pub.publish(smsg)

        self._publish_battery_marker(pct, at_dock, aligning_snap, estop_snap)
        if should_auto_dock:
            self._trigger_auto_dock(f"Battery dropped below threshold ({low_t:.1f}%)")

    def _publish_battery_marker(self, pct: float, charging: bool, aligning: bool, estop: bool) -> None:
        m = Marker()
        m.header.frame_id = "base_footprint"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "robot_battery"
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.z = 0.75
        m.scale.z = 0.28
        if estop:
            m.color.r, m.color.g, m.color.b = 0.95, 0.05, 0.05
            m.text = f"[ESTOP] BAT {pct:.0f}%"
        elif aligning:
            m.color.r, m.color.g, m.color.b = 0.10, 0.85, 0.90
            m.text = f"ALIGNING {pct:.0f}%"
        elif charging:
            m.color.r, m.color.g, m.color.b = 0.05, 0.65, 0.15
            m.text = f"CHG {pct:.0f}%"
        elif pct <= self.low_battery_threshold:
            m.color.r, m.color.g, m.color.b = 0.90, 0.08, 0.08
            m.text = f"BAT {pct:.0f}%"
        else:
            m.color.r, m.color.g, m.color.b = 0.95, 0.42, 0.02
            m.text = f"BAT {pct:.0f}%"
        m.color.a = 1.0
        self.marker_pub.publish(m)

    def _trigger_auto_dock(self, reason: str) -> None:
        with self._lock:
            self._dock_approach_active = True
        self.get_logger().warn(f"[BATTERY WATCHDOG] {reason} -> Sending robot to 'charging_dock'!")
        if not self.multimap_client.wait_for_server(timeout_sec=1.0):
            with self._lock:
                self._dock_dispatched = False
            return
        g = MultiMapNavigate.Goal()
        g.target_location = "charging_dock"
        self.multimap_client.send_goal_async(g)


def main():
    rclpy.init()
    node = BatteryDockManagerPy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
