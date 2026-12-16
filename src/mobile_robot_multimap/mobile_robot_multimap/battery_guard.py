"""
================================================================================
Milestone 9 — Python BatteryGuard Module
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Navigator-side round-trip battery check, charging_dock detour & recharge
wait, Stage-2 /precision_dock coordination, --force, and /swap_battery.
================================================================================
"""

import math
import threading
import time
from typing import Tuple

import rclpy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from mobile_robot_msgs.msg import RobotStatus


class BatteryGuard:
    """Handles battery monitoring, round-trip energy checks, dock detour/alignment, and --force/swap."""

    def __init__(self, host):
        self.host = host
        self._battery_lock = threading.Lock()
        self.have_battery_msg = False
        self.battery_pct = 100.0
        self.robot_mode = "IDLE"
        self.robot_charging = False
        self.active_force_goal = False
        self.active_skip_battery = False

        self.precision_dock_client = host.create_client(
            Trigger, "/precision_dock", callback_group=host.cb_group
        )
        host.create_subscription(
            BatteryState, "/battery_state", self._on_battery_state, 10, callback_group=host.cb_group
        )
        host.create_subscription(
            RobotStatus, "/robot_status", self._on_robot_status, 10, callback_group=host.cb_group
        )
        self.force_override_pub = host.create_publisher(Bool, "/force_battery_override", 10)
        self.dock_approach_pub = host.create_publisher(Bool, "/dock_approach_active", 10)

    def _on_battery_state(self, msg: BatteryState) -> None:
        with self._battery_lock:
            self.have_battery_msg = True
            self.battery_pct = float(msg.percentage)

    def _on_robot_status(self, msg: RobotStatus) -> None:
        with self._battery_lock:
            self.robot_mode = msg.mode
            self.robot_charging = bool(msg.charging)

    def current_battery_pct(self) -> float:
        with self._battery_lock:
            return self.battery_pct

    def is_depleted(self) -> bool:
        with self._battery_lock:
            return self.have_battery_msg and self.battery_pct <= 0.5

    def is_low_battery_detour_active(self) -> bool:
        with self._battery_lock:
            return (
                not self.active_force_goal
                and not self.active_skip_battery
                and self.have_battery_msg
                and self.battery_pct <= self.host.low_battery_threshold
            )

    def publish_force_override(self, enabled: bool) -> None:
        self.force_override_pub.publish(Bool(data=bool(enabled)))

    def publish_dock_approach(self, enabled: bool) -> None:
        self.dock_approach_pub.publish(Bool(data=bool(enabled)))

    def wait_for_battery_swap_if_depleted(self, status_cb, is_canceled, phase_label: str) -> str:
        if not self.is_depleted():
            return "resumed"
        self.host.get_logger().error(
            f"[BATTERY DEPLETED] 0% battery reached during {phase_label}! "
            f"Robot immobilized in '{self.host.current_map}'. Call /swap_battery to resume!"
        )
        while rclpy.ok() and self.current_battery_pct() < 95.0:
            if is_canceled():
                return "canceled"
            if status_cb:
                status_cb(
                    "BATTERY DEPLETED (0%) -> Call /swap_battery to resume!",
                    0.0, self.current_battery_pct(),
                )
            time.sleep(0.5)
        self.host.get_logger().info(
            f"[BATTERY SWAP RESUME] Fresh pack active ({self.current_battery_pct():.0f}%)! Resuming {phase_label}..."
        )
        return "resumed"

    def detour_and_charge(self, status_cb, is_canceled) -> Tuple[bool, bool, str]:
        self.host.get_logger().warn(
            f"[WAIT-AT-DOOR] Low battery {self.current_battery_pct():.1f}% while waiting -> detouring to charging_dock!"
        )
        prev_skip = self.active_skip_battery
        self.active_skip_battery = True
        ok, canceled, err = self.route_and_align_to_dock(status_cb, is_canceled)
        self.active_skip_battery = prev_skip
        if not ok:
            return False, canceled, err
        while rclpy.ok() and self.current_battery_pct() < self.host.dock_resume_threshold:
            if is_canceled():
                return False, True, "Canceled while charging."
            if status_cb:
                status_cb(
                    f"Docked & Charging ({self.current_battery_pct():.0f}% -> {self.host.dock_resume_threshold:.0f}%)",
                    0.0, self.current_battery_pct(),
                )
            time.sleep(0.5)
        return True, False, ""

    def route_and_align_to_dock(self, status_cb, is_canceled) -> Tuple[bool, bool, str]:
        with self.host._db_lock:
            dock_loc = self.host.db.get_location("charging_dock")
        if not dock_loc:
            return False, False, "Location 'charging_dock' not found in database."

        stage_x = dock_loc.x - 0.55 * math.cos(dock_loc.yaw)
        stage_y = dock_loc.y - 0.55 * math.sin(dock_loc.yaw)
        stage_pose = self.host._make_pose_stamped(stage_x, stage_y, dock_loc.yaw)
        if status_cb:
            status_cb(
                "Stage-1 Homing to charging_dock AprilTag Staging Pose",
                0.0, self.current_battery_pct(),
            )
        self.host.get_logger().info(
            f"[DOCK STAGE 1] Navigating physically to AprilTag staging pose ({stage_x:.2f}, {stage_y:.2f})..."
        )
        ok, canceled, err = self.host._route_and_navigate(
            dock_loc.room_name, stage_pose, status_cb, is_canceled
        )
        if not ok:
            return False, canceled, err

        for _ in range(7):
            if is_canceled():
                return False, True, "Canceled"
            time.sleep(0.1)

        if not self.precision_dock_client.wait_for_service(timeout_sec=2.0):
            self.host.get_logger().warn("[DOCK STAGE 2] /precision_dock service unavailable; seated at staging.")
            return True, False, ""

        fut = self.precision_dock_client.call_async(Trigger.Request())
        while rclpy.ok() and not fut.done():
            if is_canceled():
                return False, True, "Canceled"
            time.sleep(0.05)
        res = fut.result() if fut.done() else None
        if not res or not res.success:
            self.host.get_logger().warn("[DOCK STAGE 2] /precision_dock did not engage.")
            return True, False, ""

        self.host.get_logger().info(
            "[DOCK STAGE 2] Engaging AprilTag 36h11 visual servo onto charging_dock contacts..."
        )
        t0 = time.monotonic()
        saw_align = False
        while rclpy.ok():
            if is_canceled():
                return False, True, "Canceled"
            with self._battery_lock:
                mode_snap = self.robot_mode
                chg_snap = self.robot_charging
            if mode_snap == "PRECISION_ALIGN":
                saw_align = True
            elapsed = time.monotonic() - t0
            if (
                (saw_align and mode_snap != "PRECISION_ALIGN")
                or (chg_snap and elapsed > 1.5 and mode_snap != "PRECISION_ALIGN")
                or elapsed > 25.5
            ):
                break
            if status_cb:
                status_cb("Stage-2 AprilTag Visual Servo Docking...", 0.0, self.current_battery_pct())
            time.sleep(0.15)
        return True, False, ""

    def execute_navigation_task(
        self,
        resolved_map: str,
        resolved_pose,
        target_label: str,
        skip_battery: bool,
        force_goal: bool,
        status_cb,
        is_canceled,
    ) -> Tuple[bool, bool, str]:
        prev_force = self.active_force_goal
        prev_skip = self.active_skip_battery
        self.active_force_goal = force_goal
        self.active_skip_battery = skip_battery
        try:
            if force_goal:
                self.publish_force_override(True)

            if self.is_depleted():
                wait_res = self.wait_for_battery_swap_if_depleted(status_cb, is_canceled, target_label)
                if wait_res == "canceled":
                    return False, True, "Canceled while waiting for battery swap."
                if wait_res != "resumed":
                    return False, False, "Failed waiting for battery swap."

            with self._battery_lock:
                have_bat = self.have_battery_msg

            if not skip_battery and have_bat:
                pose = self.host._get_robot_pose()
                rx, ry = (pose[0], pose[1]) if pose else (0.0, 0.0)
                with self.host._db_lock:
                    dock_loc = self.host.db.get_location("charging_dock")
                    _, d_goal = self.host.db.find_shortest_path(
                        self.host.current_map, resolved_map, rx, ry,
                        resolved_pose.pose.position.x, resolved_pose.pose.position.y,
                    )
                    d_dock = 0.0
                    if dock_loc:
                        _, d_dock = self.host.db.find_shortest_path(
                            resolved_map, dock_loc.room_name,
                            resolved_pose.pose.position.x, resolved_pose.pose.position.y,
                            dock_loc.x, dock_loc.y,
                        )

                if math.isfinite(d_goal):
                    return_dist = d_dock if math.isfinite(d_dock) else 0.0
                    total_dist = d_goal + return_dist
                    drain_per_sec = 100.0 / (max(0.1, self.host.full_runtime_minutes) * 60.0)
                    trip_only_pct = (total_dist / max(0.05, self.host.robot_nominal_speed)) * drain_per_sec
                    bat = self.current_battery_pct()
                    projected_after = float(bat) - trip_only_pct
                    if (
                        bat <= self.host.low_battery_threshold
                        or projected_after < self.host.low_battery_threshold
                        or projected_after < self.host.safety_margin_pct
                    ):
                        if force_goal:
                            self.host.get_logger().warn(
                                f"[BATTERY FORCE OVERRIDE] Battery {bat:.1f}% (projected {projected_after:.1f}%) "
                                f"for '{target_label}' ({total_dist:.1f}m), forcing navigation anyway!"
                            )
                        else:
                            self.host.get_logger().warn(
                                f"[BATTERY WARNING] Battery {bat:.1f}% insufficient for '{target_label}': "
                                f"outbound {d_goal:.1f}m + return {return_dist:.1f}m ({total_dist:.1f}m round-trip) "
                                f"drains ~{trip_only_pct:.1f}% (would drop to {projected_after:.1f}%, below {self.host.low_battery_threshold:.1f}% reserve). "
                                f"Routing to charging_dock (or call /swap_battery)!"
                            )
                            if dock_loc:
                                if status_cb:
                                    status_cb("LOW BATTERY WARNING -> Detouring to charging_dock", 0.0, bat)

                                ok, canceled, err = self.route_and_align_to_dock(status_cb, is_canceled)
                                if not ok:
                                    return False, canceled, err if canceled else f"Failed battery dock detour: {err}"

                                while rclpy.ok() and self.current_battery_pct() < self.host.dock_resume_threshold:
                                    if is_canceled():
                                        return False, True, "Canceled while charging."
                                    if status_cb:
                                        status_cb(
                                            f"Docked & Charging ({self.current_battery_pct():.0f}% -> {self.host.dock_resume_threshold:.0f}%)",
                                            0.0, self.current_battery_pct(),
                                        )
                                    time.sleep(0.5)

                                if not self.host.auto_resume_after_charge:
                                    return True, False, ""
                                self.host.get_logger().info(
                                    f"[BATTERY] Charged to {self.current_battery_pct():.1f}%! Resuming '{target_label}'."
                                )

            if skip_battery:
                return self.route_and_align_to_dock(status_cb, is_canceled)
            return self.host._route_and_navigate(resolved_map, resolved_pose, status_cb, is_canceled)
        finally:
            self.active_force_goal = prev_force
            self.active_skip_battery = prev_skip
            if force_goal:
                self.publish_force_override(False)
