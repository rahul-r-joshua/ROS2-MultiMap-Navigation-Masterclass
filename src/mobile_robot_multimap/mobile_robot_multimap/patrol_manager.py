"""
================================================================================
Milestone 10 — Python PatrolManager Module
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Multi-waypoint PatrolRooms action server supporting loops,
per-stop dwell timers, return_to_dock chaining, and preemption.
================================================================================
"""

import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse

from mobile_robot_msgs.action import PatrolRooms


class PatrolManager:
    """Hosts the /patrol_rooms action server supporting loops, dwell & --return-dock."""

    def __init__(self, host):
        self.host = host
        self.patrol_server = ActionServer(
            host,
            PatrolRooms,
            "patrol_rooms",
            execute_callback=self.execute_patrol,
            goal_callback=self.handle_patrol_goal,
            cancel_callback=self.handle_patrol_cancel,
            callback_group=host.cb_group,
        )

    def handle_patrol_goal(self, goal_request: PatrolRooms.Goal) -> GoalResponse:
        if not goal_request.targets:
            self.host.get_logger().warn("Rejecting PatrolRooms goal: empty targets.")
            return GoalResponse.REJECT
        with self.host._db_lock:
            for t in goal_request.targets:
                if not self.host.db.get_location(t) and not self.host.db.get_room_info(t):
                    self.host.get_logger().warn(f"Rejecting PatrolRooms goal: unknown stop '{t}'.")
                    return GoalResponse.REJECT
        with self.host._state_lock:
            if self.host._goal_active:
                self.host._preempt_requested = True
                self.host.get_logger().warn("Preempting active navigation task for incoming PatrolRooms goal.")
        return GoalResponse.ACCEPT

    def handle_patrol_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def execute_patrol(self, goal_handle) -> PatrolRooms.Result:
        with self.host._worker_lock:
            with self.host._state_lock:
                self.host._goal_active = True
                self.host._preempt_requested = False
            try:
                return self._execute_patrol_impl(goal_handle)
            finally:
                if self.host.battery_guard is not None:
                    self.host.battery_guard.publish_force_override(False)
                with self.host._state_lock:
                    self.host._goal_active = False

    def _execute_patrol_impl(self, goal_handle) -> PatrolRooms.Result:
        goal = goal_handle.request
        result = PatrolRooms.Result()
        force_goal = bool(getattr(goal, "force_goal", False) or self.host.force_goal_param)
        if self.host.battery_guard is not None:
            self.host.battery_guard.publish_force_override(force_goal)
        sequence = list(goal.targets)
        if self.host.battery_guard is not None:
            self.host.battery_guard.publish_dock_approach(
                bool(len(sequence) > 0 and sequence[-1] == "charging_dock")
            )
        if goal.return_to_dock and (not sequence or sequence[-1] != "charging_dock"):
            sequence.append("charging_dock")

        total_loops = max(1, int(goal.loops))
        total_stops = len(sequence)
        completed = 0

        for loop_idx in range(1, total_loops + 1):
            for idx, stop_name in enumerate(sequence):
                ok, resolved_map, resolved_pose, target_label, err = self.host._resolve_target(
                    stop_name, "", PoseStamped()
                )
                if not ok:
                    result.success = False
                    result.stops_completed = completed
                    result.final_map = self.host.current_map
                    result.message = err
                    goal_handle.abort()
                    return result

                def status_cb(status_str: str, _dist: float, bat_pct: float, i=idx, lp=loop_idx, nm=stop_name):
                    fb = PatrolRooms.Feedback()
                    fb.current_index = i
                    fb.total_stops = total_stops
                    fb.current_loop = lp
                    fb.current_target = nm
                    fb.current_map = self.host.current_map
                    fb.status = status_str
                    fb.battery_percentage = float(bat_pct)
                    goal_handle.publish_feedback(fb)

                self.host.get_logger().info(
                    f"[PATROL] Loop {loop_idx}/{total_loops} | Stop {idx + 1}/{total_stops}: '{target_label}'"
                )
                ok, canceled, err = self.host._execute_navigation_task(
                    resolved_map, resolved_pose, target_label, (stop_name == "charging_dock"),
                    force_goal, status_cb, lambda: goal_handle.is_cancel_requested or self.host._preempt_requested
                )
                if not ok:
                    result.success = False
                    result.stops_completed = completed
                    result.final_map = self.host.current_map
                    if canceled:
                        if goal_handle.is_cancel_requested:
                            result.message = "Patrol canceled."
                            goal_handle.canceled()
                        else:
                            result.message = "Patrol preempted by new goal."
                            goal_handle.abort()
                    else:
                        result.message = err
                        self.host.get_logger().error(f"[PATROL] Failed at '{stop_name}': {err}")
                        goal_handle.abort()
                    return result

                completed += 1
                if goal.dwell_seconds > 0.0 and (idx + 1 < total_stops or loop_idx < total_loops):
                    end_wait = time.monotonic() + float(goal.dwell_seconds)
                    while rclpy.ok() and time.monotonic() < end_wait:
                        if goal_handle.is_cancel_requested or self.host._preempt_requested:
                            result.success = False
                            result.stops_completed = completed
                            result.final_map = self.host.current_map
                            if goal_handle.is_cancel_requested:
                                result.message = "Patrol canceled during dwell."
                                goal_handle.canceled()
                            else:
                                result.message = "Patrol preempted during dwell."
                                goal_handle.abort()
                            return result
                        status_cb(f"Dwelling at '{stop_name}'", 0.0, self.host._current_battery_pct())
                        time.sleep(0.1)

        result.success = True
        result.stops_completed = completed
        result.final_map = self.host.current_map
        result.message = f"Completed patrol tour ({completed} stops across {total_loops} loop(s))."
        self.host.get_logger().info(f"[PATROL] {result.message}")
        goal_handle.succeed()
        return result
