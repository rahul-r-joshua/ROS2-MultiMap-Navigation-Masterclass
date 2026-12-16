#!/usr/bin/env python3
"""
================================================================================
Workshop 4 Python Multi-Map Navigation & Patrol CLI Client (send_multimap_goal.py)
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Helper CLI for MultiMapNavigate goals and multi-waypoint PatrolRooms tours.
================================================================================
"""

import math
import sys
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from mobile_robot_msgs.action import MultiMapNavigate, PatrolRooms


class MultiMapGoalSender(Node):
    def __init__(self):
        super().__init__('send_multimap_goal')
        self._client = ActionClient(self, MultiMapNavigate, 'multi_map_navigate')
        self._patrol_client = ActionClient(self, PatrolRooms, 'patrol_rooms')

    def send_goal(self, goal: MultiMapNavigate.Goal) -> bool:
        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('multi_map_navigate action server unavailable.')
            return False

        send_fut = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, send_fut)
        handle = send_fut.result()
        if not handle or not handle.accepted:
            self.get_logger().error('Goal rejected.')
            return False

        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        wrapped = res_fut.result()
        if wrapped is None or wrapped.result is None:
            self.get_logger().warn('Goal interrupted before result arrived.')
            return False
        result = wrapped.result
        self.get_logger().info(
            f"Completed: success={result.success}, final_map='{result.final_map}', msg='{result.message}'"
        )
        return result.success

    def send_patrol(self, goal: PatrolRooms.Goal, schedule_sec: float = 0.0) -> bool:
        if not self._patrol_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('patrol_rooms action server unavailable.')
            return False

        while rclpy.ok():
            send_fut = self._patrol_client.send_goal_async(goal, feedback_callback=self._on_patrol_feedback)
            rclpy.spin_until_future_complete(self, send_fut)
            handle = send_fut.result()
            if not handle or not handle.accepted:
                self.get_logger().error('PatrolRooms goal rejected.')
                return False

            res_fut = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_fut)
            wrapped = res_fut.result()
            if wrapped is None or wrapped.result is None:
                self.get_logger().warn('Patrol interrupted before result arrived.')
                return False
            res = wrapped.result
            self.get_logger().info(
                f"[Patrol Result] success={res.success}, stops={res.stops_completed}, "
                f"final_map='{res.final_map}', msg='{res.message}'"
            )
            if not res.success or schedule_sec <= 0.0:
                return res.success
            self.get_logger().info(f"[Patrol Schedule] Sleeping {schedule_sec:.1f}s before next tour...")
            time.sleep(schedule_sec)
        return True

    def _on_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f"[Feedback] map='{fb.current_map}' | bat={fb.battery_percentage:.0f}% | {fb.status} | dist={fb.distance_remaining:.2f}m"
        )

    def _on_patrol_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f"[Patrol Loop {fb.current_loop} | Stop {fb.current_index + 1}/{fb.total_stops} '{fb.current_target}'] "
            f"map='{fb.current_map}' | bat={fb.battery_percentage:.0f}% | {fb.status}"
        )


def main():
    if len(sys.argv) >= 2 and sys.argv[1] == '--patrol':
        goal = PatrolRooms.Goal()
        goal.loops = 1
        goal.dwell_seconds = 1.0
        goal.return_to_dock = False
        goal.force_goal = False
        schedule_sec = 0.0
        args = sys.argv[2:]
        i = 0
        while i < len(args):
            a = args[i]
            if a == '--loops' and i + 1 < len(args):
                goal.loops = max(1, int(args[i + 1])); i += 2
            elif a == '--dwell' and i + 1 < len(args):
                goal.dwell_seconds = max(0.0, float(args[i + 1])); i += 2
            elif a == '--return-dock':
                goal.return_to_dock = True; i += 1
            elif a == '--force':
                goal.force_goal = True; i += 1
            elif a == '--schedule' and i + 1 < len(args):
                schedule_sec = max(0.0, float(args[i + 1])); i += 2
            elif not a.startswith('--'):
                goal.targets.append(a); i += 1
            else:
                i += 1
        if not goal.targets:
            print('Usage: send_multimap_goal.py --patrol <t1> <t2> ... [--loops N] [--dwell S] [--return-dock] [--schedule S] [--force]')
            sys.exit(1)
        rclpy.init()
        node = MultiMapGoalSender()
        ok = node.send_patrol(goal, schedule_sec)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0 if ok else 1)

    force_goal = '--force' in sys.argv[1:]
    pos = [a for a in sys.argv[1:] if a != '--force']

    if len(pos) not in (1, 2) and len(pos) < 3:
        print('Usage:\n'
              '  send_multimap_goal.py <room_or_location> [--force]\n'
              '  send_multimap_goal.py <target_map> <x> <y> [yaw_rad] [--force]\n'
              '  send_multimap_goal.py --patrol <t1> <t2> ... [--loops N] [--dwell S] [--return-dock] [--schedule S] [--force]')
        sys.exit(1)

    rclpy.init()
    node = MultiMapGoalSender()
    goal = MultiMapNavigate.Goal()
    goal.force_goal = force_goal

    if len(pos) == 1 or (len(pos) == 2 and pos[0] == '--loc'):
        goal.target_location = pos[0] if len(pos) == 1 else pos[1]
    else:
        goal.target_map = pos[0]
        x = float(pos[1])
        y = float(pos[2])
        yaw = float(pos[3]) if len(pos) >= 4 else 0.0
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = node.get_clock().now().to_msg()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal.target_pose.pose.orientation.w = math.cos(yaw * 0.5)

    ok = node.send_goal(goal)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
