/*
 * ================================================================================
 * Milestone 10 — C++ PatrolManager Header
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Multi-waypoint PatrolRooms action server supporting repeating loops,
 * per-stop dwell timers, --return-dock chaining, and goal preemption.
 * ================================================================================
 */

#pragma once

#include <memory>

#include "mobile_robot_msgs/action/patrol_rooms.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "mobile_robot_multimap/navigator_types.hpp"

namespace mobile_robot_multimap
{

/**
 * @brief Multi-waypoint PatrolRooms action server
 *        supporting loops, per-stop dwell time, --return-dock & preemption.
 */
class PatrolManager
{
public:
  using PatrolRooms = mobile_robot_msgs::action::PatrolRooms;
  using GoalHandlePatrol = rclcpp_action::ServerGoalHandle<PatrolRooms>;

  explicit PatrolManager(const NavigatorContext & ctx);

private:
  rclcpp_action::GoalResponse handlePatrolGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const PatrolRooms::Goal> goal);
  rclcpp_action::CancelResponse handlePatrolCancel(
    const std::shared_ptr<GoalHandlePatrol> goal_handle);
  void handlePatrolAccepted(const std::shared_ptr<GoalHandlePatrol> goal_handle);
  void executePatrol(const std::shared_ptr<GoalHandlePatrol> goal_handle);

  NavigatorContext ctx_;
  rclcpp_action::Server<PatrolRooms>::SharedPtr patrol_server_;
};

}  // namespace mobile_robot_multimap
