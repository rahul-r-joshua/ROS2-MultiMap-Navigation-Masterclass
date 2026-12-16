/*
 * ================================================================================
 * Milestone 5 — Multi-Map Navigator Shared Host Context Types
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Shared ROS 2 interfaces, route state enums, and extension host callbacks
 * for multi_map_navigator core and modular runtime plugins.
 * ================================================================================
 */

#pragma once

#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"

#include "mobile_robot_multimap/wormhole_db.hpp"

namespace mobile_robot_multimap
{

using NavStatusCb = std::function<void(const std::string &, float, float)>;
using NavCancelCheck = std::function<bool()>;

enum class WormholeResult
{
  SWITCHED,
  DOOR_CLOSED_REPLAN,
  CANCELED,
  FAILED
};

/**
 * @brief Shared host callback context connecting MultiMapNavigator core
 *        with modular extensions without circular header dependencies.
 */
struct NavigatorContext
{
  rclcpp::Node * node{nullptr};
  WormholeDatabase * db{nullptr};
  std::mutex * db_mtx{nullptr};
  std::vector<WormholeEdge> * cached_edges{nullptr};
  std::vector<ZoneInfo> * cached_zones{nullptr};
  tf2_ros::Buffer * tf_buffer{nullptr};

  std::function<std::string()> get_current_map;
  std::function<bool(double &, double &, double &)> get_robot_pose;
  std::function<sensor_msgs::msg::LaserScan::SharedPtr()> get_latest_scan;
  std::function<geometry_msgs::msg::PoseStamped(double, double, double, const rclcpp::Time &)>
    make_pose_stamped;
  std::function<double(const geometry_msgs::msg::Quaternion &)> quat_to_yaw;
  std::function<void()> clear_costmaps_async;
  std::function<void()> publish_markers;

  std::function<void(double, bool)> apply_max_speed;
  std::function<double()> get_user_max_speed;
  std::function<double()> get_max_speed;

  std::function<bool()> is_goal_active;
  std::function<void(bool)> set_goal_active;
  std::function<bool()> is_preempt_requested;
  std::function<void(bool)> set_preempt_requested;
  std::function<std::mutex &()> worker_mutex;

  std::function<rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr()>
    get_nav2_client;
  std::function<bool(
      const std::string &, const std::string &, const geometry_msgs::msg::PoseStamped &,
      std::string &, geometry_msgs::msg::PoseStamped &, std::string &, std::string &)>
    resolve_target;
  std::function<bool(
      const std::string &, const geometry_msgs::msg::PoseStamped &, const std::string &,
      bool, bool, const NavStatusCb &, const NavCancelCheck &, bool &, std::string &)>
    execute_navigation_task;
  std::function<bool(
      const std::string &, const geometry_msgs::msg::PoseStamped &,
      const NavStatusCb &, const NavCancelCheck &, bool &, std::string &)>
    route_and_navigate;

  // Optional power/battery monitoring hooks
  std::function<float()> get_battery_pct;
  std::function<bool()> is_battery_depleted;
  std::function<bool(const NavStatusCb &, const NavCancelCheck &, bool &)> wait_for_battery_swap;
  std::function<bool()> is_low_battery_detour_active;
  std::function<bool(const NavStatusCb &, const NavCancelCheck &, bool &, std::string &)>
    detour_and_charge;
  std::function<bool()> should_auto_resume_after_charge;
};

}  // namespace mobile_robot_multimap
