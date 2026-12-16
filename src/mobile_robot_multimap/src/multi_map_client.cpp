/*
 * =============================================================================
 * Workshop 4 C++ Multi-Map Navigation & Patrol CLI Client (multi_map_client)
 * -----------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * =============================================================================
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "mobile_robot_msgs/action/multi_map_navigate.hpp"
#include "mobile_robot_msgs/action/patrol_rooms.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using MultiMapNavigate = mobile_robot_msgs::action::MultiMapNavigate;
using PatrolRooms = mobile_robot_msgs::action::PatrolRooms;
using namespace std::chrono_literals;

static void printUsage()
{
  std::cerr
    << "Usage:\n"
    << "  1) By room or semantic location (optional --force overrides low battery):\n"
    << "     ros2 run mobile_robot_multimap multi_map_client <room_or_location> [--force]\n"
    << "     Example: ros2 run mobile_robot_multimap multi_map_client bedroom_2 --force\n"
    << "  2) By room + pose:\n"
    << "     ros2 run mobile_robot_multimap multi_map_client <target_map> <x> <y> [yaw_rad] [--force]\n"
    << "  3) Multi-waypoint patrol & schedule:\n"
    << "     ros2 run mobile_robot_multimap multi_map_client --patrol <t1> <t2> ... [--loops N] [--dwell S] [--return-dock] [--schedule S] [--force]\n"
    << "     Example: ros2 run mobile_robot_multimap multi_map_client --patrol hall kitchen bedroom_1 bedroom_2 charging_dock\n";
}

static int runPatrol(const rclcpp::Node::SharedPtr & node, const std::vector<std::string> & args)
{
  PatrolRooms::Goal patrol_goal;
  patrol_goal.loops = 1;
  patrol_goal.dwell_seconds = 1.0f;
  patrol_goal.return_to_dock = false;
  patrol_goal.force_goal = false;
  double schedule_sec = 0.0;

  for (size_t i = 0; i < args.size(); ++i) {
    if (args[i] == "--loops" && i + 1 < args.size()) {
      patrol_goal.loops = std::max(1, std::stoi(args[++i]));
    } else if (args[i] == "--dwell" && i + 1 < args.size()) {
      patrol_goal.dwell_seconds = std::max(0.0f, std::stof(args[++i]));
    } else if (args[i] == "--return-dock") {
      patrol_goal.return_to_dock = true;
    } else if (args[i] == "--force") {
      patrol_goal.force_goal = true;
    } else if (args[i] == "--schedule" && i + 1 < args.size()) {
      schedule_sec = std::max(0.0, std::stod(args[++i]));
    } else if (args[i].rfind("--", 0) != 0) {
      patrol_goal.targets.push_back(args[i]);
    }
  }

  if (patrol_goal.targets.empty()) {
    printUsage();
    return 1;
  }

  auto client = rclcpp_action::create_client<PatrolRooms>(node, "patrol_rooms");
  if (!client->wait_for_action_server(10s)) {
    RCLCPP_ERROR(node->get_logger(), "patrol_rooms action server not available.");
    return 1;
  }

  while (rclcpp::ok()) {
    auto opts = rclcpp_action::Client<PatrolRooms>::SendGoalOptions();
    opts.feedback_callback = [node](
      rclcpp_action::ClientGoalHandle<PatrolRooms>::SharedPtr,
      const std::shared_ptr<const PatrolRooms::Feedback> fb)
      {
        RCLCPP_INFO(node->get_logger(),
          "[Patrol Loop %d | Stop %d/%d '%s'] map='%s' | bat=%.0f%% | %s",
          fb->current_loop, fb->current_index + 1, fb->total_stops,
          fb->current_target.c_str(), fb->current_map.c_str(),
          fb->battery_percentage, fb->status.c_str());
      };

    auto gf = client->async_send_goal(patrol_goal, opts);
    if (rclcpp::spin_until_future_complete(node, gf) != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(node->get_logger(), "Failed to send PatrolRooms goal.");
      return 1;
    }
    auto handle = gf.get();
    if (!handle) {
      RCLCPP_ERROR(node->get_logger(), "PatrolRooms goal rejected by multi_map_navigator.");
      return 1;
    }

    auto rf = client->async_get_result(handle);
    if (rclcpp::spin_until_future_complete(node, rf) != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(node->get_logger(), "Failed to retrieve PatrolRooms result.");
      return 1;
    }

    const auto wrapped = rf.get();
    RCLCPP_INFO(node->get_logger(),
      "[Patrol Result] success=%s | stops=%d | final_map='%s' | %s",
      wrapped.result->success ? "true" : "false",
      wrapped.result->stops_completed,
      wrapped.result->final_map.c_str(),
      wrapped.result->message.c_str());

    if (!wrapped.result->success || schedule_sec <= 0.0) {
      return wrapped.result->success ? 0 : 1;
    }
    RCLCPP_INFO(node->get_logger(),
      "[Patrol Schedule] Waiting %.1fs before next scheduled tour...", schedule_sec);
    std::this_thread::sleep_for(std::chrono::duration<double>(schedule_sec));
  }
  return 0;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("multi_map_client");

  if (argc >= 2 && std::string(argv[1]) == "--patrol") {
    std::vector<std::string> rest;
    for (int i = 2; i < argc; ++i) {
      rest.emplace_back(argv[i]);
    }
    const int rc = runPatrol(node, rest);
    rclcpp::shutdown();
    return rc;
  }

  std::vector<std::string> pos;
  bool force_goal = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--force") {
      force_goal = true;
    } else {
      pos.emplace_back(argv[i]);
    }
  }

  if (pos.empty() || pos.size() > 4) {
    printUsage();
    rclcpp::shutdown();
    return 1;
  }

  auto client = rclcpp_action::create_client<MultiMapNavigate>(node, "multi_map_navigate");
  if (!client->wait_for_action_server(10s)) {
    RCLCPP_ERROR(node->get_logger(), "multi_map_navigate action server not available.");
    rclcpp::shutdown();
    return 1;
  }

  MultiMapNavigate::Goal goal;
  goal.force_goal = force_goal;
  if (pos.size() == 1 || (pos.size() == 2 && pos[0] == "--loc")) {
    goal.target_location = (pos.size() == 1) ? pos[0] : pos[1];
  } else if (pos.size() >= 3) {
    goal.target_map = pos[0];
    const double x = std::stod(pos[1]);
    const double y = std::stod(pos[2]);
    const double yaw = (pos.size() >= 4) ? std::stod(pos[3]) : 0.0;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = node->now();
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation.z = std::sin(yaw * 0.5);
    goal.target_pose.pose.orientation.w = std::cos(yaw * 0.5);
  } else {
    printUsage();
    rclcpp::shutdown();
    return 1;
  }

  auto opts = rclcpp_action::Client<MultiMapNavigate>::SendGoalOptions();
  opts.feedback_callback = [node](
    rclcpp_action::ClientGoalHandle<MultiMapNavigate>::SharedPtr,
    const std::shared_ptr<const MultiMapNavigate::Feedback> fb)
    {
      RCLCPP_INFO(node->get_logger(),
        "[Feedback] map='%s' | bat=%.0f%% | %s | dist=%.2fm",
        fb->current_map.c_str(), fb->battery_percentage, fb->status.c_str(), fb->distance_remaining);
    };

  auto goal_fut = client->async_send_goal(goal, opts);
  if (rclcpp::spin_until_future_complete(node, goal_fut) != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "Failed to send goal.");
    rclcpp::shutdown();
    return 1;
  }

  auto handle = goal_fut.get();
  if (!handle) {
    RCLCPP_ERROR(node->get_logger(), "Goal rejected by multi_map_navigator.");
    rclcpp::shutdown();
    return 1;
  }

  auto res_fut = client->async_get_result(handle);
  if (rclcpp::spin_until_future_complete(node, res_fut) != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "Failed to retrieve goal result.");
    rclcpp::shutdown();
    return 1;
  }

  const auto wrapped = res_fut.get();
  RCLCPP_INFO(node->get_logger(),
    "Result: success=%s | final_map='%s' | %s",
    wrapped.result->success ? "true" : "false",
    wrapped.result->final_map.c_str(),
    wrapped.result->message.c_str());

  rclcpp::shutdown();
  return wrapped.result->success ? 0 : 1;
}
