/*
 * ================================================================================
 * Milestone 10 — C++ PatrolManager Implementation
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Executes multi-room PatrolRooms tours with configurable loops,
 * dwell_seconds delays, return_to_dock chaining, and clean cancellation.
 * ================================================================================
 */

#include "mobile_robot_multimap/patrol_manager.hpp"

#include <algorithm>
#include <chrono>
#include <thread>
#include <vector>

namespace mobile_robot_multimap
{

using namespace std::chrono_literals;

PatrolManager::PatrolManager(const NavigatorContext & ctx)
: ctx_(ctx)
{
  patrol_server_ = rclcpp_action::create_server<PatrolRooms>(
    ctx_.node,
    "patrol_rooms",
    std::bind(&PatrolManager::handlePatrolGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&PatrolManager::handlePatrolCancel, this, std::placeholders::_1),
    std::bind(&PatrolManager::handlePatrolAccepted, this, std::placeholders::_1));
}

rclcpp_action::GoalResponse PatrolManager::handlePatrolGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const PatrolRooms::Goal> goal)
{
  if (goal->targets.empty()) {
    RCLCPP_WARN(ctx_.node->get_logger(), "Rejecting PatrolRooms goal: empty targets list.");
    return rclcpp_action::GoalResponse::REJECT;
  }
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    for (const auto & t : goal->targets) {
      if (!ctx_.db->getLocation(t).has_value() && !ctx_.db->getRoomInfo(t).has_value()) {
        RCLCPP_WARN(ctx_.node->get_logger(),
          "Rejecting PatrolRooms goal: unknown stop '%s'.", t.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
  }
  if (ctx_.is_goal_active()) {
    RCLCPP_INFO(ctx_.node->get_logger(),
      "[Preempt] New PatrolRooms goal received -> preempting active mission.");
    ctx_.set_preempt_requested(true);
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse PatrolManager::handlePatrolCancel(
  const std::shared_ptr<GoalHandlePatrol>)
{
  RCLCPP_INFO(ctx_.node->get_logger(), "Cancellation requested for PatrolRooms tour.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void PatrolManager::handlePatrolAccepted(const std::shared_ptr<GoalHandlePatrol> goal_handle)
{
  std::thread{std::bind(&PatrolManager::executePatrol, this, goal_handle)}.detach();
}

void PatrolManager::executePatrol(const std::shared_ptr<GoalHandlePatrol> goal_handle)
{
  std::lock_guard<std::mutex> worker_lk(ctx_.worker_mutex());
  ctx_.set_preempt_requested(false);

  struct ActiveGuard
  {
    NavigatorContext & ctx;
    explicit ActiveGuard(NavigatorContext & c) : ctx(c) { ctx.set_goal_active(true); }
    ~ActiveGuard() { ctx.set_goal_active(false); }
  } guard{ctx_};

  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<PatrolRooms::Result>();

  std::vector<std::string> sequence = goal->targets;
  if (goal->return_to_dock && (sequence.empty() || sequence.back() != "charging_dock")) {
    sequence.push_back("charging_dock");
  }

  bool force_param = false;
  ctx_.node->get_parameter("force_goal", force_param);
  const bool force_mode = goal->force_goal || force_param;
  const int total_loops = std::max(1, static_cast<int>(goal->loops));
  const int total_stops = static_cast<int>(sequence.size());
  int completed = 0;

  for (int loop_idx = 1; loop_idx <= total_loops; ++loop_idx) {
    for (int i = 0; i < total_stops; ++i) {
      const std::string & stop_name = sequence[i];
      std::string resolved_map, target_label, err;
      geometry_msgs::msg::PoseStamped resolved_pose;
      if (!ctx_.resolve_target(
          stop_name, "", geometry_msgs::msg::PoseStamped(),
          resolved_map, resolved_pose, target_label, err))
      {
        result->success = false;
        result->stops_completed = completed;
        result->final_map = ctx_.get_current_map();
        result->message = err;
        goal_handle->abort(result);
        return;
      }

      const bool skip_battery_check = (stop_name == "charging_dock");
      NavStatusCb status_cb =
        [this, goal_handle, i, total_stops, loop_idx, &stop_name](
        const std::string & st, float, float bat)
        {
          auto fb = std::make_shared<PatrolRooms::Feedback>();
          fb->current_index = i;
          fb->total_stops = total_stops;
          fb->current_loop = loop_idx;
          fb->current_target = stop_name;
          fb->current_map = ctx_.get_current_map();
          fb->status = st;
          fb->battery_percentage = bat;
          goal_handle->publish_feedback(fb);
        };
      NavCancelCheck is_canceled = [this, goal_handle]() {
        return goal_handle->is_canceling() || ctx_.is_preempt_requested();
      };

      RCLCPP_INFO(ctx_.node->get_logger(),
        "[PATROL] Loop %d/%d | Stop %d/%d: '%s'",
        loop_idx, total_loops, i + 1, total_stops, target_label.c_str());

      bool was_canceled = false;
      if (!ctx_.execute_navigation_task(
          resolved_map, resolved_pose, target_label, skip_battery_check, force_mode,
          status_cb, is_canceled, was_canceled, err))
      {
        result->success = false;
        result->stops_completed = completed;
        result->final_map = ctx_.get_current_map();
        if (goal_handle->is_canceling()) {
          result->message = "Patrol canceled.";
          goal_handle->canceled(result);
        } else if (was_canceled) {
          result->message = "Patrol preempted by new goal.";
          goal_handle->abort(result);
        } else {
          result->message = err;
          RCLCPP_ERROR(ctx_.node->get_logger(),
            "[PATROL] Failed at '%s': %s", stop_name.c_str(), err.c_str());
          goal_handle->abort(result);
        }
        return;
      }

      ++completed;
      if (goal->dwell_seconds > 0.0f && (i + 1 < total_stops || loop_idx < total_loops)) {
        const auto end_wait = std::chrono::steady_clock::now() +
          std::chrono::milliseconds(static_cast<int>(goal->dwell_seconds * 1000.0f));
        while (rclcpp::ok() && std::chrono::steady_clock::now() < end_wait) {
          if (is_canceled()) {
            result->success = false;
            result->stops_completed = completed;
            result->final_map = ctx_.get_current_map();
            if (goal_handle->is_canceling()) {
              result->message = "Patrol canceled during dwell.";
              goal_handle->canceled(result);
            } else {
              result->message = "Patrol preempted during dwell.";
              goal_handle->abort(result);
            }
            return;
          }
          status_cb("Dwelling at '" + stop_name + "'", 0.0f, ctx_.get_battery_pct());
          std::this_thread::sleep_for(100ms);
        }
      }
    }
  }

  result->success = true;
  result->stops_completed = completed;
  result->final_map = ctx_.get_current_map();
  result->message = "Completed patrol tour (" + std::to_string(completed) + " stops across " +
    std::to_string(total_loops) + " loop(s)).";
  RCLCPP_INFO(ctx_.node->get_logger(), "[PATROL] %s", result->message.c_str());
  goal_handle->succeed(result);
}

}  // namespace mobile_robot_multimap
