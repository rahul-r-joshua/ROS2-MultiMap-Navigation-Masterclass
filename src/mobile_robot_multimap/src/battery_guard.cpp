/*
 * ================================================================================
 * Milestone 9 — C++ BatteryGuard Implementation
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Evaluates round-trip battery margins against SQLite route distances,
 * handles charging_dock detour/resume, and awaits /swap_battery at 0%.
 * ================================================================================
 */

#include "mobile_robot_multimap/battery_guard.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <optional>
#include <thread>

namespace mobile_robot_multimap
{

using namespace std::chrono_literals;

BatteryGuard::BatteryGuard(const NavigatorContext & ctx, const BatteryConfig & cfg)
: ctx_(ctx), cfg_(cfg)
{
  precision_dock_client_ = ctx_.node->create_client<std_srvs::srv::Trigger>("/precision_dock");
  battery_sub_ = ctx_.node->create_subscription<sensor_msgs::msg::BatteryState>(
    "/battery_state", 10,
    std::bind(&BatteryGuard::onBatteryState, this, std::placeholders::_1));
  robot_status_sub_ = ctx_.node->create_subscription<mobile_robot_msgs::msg::RobotStatus>(
    "/robot_status", 10,
    [this](const mobile_robot_msgs::msg::RobotStatus::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(battery_mtx_);
      robot_mode_ = msg->mode;
      robot_charging_ = msg->charging;
    });
  force_override_pub_ = ctx_.node->create_publisher<std_msgs::msg::Bool>("/force_battery_override", 10);
  dock_approach_pub_ = ctx_.node->create_publisher<std_msgs::msg::Bool>("/dock_approach_active", 10);
}

void BatteryGuard::onBatteryState(const sensor_msgs::msg::BatteryState::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(battery_mtx_);
  have_battery_msg_ = true;
  battery_pct_ = msg->percentage;
  battery_supply_status_ = msg->power_supply_status;
}

float BatteryGuard::currentBatteryPct() const
{
  std::lock_guard<std::mutex> lk(battery_mtx_);
  return battery_pct_;
}

bool BatteryGuard::isDepleted() const
{
  std::lock_guard<std::mutex> lk(battery_mtx_);
  return have_battery_msg_ && battery_pct_ <= 0.5f;
}

bool BatteryGuard::isLowBatteryDetourActive() const
{
  std::lock_guard<std::mutex> lk(battery_mtx_);
  return !active_force_goal_ && !active_skip_battery_ && have_battery_msg_ &&
         battery_pct_ <= static_cast<float>(cfg_.low_battery_threshold);
}

void BatteryGuard::updateParams(const std::vector<rclcpp::Parameter> & params)
{
  for (const auto & p : params) {
    if (p.get_name() == "full_runtime_minutes" && p.as_double() > 0.0) {
      cfg_.full_runtime_minutes = p.as_double();
    } else if (p.get_name() == "charge_time_seconds" && p.as_double() > 0.0) {
      cfg_.charge_time_seconds = p.as_double();
    } else if (p.get_name() == "low_battery_threshold") {
      cfg_.low_battery_threshold = p.as_double();
    } else if (p.get_name() == "dock_resume_threshold") {
      cfg_.dock_resume_threshold = p.as_double();
    } else if (p.get_name() == "safety_margin_pct") {
      cfg_.safety_margin_pct = p.as_double();
    } else if (p.get_name() == "force_goal") {
      cfg_.force_goal = p.as_bool();
    } else if (p.get_name() == "robot_nominal_speed" && p.as_double() > 0.0) {
      cfg_.robot_nominal_speed = p.as_double();
    } else if (p.get_name() == "auto_resume_after_charge") {
      cfg_.auto_resume_after_charge = p.as_bool();
    }
  }
}

void BatteryGuard::publishForceOverride(bool enabled)
{
  std_msgs::msg::Bool msg;
  msg.data = enabled;
  force_override_pub_->publish(msg);
}

void BatteryGuard::publishDockApproach(bool enabled)
{
  std_msgs::msg::Bool msg;
  msg.data = enabled;
  dock_approach_pub_->publish(msg);
}

bool BatteryGuard::waitForBatterySwapIfDepleted(
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled)
{
  if (!isDepleted()) {
    return true;
  }
  const std::string cur_map = ctx_.get_current_map();
  RCLCPP_ERROR(ctx_.node->get_logger(),
    "[BATTERY DEPLETED] 0%% battery reached! Robot immobilized in '%s'. Call /swap_battery to restore 100%% and resume!",
    cur_map.c_str());
  while (rclcpp::ok() && currentBatteryPct() < 95.0f) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    if (status_cb) {
      status_cb("BATTERY DEPLETED (0%) -> Call /swap_battery to resume!", 0.0f, currentBatteryPct());
    }
    std::this_thread::sleep_for(500ms);
  }
  RCLCPP_INFO(ctx_.node->get_logger(),
    "[BATTERY SWAP RESUME] Fresh pack active (%.0f%%)! Resuming mission...",
    currentBatteryPct());
  return true;
}

bool BatteryGuard::detourAndCharge(
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
  const float bat = currentBatteryPct();
  RCLCPP_WARN(ctx_.node->get_logger(),
    "[WAIT-AT-DOOR] Low battery %.1f%% while waiting -> detouring to charging_dock!", bat);
  const bool prev_skip = active_skip_battery_;
  active_skip_battery_ = true;
  const bool ok = routeAndAlignToDock(status_cb, is_canceled, was_canceled, error_msg);
  active_skip_battery_ = prev_skip;
  if (!ok) {
    return false;
  }
  while (rclcpp::ok() && currentBatteryPct() < static_cast<float>(cfg_.dock_resume_threshold)) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    if (status_cb) {
      status_cb(
        "Docked & Charging (" + std::to_string(static_cast<int>(currentBatteryPct())) +
        "% -> " + std::to_string(static_cast<int>(cfg_.dock_resume_threshold)) + "%)",
        0.0f, currentBatteryPct());
    }
    std::this_thread::sleep_for(500ms);
  }
  return true;
}

bool BatteryGuard::routeAndAlignToDock(
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
  was_canceled = false;
  std::optional<LocationInfo> dock_loc;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    dock_loc = ctx_.db->getLocation("charging_dock");
  }
  if (!dock_loc.has_value()) {
    error_msg = "Location 'charging_dock' not found in database.";
    return false;
  }

  const double stage_x = dock_loc->x - 0.55 * std::cos(dock_loc->yaw);
  const double stage_y = dock_loc->y - 0.55 * std::sin(dock_loc->yaw);
  const auto stage_pose = ctx_.make_pose_stamped(stage_x, stage_y, dock_loc->yaw, ctx_.node->now());

  if (status_cb) {
    status_cb("Stage-1 Homing to charging_dock AprilTag Staging Pose", 0.0f, currentBatteryPct());
  }
  RCLCPP_INFO(ctx_.node->get_logger(),
    "[DOCK STAGE 1] Navigating physically to AprilTag staging pose (%.2f, %.2f) facing charging_dock...",
    stage_x, stage_y);

  if (!ctx_.route_and_navigate(dock_loc->room_name, stage_pose, status_cb, is_canceled, was_canceled, error_msg)) {
    return false;
  }

  for (int i = 0; i < 7; ++i) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    std::this_thread::sleep_for(100ms);
  }

  if (!precision_dock_client_->wait_for_service(2s)) {
    RCLCPP_WARN(ctx_.node->get_logger(),
      "[DOCK STAGE 2] /precision_dock service unavailable; dock seated at staging.");
    return true;
  }

  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto fut = precision_dock_client_->async_send_request(req);
  while (rclcpp::ok()) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    if (fut.wait_for(50ms) == std::future_status::ready) {
      break;
    }
  }
  if (!rclcpp::ok() || !fut.get()->success) {
    RCLCPP_WARN(ctx_.node->get_logger(), "[DOCK STAGE 2] /precision_dock call did not engage.");
    return true;
  }

  RCLCPP_INFO(ctx_.node->get_logger(),
    "[DOCK STAGE 2] Engaging AprilTag 36h11 visual servo onto charging_dock contacts...");
  const auto start_t = std::chrono::steady_clock::now();
  bool saw_aligning = false;
  while (rclcpp::ok()) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    std::string mode_snap;
    bool chg_snap = false;
    {
      std::lock_guard<std::mutex> lk(battery_mtx_);
      mode_snap = robot_mode_;
      chg_snap = robot_charging_;
    }
    if (mode_snap == "PRECISION_ALIGN") {
      saw_aligning = true;
    }
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_t).count();
    if ((saw_aligning && mode_snap != "PRECISION_ALIGN") ||
      (chg_snap && elapsed > 1.5 && mode_snap != "PRECISION_ALIGN") ||
      elapsed > 25.5)
    {
      break;
    }
    if (status_cb) {
      status_cb("Stage-2 AprilTag Visual Servo Docking...", 0.0f, currentBatteryPct());
    }
    std::this_thread::sleep_for(150ms);
  }
  return true;
}

bool BatteryGuard::executeNavigationTask(
  const std::string & resolved_map,
  const geometry_msgs::msg::PoseStamped & resolved_pose,
  const std::string & target_label,
  bool skip_battery_check,
  bool force_goal,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
  was_canceled = false;
  struct ForceGuard
  {
    BatteryGuard * self;
    bool active;
    bool prev_force;
    bool prev_skip;
    ~ForceGuard()
    {
      self->active_force_goal_ = prev_force;
      self->active_skip_battery_ = prev_skip;
      if (active) {
        self->publishForceOverride(false);
      }
    }
  } fguard{this, force_goal, active_force_goal_, active_skip_battery_};

  active_force_goal_ = force_goal;
  active_skip_battery_ = skip_battery_check;
  if (force_goal) {
    publishForceOverride(true);
  }

  if (!waitForBatterySwapIfDepleted(status_cb, is_canceled, was_canceled)) {
    return false;
  }

  bool have_bat = false;
  {
    std::lock_guard<std::mutex> lk(battery_mtx_);
    have_bat = have_battery_msg_;
  }
  if (!skip_battery_check && have_bat) {
    std::optional<LocationInfo> dock_loc;
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    ctx_.get_robot_pose(rx, ry, ryaw);
    const std::string cur_map = ctx_.get_current_map();

    double d_to_goal = 0.0;
    double d_to_dock = 0.0;
    {
      std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
      dock_loc = ctx_.db->getLocation("charging_dock");
      d_to_goal = ctx_.db->findShortestPath(
        cur_map, resolved_map,
        rx, ry, resolved_pose.pose.position.x, resolved_pose.pose.position.y).second;
      if (dock_loc.has_value()) {
        d_to_dock = ctx_.db->findShortestPath(
          resolved_map, dock_loc->room_name,
          resolved_pose.pose.position.x, resolved_pose.pose.position.y,
          dock_loc->x, dock_loc->y).second;
      }
    }

    if (std::isfinite(d_to_goal)) {
      const double return_dist = std::isfinite(d_to_dock) ? d_to_dock : 0.0;
      const double total_dist = d_to_goal + return_dist;
      const double drain_per_sec = 100.0 / (std::max(0.1, cfg_.full_runtime_minutes) * 60.0);
      const double est_time_sec = total_dist / std::max(0.05, cfg_.robot_nominal_speed);
      const double trip_only_pct = est_time_sec * drain_per_sec;
      const float bat = currentBatteryPct();
      const double projected_after = static_cast<double>(bat) - trip_only_pct;

      if (bat <= static_cast<float>(cfg_.low_battery_threshold) ||
        projected_after < cfg_.low_battery_threshold ||
        projected_after < cfg_.safety_margin_pct)
      {
        if (force_goal) {
          RCLCPP_WARN(ctx_.node->get_logger(),
            "[FORCE GOAL] Battery %.1f%% low for '%s' (round-trip ~%.1f%%). Overriding detour and driving directly!",
            bat, target_label.c_str(), trip_only_pct);
          if (status_cb) {
            status_cb(
              "FORCE GOAL: Driving on low battery (will stop at 0% for /swap_battery)", 0.0f, bat);
          }
        } else {
          RCLCPP_WARN(ctx_.node->get_logger(),
            "[BATTERY WARNING] Battery %.1f%% insufficient for '%s': outbound %.1fm + return %.1fm (%.1fm round-trip) "
            "drains ~%.1f%% (would drop to %.1f%%, below %.1f%% reserve). Routing to charging_dock (or call /swap_battery / --force)!",
            bat, target_label.c_str(), d_to_goal, return_dist, total_dist,
            trip_only_pct, projected_after, cfg_.low_battery_threshold);

          if (dock_loc.has_value()) {
            if (status_cb) {
              status_cb("LOW BATTERY WARNING -> Detouring to charging_dock", 0.0f, bat);
            }
            if (!routeAndAlignToDock(status_cb, is_canceled, was_canceled, error_msg)) {
              if (!was_canceled) {
                error_msg = "Failed detouring to charging_dock: " + error_msg;
              }
              return false;
            }

            while (rclcpp::ok() && currentBatteryPct() < static_cast<float>(cfg_.dock_resume_threshold)) {
              if (is_canceled && is_canceled()) {
                was_canceled = true;
                return false;
              }
              if (status_cb) {
                status_cb(
                  "Docked & Charging (" + std::to_string(static_cast<int>(currentBatteryPct())) +
                  "% -> " + std::to_string(static_cast<int>(cfg_.dock_resume_threshold)) + "%)",
                  0.0f, currentBatteryPct());
              }
              std::this_thread::sleep_for(500ms);
            }

            if (!cfg_.auto_resume_after_charge) {
              return true;
            }
            RCLCPP_INFO(ctx_.node->get_logger(),
              "[BATTERY] Charged to %.1f%%! Resuming mission to '%s'.",
              currentBatteryPct(), target_label.c_str());
          }
        }
      }
    }
  }

  if (skip_battery_check) {
    return routeAndAlignToDock(status_cb, is_canceled, was_canceled, error_msg);
  }
  return ctx_.route_and_navigate(
    resolved_map, resolved_pose, status_cb, is_canceled, was_canceled, error_msg);
}

}  // namespace mobile_robot_multimap
