/*
 * ================================================================================
 * Milestone 9 — C++ BatteryGuard Header
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Navigator-side pre-trip round-trip drain estimator, low-battery dock
 * detour, Stage-2 /precision_dock wait, --force override, and /swap_battery.
 * ================================================================================
 */

#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "mobile_robot_msgs/msg/robot_status.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "mobile_robot_multimap/navigator_types.hpp"

namespace mobile_robot_multimap
{

struct BatteryConfig
{
  double full_runtime_minutes{7.0};
  double charge_time_seconds{30.0};
  double low_battery_threshold{15.0};
  double dock_resume_threshold{95.0};
  double safety_margin_pct{5.0};
  double robot_nominal_speed{0.35};
  bool force_goal{false};
  bool auto_resume_after_charge{true};
};

/**
 * @brief Navigator-side dynamic battery watchdog,
 *        pre-trip round-trip drain calculation, charging dock detour,
 *        Stage-2 /precision_dock alignment wait, --force override & /swap_battery resume.
 */
class BatteryGuard
{
public:
  BatteryGuard(const NavigatorContext & ctx, const BatteryConfig & cfg);

  float currentBatteryPct() const;
  bool isDepleted() const;
  bool isLowBatteryDetourActive() const;
  bool defaultForceGoal() const { return cfg_.force_goal; }
  bool shouldAutoResumeAfterCharge() const { return cfg_.auto_resume_after_charge; }
  void setNominalSpeed(double speed) { cfg_.robot_nominal_speed = speed; }
  void updateParams(const std::vector<rclcpp::Parameter> & params);

  void publishForceOverride(bool enabled);
  void publishDockApproach(bool enabled);

  bool waitForBatterySwapIfDepleted(
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled);

  bool detourAndCharge(
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    std::string & error_msg);

  bool routeAndAlignToDock(
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    std::string & error_msg);

  bool executeNavigationTask(
    const std::string & resolved_map,
    const geometry_msgs::msg::PoseStamped & resolved_pose,
    const std::string & target_label,
    bool skip_battery_check,
    bool force_goal,
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    std::string & error_msg);

private:
  void onBatteryState(const sensor_msgs::msg::BatteryState::SharedPtr msg);

  NavigatorContext ctx_;
  BatteryConfig cfg_;

  mutable std::mutex battery_mtx_;
  bool have_battery_msg_{false};
  float battery_pct_{100.0f};
  uint8_t battery_supply_status_{0};
  std::string robot_mode_{"IDLE"};
  bool robot_charging_{false};
  bool active_force_goal_{false};
  bool active_skip_battery_{false};

  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<mobile_robot_msgs::msg::RobotStatus>::SharedPtr robot_status_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr force_override_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr dock_approach_pub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr precision_dock_client_;
};

}  // namespace mobile_robot_multimap
