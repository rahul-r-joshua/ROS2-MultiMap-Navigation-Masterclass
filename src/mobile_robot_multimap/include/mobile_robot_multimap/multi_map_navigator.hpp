/*
 * ================================================================================
 * Milestone 5 — C++ MultiMapNavigator Action Server Header
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Multi-map Dijkstra routing across SQLite wormholes, semantic targets,
 * /multi_map_navigate, /navigate_to_pose proxy, preemption, and live max_speed.
 * ================================================================================
 */

#ifndef MOBILE_ROBOT_MULTIMAP__MULTI_MAP_NAVIGATOR_HPP_
#define MOBILE_ROBOT_MULTIMAP__MULTI_MAP_NAVIGATOR_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "mobile_robot_msgs/action/multi_map_navigate.hpp"
#include "mobile_robot_multimap/navigator_types.hpp"
#include "mobile_robot_multimap/wormhole_db.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav2_msgs/srv/load_map.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

#ifdef HAS_DOOR_MANAGER
#include "mobile_robot_multimap/door_manager.hpp"
#endif
#ifdef HAS_ZONE_MANAGER
#include "mobile_robot_multimap/zone_manager.hpp"
#endif
#ifdef HAS_BATTERY_GUARD
#include "mobile_robot_multimap/battery_guard.hpp"
#endif
#ifdef HAS_PATROL_MANAGER
#include "mobile_robot_multimap/patrol_manager.hpp"
#endif

namespace mobile_robot_multimap
{

class MultiMapNavigator : public rclcpp::Node
{
public:
  using MultiMapNavigate = mobile_robot_msgs::action::MultiMapNavigate;
  using GoalHandleMultiMap = rclcpp_action::ServerGoalHandle<MultiMapNavigate>;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav2Server = rclcpp_action::ServerGoalHandle<NavigateToPose>;
  using GoalHandleNav2 = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit MultiMapNavigator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  NavigatorContext buildContext();

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const MultiMapNavigate::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleMultiMap> goal_handle);
  void handleAccepted(const std::shared_ptr<GoalHandleMultiMap> goal_handle);
  void executeGoal(const std::shared_ptr<GoalHandleMultiMap> goal_handle);

  rclcpp_action::GoalResponse handleNav2ProxyGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const NavigateToPose::Goal> goal);
  rclcpp_action::CancelResponse handleNav2ProxyCancel(
    const std::shared_ptr<GoalHandleNav2Server> goal_handle);
  void handleNav2ProxyAccepted(const std::shared_ptr<GoalHandleNav2Server> goal_handle);
  void executeNav2ProxyGoal(const std::shared_ptr<GoalHandleNav2Server> goal_handle);

  bool resolveTarget(
    const std::string & target_location,
    const std::string & requested_map,
    const geometry_msgs::msg::PoseStamped & requested_pose,
    std::string & out_map,
    geometry_msgs::msg::PoseStamped & out_pose,
    std::string & out_label,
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

  bool routeAndNavigate(
    const std::string & target_map,
    const geometry_msgs::msg::PoseStamped & target_pose,
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    std::string & error_msg);

  WormholeResult driveThroughWormhole(
    const WormholeEdge & edge,
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    std::string & error_msg);

  bool navigateToPose(
    const geometry_msgs::msg::PoseStamped & pose,
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    const std::string & phase_status,
    std::string & error_msg);

  bool switchMapOnTheFly(
    const WormholeEdge & edge,
    double current_yaw,
    std::string & error_msg);

  bool callLoadMap(const std::string & map_yaml_path, std::string & error_msg);
  void publishInitialPose(double x, double y, double yaw);
  void clearCostmaps();
  void applyMaxSpeed(double speed_mps, bool update_user_speed = true);
  bool isEdgeStillOpen(const std::string & from_map, const std::string & to_map);

  void publishCurrentMapAndMarkers();
  void autoWormholeMonitor();
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void onGoalPoseBridge(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  rcl_interfaces::msg::SetParametersResult onParameterChange(
    const std::vector<rclcpp::Parameter> & params);

  bool getRobotPoseInMap(double & x, double & y, double & yaw) const;
  float currentBatteryPct() const;

  static geometry_msgs::msg::PoseStamped makePoseStamped(
    double x, double y, double yaw, const rclcpp::Time & stamp);
  static double quatToYaw(const geometry_msgs::msg::Quaternion & q);

  std::unique_ptr<WormholeDatabase> db_;
  std::mutex db_mtx_;
  std::vector<WormholeEdge> cached_edges_;
  std::vector<ZoneInfo> cached_zones_;
  std::mutex marker_mtx_;
  bool cleared_legacy_markers_{false};
  int cloud_tick_div_{0};
  int marker_tick_div_{10};
  std::string last_marker_sig_;

  std::string bt_nav_action_name_{"/bt_navigator/navigate_to_pose"};
  std::string maps_dir_;
  std::string current_map_;
  bool auto_wormhole_switch_{true};
  double max_speed_{0.35};
  double user_max_speed_{0.35};
  bool reset_doors_on_startup_{true};
  bool reset_zones_on_startup_{true};
  bool force_goal_param_{false};

  mutable std::mutex scan_mtx_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;

  std::mutex worker_mtx_;
  std::atomic<bool> goal_active_{false};
  std::atomic<bool> preempt_requested_{false};
  std::atomic<bool> switching_map_{false};

  rclcpp_action::Server<MultiMapNavigate>::SharedPtr action_server_;
  rclcpp_action::Server<NavigateToPose>::SharedPtr nav2_proxy_server_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav2_client_;
  rclcpp_action::Client<MultiMapNavigate>::SharedPtr self_client_;
  rclcpp::Client<nav2_msgs::srv::LoadMap>::SharedPtr load_map_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_global_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_local_client_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr controller_param_client_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr diff_drive_param_client_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr current_map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr monitor_timer_;
  rclcpp::TimerBase::SharedPtr speed_init_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

#ifdef HAS_DOOR_MANAGER
  std::unique_ptr<DoorManager> door_mgr_;
#endif
#ifdef HAS_ZONE_MANAGER
  std::unique_ptr<ZoneManager> zone_mgr_;
#endif
#ifdef HAS_BATTERY_GUARD
  std::unique_ptr<BatteryGuard> battery_guard_;
#endif
#ifdef HAS_PATROL_MANAGER
  std::unique_ptr<PatrolManager> patrol_mgr_;
#endif
};

}  // namespace mobile_robot_multimap

#endif  // MOBILE_ROBOT_MULTIMAP__MULTI_MAP_NAVIGATOR_HPP_
