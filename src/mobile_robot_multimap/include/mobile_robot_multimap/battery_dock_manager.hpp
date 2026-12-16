/*
 * =============================================================================
 * Workshop 4 C++ Battery Watchdog, Stage-2 AprilTag Precision Dock Header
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

#ifndef MOBILE_ROBOT_MULTIMAP__BATTERY_DOCK_MANAGER_HPP_
#define MOBILE_ROBOT_MULTIMAP__BATTERY_DOCK_MANAGER_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mobile_robot_msgs/action/multi_map_navigate.hpp"
#include "mobile_robot_msgs/msg/robot_status.hpp"
#include "mobile_robot_msgs/srv/set_battery.hpp"
#include "mobile_robot_msgs/srv/set_robot_mode.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "opencv2/aruco.hpp"
#include "opencv2/core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"

namespace mobile_robot_multimap
{

class BatteryDockManager : public rclcpp::Node
{
public:
  using MultiMapNavigate = mobile_robot_msgs::action::MultiMapNavigate;

  explicit BatteryDockManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  rcl_interfaces::msg::SetParametersResult onParamChange(
    const std::vector<rclcpp::Parameter> & params);
  void publishDockStaticTransform();
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void onCameraImage(const sensor_msgs::msg::Image::SharedPtr msg);
  void onTick();
  void onPrecisionServoTick();
  void publishZeroCmdVel();
  void publishBatteryMarker(double pct, bool charging, bool aligning, bool estop);
  void triggerAutoDock(const std::string & reason);

  double full_runtime_minutes_{7.0};
  double charge_time_seconds_{30.0};
  double low_battery_threshold_{15.0};
  double idle_drain_factor_{0.15};
  double battery_pct_{100.0};
  double dock_x_{5.25};
  double dock_y_{-1.20};
  double dock_yaw_{0.0};
  double dock_radius_{0.50};
  double precision_engage_radius_{0.68};
  double apriltag_size_{0.1406};
  int apriltag_id_{0};
  double robot_speed_{0.0};
  double front_scan_min_{10.0};
  bool apriltag_detected_{false};
  double apriltag_tx_{0.0};
  double apriltag_ty_{0.0};
  double apriltag_tz_{0.0};
  std::chrono::steady_clock::time_point last_apriltag_seen_{};
  bool have_camera_info_{false};
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;
  cv::Ptr<cv::aruco::Dictionary> apriltag_dict_;
  cv::Ptr<cv::aruco::DetectorParameters> apriltag_params_;
  std::string current_map_{"hall"};
  std::string current_mode_{"IDLE"};
  bool dock_dispatched_{false};
  bool dock_approach_active_{false};
  bool precision_aligning_{false};
  bool precision_backing_out_{false};
  bool emergency_stop_{false};
  bool force_override_{false};
  std::mutex mtx_;
  std::chrono::steady_clock::time_point last_tick_;
  std::chrono::steady_clock::time_point precision_start_;

  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<mobile_robot_msgs::msg::RobotStatus>::SharedPtr robot_status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr apriltag_det_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr apriltag_pose_pub_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr cam_img_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr force_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr dock_approach_sub_;

  rclcpp::Service<mobile_robot_msgs::srv::SetBattery>::SharedPtr set_battery_srv_;
  rclcpp::Service<mobile_robot_msgs::srv::SetRobotMode>::SharedPtr set_mode_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr dock_now_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr precision_dock_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr swap_battery_srv_;

  rclcpp_action::Client<MultiMapNavigate>::SharedPtr multimap_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr precision_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_pub_;
};

}  // namespace mobile_robot_multimap

#endif  // MOBILE_ROBOT_MULTIMAP__BATTERY_DOCK_MANAGER_HPP_
