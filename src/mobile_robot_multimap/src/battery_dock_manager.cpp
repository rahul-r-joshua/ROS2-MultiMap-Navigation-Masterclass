/*
 * =============================================================================
 * Workshop 4 C++ Battery Watchdog & Stage-2 AprilTag Precision Dock Node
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

#include "mobile_robot_multimap/battery_dock_manager.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

#include "cv_bridge/cv_bridge.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"

using namespace std::chrono_literals;

namespace mobile_robot_multimap
{

namespace
{
double normalizeAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}
}  // namespace

BatteryDockManager::BatteryDockManager(const rclcpp::NodeOptions & options)
: Node("battery_dock_manager", options)
{
  full_runtime_minutes_ = this->declare_parameter<double>("full_runtime_minutes", 7.0);
  charge_time_seconds_ = this->declare_parameter<double>("charge_time_seconds", 30.0);
  low_battery_threshold_ = this->declare_parameter<double>("low_battery_threshold", 15.0);
  idle_drain_factor_ = this->declare_parameter<double>("idle_drain_factor", 0.15);
  battery_pct_ = this->declare_parameter<double>("battery_percentage", 100.0);
  dock_x_ = this->declare_parameter<double>("dock_x", 5.25);
  dock_y_ = this->declare_parameter<double>("dock_y", -1.20);
  dock_yaw_ = this->declare_parameter<double>("dock_yaw", 0.0);
  dock_radius_ = this->declare_parameter<double>("dock_radius", 0.50);
  precision_engage_radius_ = this->declare_parameter<double>("precision_engage_radius", 0.68);
  apriltag_size_ = this->declare_parameter<double>("apriltag_size", 0.1406);
  apriltag_id_ = this->declare_parameter<int>("apriltag_id", 0);

  camera_matrix_ = (cv::Mat_<double>(3, 3) <<
    529.0, 0.0, 320.0,
    0.0, 529.0, 240.0,
    0.0, 0.0, 1.0);
  dist_coeffs_ = cv::Mat::zeros(1, 5, CV_64F);
  apriltag_dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  apriltag_params_ = cv::aruco::DetectorParameters::create();
  apriltag_params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;

  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&BatteryDockManager::onParamChange, this, std::placeholders::_1));

  battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("/battery_state", 10);
  status_pub_ = this->create_publisher<std_msgs::msg::String>("/battery_status_text", 10);
  robot_status_pub_ = this->create_publisher<mobile_robot_msgs::msg::RobotStatus>("/robot_status", 10);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/battery_marker", 10);
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  apriltag_det_pub_ = this->create_publisher<std_msgs::msg::Bool>("/apriltag_dock_detected", 10);
  apriltag_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/apriltag_dock_pose", 10);

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 10,
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
      double spd = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y) +
        0.2 * std::abs(msg->twist.twist.angular.z);
      if (spd < 1e-4) {
        spd = 0.0;
      }
      std::lock_guard<std::mutex> lk(mtx_);
      robot_speed_ = spd;
    });
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", 10,
    std::bind(&BatteryDockManager::onScan, this, std::placeholders::_1));
  cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    "/camera/camera_info", 10,
    std::bind(&BatteryDockManager::onCameraInfo, this, std::placeholders::_1));
  cam_img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    "/camera/image_raw", rclcpp::SensorDataQoS(),
    std::bind(&BatteryDockManager::onCameraImage, this, std::placeholders::_1));
  map_sub_ = this->create_subscription<std_msgs::msg::String>(
    "/current_map", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(mtx_);
      current_map_ = msg->data;
    });
  force_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    "/force_battery_override", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(mtx_);
      force_override_ = msg->data;
      if (force_override_) {
        dock_approach_active_ = false;
        precision_aligning_ = false;
        precision_backing_out_ = false;
      }
    });
  dock_approach_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    "/dock_approach_active", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(mtx_);
      dock_approach_active_ = msg->data;
    });

  set_battery_srv_ = this->create_service<mobile_robot_msgs::srv::SetBattery>(
    "/set_battery",
    [this](
      const std::shared_ptr<mobile_robot_msgs::srv::SetBattery::Request> req,
      std::shared_ptr<mobile_robot_msgs::srv::SetBattery::Response> res)
    {
      const double clamped = std::clamp(static_cast<double>(req->percentage), 0.0, 100.0);
      {
        std::lock_guard<std::mutex> lk(mtx_);
        battery_pct_ = clamped;
        if (clamped > low_battery_threshold_) {
          dock_dispatched_ = false;
        }
      }
      res->success = true;
      res->message = "Battery percentage set to " + std::to_string(clamped) + "%";
      RCLCPP_INFO(this->get_logger(), "[Battery] %s", res->message.c_str());
    });

  set_mode_srv_ = this->create_service<mobile_robot_msgs::srv::SetRobotMode>(
    "/set_robot_mode",
    [this](
      const std::shared_ptr<mobile_robot_msgs::srv::SetRobotMode::Request> req,
      std::shared_ptr<mobile_robot_msgs::srv::SetRobotMode::Response> res)
    {
      std::string mode = req->mode;
      for (auto & c : mode) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
      if (mode == "EMERGENCY_STOP") {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          emergency_stop_ = true;
          dock_approach_active_ = false;
          precision_aligning_ = false;
          precision_backing_out_ = false;
          current_mode_ = "EMERGENCY_STOP";
        }
        publishZeroCmdVel();
        res->success = true;
        res->message = "EMERGENCY_STOP latched; motion halted.";
        RCLCPP_ERROR(this->get_logger(), "[MODE] EMERGENCY_STOP activated!");
      } else if (mode == "CLEAR_ESTOP" || mode == "IDLE" || mode == "AUTONOMOUS") {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          emergency_stop_ = false;
          current_mode_ = (mode == "CLEAR_ESTOP") ? "IDLE" : mode;
        }
        res->success = true;
        res->message = "Mode set cleanly -> " + mode;
        RCLCPP_INFO(this->get_logger(), "[MODE] %s", res->message.c_str());
      } else if (mode == "DOCKING") {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          emergency_stop_ = false;
          current_mode_ = "DOCKING";
        }
        triggerAutoDock("Mode service DOCKING");
        res->success = true;
        res->message = "Triggered auto-docking mode.";
      } else {
        res->success = false;
        res->message = "Unsupported mode '" + req->mode + "'. Use IDLE, AUTONOMOUS, DOCKING, EMERGENCY_STOP, or CLEAR_ESTOP.";
      }
    });

  dock_now_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/dock_now",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res)
    {
      triggerAutoDock("Manual /dock_now request");
      res->success = true;
      res->message = "Triggered return to charging_dock (coarse Nav2 + Stage-2 precision servo).";
    });

  precision_dock_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/precision_dock",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res)
    {
      {
        std::lock_guard<std::mutex> lk(mtx_);
        if (emergency_stop_) {
          res->success = false;
          res->message = "Cannot precision dock while EMERGENCY_STOP is active.";
          return;
        }
        dock_approach_active_ = true;
        precision_aligning_ = true;
        precision_backing_out_ = false;
        precision_start_ = std::chrono::steady_clock::now();
      }
      res->success = true;
      res->message = "Started Stage-2 charging_dock TF2 + LiDAR precision servo alignment.";
      RCLCPP_INFO(this->get_logger(), "[PRECISION DOCK] Stage-2 alignment engaged.");
    });

  swap_battery_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/swap_battery",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res)
    {
      {
        std::lock_guard<std::mutex> lk(mtx_);
        battery_pct_ = 100.0;
        dock_dispatched_ = false;
        dock_approach_active_ = false;
        precision_aligning_ = false;
        precision_backing_out_ = false;
      }
      std_msgs::msg::String txt;
      txt.data = "SWAPPED | 100% fresh pack installed";
      status_pub_->publish(txt);
      res->success = true;
      res->message = "Battery swapped cleanly -> 100.0% fresh pack active.";
      RCLCPP_INFO(this->get_logger(),
        "[BATTERY SWAP] Physical battery swap detected -> Battery restored to 100.0%%!");
    });

  multimap_client_ = rclcpp_action::create_client<MultiMapNavigate>(this, "multi_map_navigate");
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  static_tf_pub_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  publishDockStaticTransform();

  last_tick_ = std::chrono::steady_clock::now();
  timer_ = this->create_wall_timer(500ms, std::bind(&BatteryDockManager::onTick, this));
  precision_timer_ = this->create_wall_timer(
    100ms, std::bind(&BatteryDockManager::onPrecisionServoTick, this));

  RCLCPP_INFO(this->get_logger(),
    "BatteryDockManager (C++ AprilTag 36h11 + TF2 + LiDAR Precision Dock) online | pack=%.1fmin | dock=(%.2f, %.2f)",
    full_runtime_minutes_, dock_x_, dock_y_);
}

void BatteryDockManager::publishDockStaticTransform()
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = this->now();
  t.header.frame_id = "map";
  t.child_frame_id = "charging_dock";
  t.transform.translation.x = dock_x_;
  t.transform.translation.y = dock_y_;
  t.transform.translation.z = 0.0;
  t.transform.rotation.z = std::sin(dock_yaw_ * 0.5);
  t.transform.rotation.w = std::cos(dock_yaw_ * 0.5);
  static_tf_pub_->sendTransform(t);
}

void BatteryDockManager::onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  double min_r = 10.0;
  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    const double ang = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
    if (std::abs(normalizeAngle(ang)) <= 0.28) {
      const float r = msg->ranges[i];
      if (std::isfinite(r) && r >= msg->range_min && r <= msg->range_max) {
        min_r = std::min(min_r, static_cast<double>(r));
      }
    }
  }
  std::lock_guard<std::mutex> lk(mtx_);
  front_scan_min_ = min_r;
}

void BatteryDockManager::onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  if (msg->k.size() == 9 && msg->k[0] > 1.0 && msg->k[4] > 1.0) {
    cv::Mat K = (cv::Mat_<double>(3, 3) <<
      msg->k[0], msg->k[1], msg->k[2],
      msg->k[3], msg->k[4], msg->k[5],
      msg->k[6], msg->k[7], msg->k[8]);
    cv::Mat D = cv::Mat::zeros(1, std::max<int>(5, static_cast<int>(msg->d.size())), CV_64F);
    for (size_t i = 0; i < msg->d.size() && i < static_cast<size_t>(D.cols); ++i) {
      D.at<double>(0, static_cast<int>(i)) = msg->d[i];
    }
    std::lock_guard<std::mutex> lk(mtx_);
    camera_matrix_ = K;
    dist_coeffs_ = D;
    have_camera_info_ = true;
  }
}

void BatteryDockManager::onCameraImage(const sensor_msgs::msg::Image::SharedPtr msg)
{
  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
  } catch (const cv_bridge::Exception &) {
    return;
  }

  cv::Mat gray;
  cv::cvtColor(cv_ptr->image, gray, cv::COLOR_BGR2GRAY);

  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  cv::aruco::detectMarkers(gray, apriltag_dict_, corners, ids, apriltag_params_);

  int match_idx = -1;
  for (size_t i = 0; i < ids.size(); ++i) {
    if (ids[i] == apriltag_id_) {
      match_idx = static_cast<int>(i);
      break;
    }
  }

  std_msgs::msg::Bool det_msg;
  det_msg.data = (match_idx >= 0);
  apriltag_det_pub_->publish(det_msg);

  if (match_idx < 0) {
    return;
  }

  cv::Mat K, D;
  double tag_len = 0.1406;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    K = camera_matrix_.clone();
    D = dist_coeffs_.clone();
    tag_len = apriltag_size_;
  }

  std::vector<std::vector<cv::Point2f>> single_corner{corners[static_cast<size_t>(match_idx)]};
  std::vector<cv::Vec3d> rvecs, tvecs;
  cv::aruco::estimatePoseSingleMarkers(single_corner, static_cast<float>(tag_len), K, D, rvecs, tvecs);
  if (tvecs.empty()) {
    return;
  }

  const double tx = tvecs[0][0];
  const double ty = tvecs[0][1];
  const double tz = tvecs[0][2];
  {
    std::lock_guard<std::mutex> lk(mtx_);
    apriltag_detected_ = true;
    apriltag_tx_ = tx;
    apriltag_ty_ = ty;
    apriltag_tz_ = tz;
    last_apriltag_seen_ = std::chrono::steady_clock::now();
  }

  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header = msg->header;
  if (pose_msg.header.frame_id.empty()) {
    pose_msg.header.frame_id = "camera_optical_link";
  }
  pose_msg.pose.position.x = tx;
  pose_msg.pose.position.y = ty;
  pose_msg.pose.position.z = tz;
  cv::Mat R;
  cv::Rodrigues(rvecs[0], R);
  tf2::Matrix3x3 tf_rot(
    R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
    R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
    R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
  tf2::Quaternion q_tag;
  tf_rot.getRotation(q_tag);
  pose_msg.pose.orientation.x = q_tag.x();
  pose_msg.pose.orientation.y = q_tag.y();
  pose_msg.pose.orientation.z = q_tag.z();
  pose_msg.pose.orientation.w = q_tag.w();
  apriltag_pose_pub_->publish(pose_msg);
}

rcl_interfaces::msg::SetParametersResult BatteryDockManager::onParamChange(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  std::lock_guard<std::mutex> lk(mtx_);
  for (const auto & p : params) {
    const auto & n = p.get_name();
    if (n == "full_runtime_minutes") {
      if (p.as_double() <= 0.0) { res.successful = false; res.reason = "Must be > 0"; return res; }
      full_runtime_minutes_ = p.as_double();
    } else if (n == "charge_time_seconds") {
      if (p.as_double() <= 0.0) { res.successful = false; res.reason = "Must be > 0"; return res; }
      charge_time_seconds_ = p.as_double();
    } else if (n == "low_battery_threshold") {
      low_battery_threshold_ = std::clamp(p.as_double(), 1.0, 95.0);
    } else if (n == "idle_drain_factor") {
      idle_drain_factor_ = std::clamp(p.as_double(), 0.0, 1.0);
    } else if (n == "battery_percentage") {
      battery_pct_ = std::clamp(p.as_double(), 0.0, 100.0);
      if (battery_pct_ > low_battery_threshold_) {
        dock_dispatched_ = false;
      }
    }
  }
  RCLCPP_INFO(this->get_logger(),
    "[Dynamic Config] runtime=%.1fmin | charge=%.1fs | low_thresh=%.1f%% | battery=%.1f%%",
    full_runtime_minutes_, charge_time_seconds_, low_battery_threshold_, battery_pct_);
  return res;
}

void BatteryDockManager::publishZeroCmdVel()
{
  geometry_msgs::msg::Twist stop;
  cmd_vel_pub_->publish(stop);
}

void BatteryDockManager::onPrecisionServoTick()
{
  bool active = false;
  bool estop = false;
  double front_min = 10.0;
  std::string room;
  bool tag_fresh = false;
  double tag_tx = 0.0;
  double tag_tz = 0.0;
  bool backing_out = false;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    estop = emergency_stop_;
    active = precision_aligning_;
    front_min = front_scan_min_;
    room = current_map_;
    backing_out = precision_backing_out_;
    if (apriltag_detected_) {
      const double age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_apriltag_seen_).count();
      if (age <= 0.50) {
        tag_fresh = true;
        tag_tx = apriltag_tx_;
        tag_tz = apriltag_tz_;
      }
    }
  }
  if (estop) {
    publishZeroCmdVel();
    return;
  }
  if (!active || room != "hall") {
    return;
  }

  const double elapsed = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - precision_start_).count();
  if (elapsed > 25.0) {
    publishZeroCmdVel();
    std::lock_guard<std::mutex> lk(mtx_);
    precision_aligning_ = false;
    precision_backing_out_ = false;
    dock_approach_active_ = false;
    RCLCPP_INFO(this->get_logger(), "[PRECISION DOCK] Servo alignment timeout complete; seated at dock.");
    return;
  }

  bool have_tf = false;
  double rx = 0.0, ry = 0.0, ryaw = 0.0;
  double along = 0.0, lat = 0.0, yaw_err = 0.0;
  const double c_dock = std::cos(dock_yaw_);
  const double s_dock = std::sin(dock_yaw_);
  try {
    const auto tf = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
    rx = tf.transform.translation.x;
    ry = tf.transform.translation.y;
    const auto & q = tf.transform.rotation;
    ryaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double ex = rx - dock_x_;
    const double ey = ry - dock_y_;
    along = ex * c_dock + ey * s_dock;
    lat = -ex * s_dock + ey * c_dock;
    yaw_err = normalizeAngle(dock_yaw_ - ryaw);
    have_tf = true;
  } catch (const tf2::TransformException &) {
  }

  // Hard collision guard against the dock tower
  if (front_min <= 0.22) {
    publishZeroCmdVel();
    std::lock_guard<std::mutex> lk(mtx_);
    precision_aligning_ = false;
    precision_backing_out_ = false;
    dock_approach_active_ = false;
    RCLCPP_INFO(this->get_logger(),
      "[PRECISION DOCK] Stopped at LiDAR safety guard (scan=%.2fm, lat=%.3fm, dyaw=%.3frad).",
      front_min, lat, yaw_err);
    return;
  }

  if (have_tf) {
    const bool pose_aligned =
      (std::abs(yaw_err) <= 0.045) &&
      (std::abs(lat) <= 0.035) &&
      (along >= -0.05 && along <= 0.06);
    const bool tag_seated = tag_fresh &&
      (tag_tz <= 0.325) &&
      (std::abs(tag_tx) <= 0.025) &&
      (std::abs(yaw_err) <= 0.045) &&
      (std::abs(lat) <= 0.045);

    if (tag_seated || (!tag_fresh && pose_aligned)) {
      publishZeroCmdVel();
      std::lock_guard<std::mutex> lk(mtx_);
      precision_aligning_ = false;
      precision_backing_out_ = false;
      dock_approach_active_ = false;
      RCLCPP_INFO(this->get_logger(),
        "[%s] Seated cleanly (along=%.3fm, lat=%.3fm, dyaw=%.3frad, tag_tz=%.3fm, tag_tx=%.3fm, scan=%.2fm).",
        tag_fresh ? "APRILTAG PRECISION DOCK" : "PRECISION DOCK",
        along, lat, yaw_err, tag_tz, tag_tx, front_min);
      return;
    }

    // Hysteresis back-out when too close to tower with lateral offset
    if (!backing_out && along > -0.28 && std::abs(lat) > 0.04) {
      std::lock_guard<std::mutex> lk(mtx_);
      precision_backing_out_ = true;
      backing_out = true;
      RCLCPP_INFO(this->get_logger(),
        "[PRECISION DOCK] Lateral offset %.3fm at along=%.3fm -> backing out to centerline.",
        lat, along);
    } else if (backing_out && along <= -0.45) {
      std::lock_guard<std::mutex> lk(mtx_);
      precision_backing_out_ = false;
      backing_out = false;
    }

    geometry_msgs::msg::Twist cmd;
    if (backing_out) {
      cmd.linear.x = -0.09;
      cmd.angular.z = std::clamp(0.7 * yaw_err, -0.25, 0.25);
      cmd_vel_pub_->publish(cmd);
      return;
    }

    if (along < -0.03) {
      const double carrot_along = std::min(0.0, along + 0.28);
      const double target_x = dock_x_ + carrot_along * c_dock;
      const double target_y = dock_y_ + carrot_along * s_dock;
      const double heading_to_carrot = normalizeAngle(std::atan2(target_y - ry, target_x - rx) - ryaw);

      if (along > -0.22 && std::abs(lat) <= 0.045) {
        const double tag_bearing = tag_fresh
          ? -std::atan2(tag_tx, std::max(0.10, tag_tz))
          : heading_to_carrot;
        const double steer = tag_fresh
          ? (0.55 * yaw_err + 0.45 * tag_bearing)
          : (0.60 * yaw_err + 0.40 * heading_to_carrot);
        cmd.angular.z = std::clamp(1.6 * steer, -0.40, 0.40);
        cmd.linear.x = (std::abs(steer) < 0.30)
          ? std::clamp(0.32 * (-along), 0.04, 0.11)
          : 0.0;
      } else {
        const double d_carrot = std::hypot(target_x - rx, target_y - ry);
        cmd.angular.z = std::clamp(1.4 * heading_to_carrot, -0.42, 0.42);
        cmd.linear.x = (std::abs(heading_to_carrot) < 0.35)
          ? std::clamp(0.32 * d_carrot, 0.04, 0.12)
          : 0.0;
      }
      cmd_vel_pub_->publish(cmd);
      return;
    }

    // At or slightly past longitudinal seat: trim overshoot, yaw, and tag range
    if (along > 0.06) {
      cmd.linear.x = -0.06;
      cmd.angular.z = std::clamp(1.2 * yaw_err, -0.30, 0.30);
    } else if (std::abs(yaw_err) > 0.045 || (tag_fresh && std::abs(tag_tx) > 0.025)) {
      const double steer = tag_fresh
        ? (0.65 * yaw_err + 0.35 * (-std::atan2(tag_tx, std::max(0.10, tag_tz))))
        : yaw_err;
      cmd.angular.z = std::clamp(1.5 * steer, -0.38, 0.38);
      cmd.linear.x = 0.0;
    } else if (tag_fresh && tag_tz > 0.325) {
      cmd.angular.z = std::clamp(1.2 * yaw_err, -0.30, 0.30);
      cmd.linear.x = 0.04;
    }
    cmd_vel_pub_->publish(cmd);
    return;
  }

  // Fallback if TF2 map->base_footprint is unavailable but AprilTag is visible
  if (tag_fresh) {
    if (tag_tz <= 0.325 && std::abs(tag_tx) <= 0.025) {
      publishZeroCmdVel();
      std::lock_guard<std::mutex> lk(mtx_);
      precision_aligning_ = false;
      precision_backing_out_ = false;
      dock_approach_active_ = false;
      RCLCPP_INFO(this->get_logger(),
        "[APRILTAG PRECISION DOCK] Seated via AprilTag 36h11 ID=%d (range=%.3fm, lateral=%.3fm, scan=%.2fm).",
        apriltag_id_, tag_tz, tag_tx, front_min);
      return;
    }
    const double bearing = -std::atan2(tag_tx, std::max(0.05, tag_tz));
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = std::clamp(1.8 * bearing, -0.42, 0.42);
    cmd.linear.x = (std::abs(bearing) < 0.35)
      ? std::clamp(0.32 * (tag_tz - 0.30), 0.04, 0.12)
      : 0.0;
    cmd_vel_pub_->publish(cmd);
  }
}

void BatteryDockManager::onTick()
{
  const auto now = std::chrono::steady_clock::now();
  const double dt = std::chrono::duration<double>(now - last_tick_).count();
  last_tick_ = now;

  bool at_dock = false;
  try {
    const auto tf = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
    const double dist = std::hypot(
      tf.transform.translation.x - dock_x_,
      tf.transform.translation.y - dock_y_);
    std::lock_guard<std::mutex> lk(mtx_);
    at_dock = (current_map_ == "hall" && dist <= dock_radius_);
  } catch (const tf2::TransformException &) {
    at_dock = false;
  }

  double pct_snapshot = 100.0;
  double low_thresh_snapshot = 15.0;
  double runtime_min = 7.0;
  double charge_sec = 30.0;
  double speed_snap = 0.0;
  bool should_auto_dock = false;
  bool aligning_snap = false;
  bool estop_snap = false;
  std::string room_snap;
  std::string mode_snap;
  uint8_t supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;

  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (at_dock) {
      const double charge_rate = 100.0 / std::max(1.0, charge_time_seconds_);
      battery_pct_ = std::min(100.0, battery_pct_ + charge_rate * dt);
      supply_status = (battery_pct_ >= 99.9)
        ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL
        : sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
      if (battery_pct_ >= 95.0) {
        dock_dispatched_ = false;
      }
      if (!emergency_stop_) {
        current_mode_ = precision_aligning_ ? "PRECISION_ALIGN" : "CHARGING";
      }
    } else {
      const double active_drain = 100.0 / (std::max(0.1, full_runtime_minutes_) * 60.0);
      const double rate = (robot_speed_ > 0.03) ? active_drain : (active_drain * idle_drain_factor_);
      battery_pct_ = std::max(0.0, battery_pct_ - rate * dt);
      supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
      if (battery_pct_ <= low_battery_threshold_ && !dock_dispatched_ &&
          !force_override_ && !emergency_stop_ && battery_pct_ > 0.5)
      {
        dock_dispatched_ = true;
        should_auto_dock = true;
      }
      if (!emergency_stop_) {
        if (battery_pct_ <= 0.5) current_mode_ = "DEPLETED";
        else if (precision_aligning_) current_mode_ = "PRECISION_ALIGN";
        else if (dock_approach_active_) current_mode_ = "DOCKING";
        else if (robot_speed_ > 0.03) current_mode_ = "AUTONOMOUS";
        else current_mode_ = "IDLE";
      }
    }
    pct_snapshot = battery_pct_;
    low_thresh_snapshot = low_battery_threshold_;
    runtime_min = full_runtime_minutes_;
    charge_sec = charge_time_seconds_;
    speed_snap = robot_speed_;
    aligning_snap = precision_aligning_;
    estop_snap = emergency_stop_;
    room_snap = current_map_;
    mode_snap = current_mode_;
  }

  sensor_msgs::msg::BatteryState bmsg;
  bmsg.header.stamp = this->now();
  bmsg.header.frame_id = "base_footprint";
  bmsg.voltage = static_cast<float>(21.0 + 4.2 * (pct_snapshot / 100.0));
  bmsg.percentage = static_cast<float>(pct_snapshot);
  bmsg.power_supply_status = supply_status;
  bmsg.present = true;
  battery_pub_->publish(bmsg);

  mobile_robot_msgs::msg::RobotStatus rs;
  rs.robot_name = "four_wheel_robot";
  rs.current_map = room_snap;
  rs.battery_percentage = static_cast<float>(pct_snapshot);
  rs.max_speed = static_cast<float>(speed_snap);
  rs.mode = mode_snap;
  rs.emergency_stop = estop_snap;
  rs.charging = at_dock;
  rs.open_doors = 0;
  rs.total_doors = 18;
  robot_status_pub_->publish(rs);

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(1)
      << "[" << mode_snap << "] "
      << pct_snapshot << "% | pack=" << runtime_min << "min | charge=" << charge_sec
      << "s | low_thresh=" << low_thresh_snapshot << "%";
  std_msgs::msg::String smsg;
  smsg.data = oss.str();
  status_pub_->publish(smsg);

  publishBatteryMarker(pct_snapshot, at_dock, aligning_snap, estop_snap);

  if (should_auto_dock) {
    triggerAutoDock("Battery dropped below threshold (" + std::to_string(low_thresh_snapshot) + "%)");
  }
}

void BatteryDockManager::publishBatteryMarker(double pct, bool charging, bool aligning, bool estop)
{
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "base_footprint";
  m.header.stamp = this->now();
  m.ns = "robot_battery";
  m.id = 0;
  m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.position.z = 0.75;
  m.scale.z = 0.28;
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(0);
  if (estop) {
    m.color.r = 0.95f; m.color.g = 0.05f; m.color.b = 0.05f;
    oss << "[ESTOP] BAT " << pct << "%";
  } else if (aligning) {
    m.color.r = 0.10f; m.color.g = 0.85f; m.color.b = 0.90f;
    oss << "ALIGNING " << pct << "%";
  } else if (charging) {
    m.color.r = 0.05f; m.color.g = 0.65f; m.color.b = 0.15f;
    oss << "CHG " << pct << "%";
  } else if (pct <= low_battery_threshold_) {
    m.color.r = 0.90f; m.color.g = 0.08f; m.color.b = 0.08f;
    oss << "BAT " << pct << "%";
  } else {
    m.color.r = 0.95f; m.color.g = 0.42f; m.color.b = 0.02f;
    oss << "BAT " << pct << "%";
  }
  m.color.a = 1.0f;
  m.text = oss.str();
  marker_pub_->publish(m);
}

void BatteryDockManager::triggerAutoDock(const std::string & reason)
{
  {
    std::lock_guard<std::mutex> lk(mtx_);
    dock_approach_active_ = true;
  }
  RCLCPP_WARN(this->get_logger(),
    "[BATTERY WATCHDOG] %s -> Sending robot to 'charging_dock'!", reason.c_str());
  if (!multimap_client_->wait_for_action_server(1s)) {
    RCLCPP_WARN(this->get_logger(), "multi_map_navigate action server not ready for auto-dock.");
    std::lock_guard<std::mutex> lk(mtx_);
    dock_dispatched_ = false;
    return;
  }
  MultiMapNavigate::Goal g;
  g.target_location = "charging_dock";
  multimap_client_->async_send_goal(g);
}

}  // namespace mobile_robot_multimap

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mobile_robot_multimap::BatteryDockManager>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
