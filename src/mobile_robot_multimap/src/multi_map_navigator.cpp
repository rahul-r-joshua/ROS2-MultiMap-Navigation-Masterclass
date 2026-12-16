/*
 * ================================================================================
 * Milestone 5 — C++ MultiMapNavigator Action Server Implementation
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Executes Dijkstra shortest-path routing across room maps, on-the-fly
 * map switching (/map_server/load_map), preemption, and dynamic max_speed.
 * ================================================================================
 */

#include "mobile_robot_multimap/multi_map_navigator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <future>
#include <thread>

#include "tf2/exceptions.h"

namespace mobile_robot_multimap
{

using namespace std::chrono_literals;
namespace fs = std::filesystem;

MultiMapNavigator::MultiMapNavigator(const rclcpp::NodeOptions & options)
: Node("multi_map_navigator", options)
{
  const std::string db_path = this->declare_parameter<std::string>("database_path", "");
  maps_dir_ = this->declare_parameter<std::string>("maps_directory", "");
  current_map_ = this->declare_parameter<std::string>("initial_map", "hall");
  bt_nav_action_name_ = this->declare_parameter<std::string>(
    "bt_nav_action_name", "/bt_navigator/navigate_to_pose");
  auto_wormhole_switch_ = this->declare_parameter<bool>("auto_wormhole_switch", true);
  const bool auto_door_detect = this->declare_parameter<bool>("auto_door_detect", true);
  const double full_runtime_minutes = this->declare_parameter<double>("full_runtime_minutes", 7.0);
  const double charge_time_seconds = this->declare_parameter<double>("charge_time_seconds", 30.0);
  const double low_battery_threshold = this->declare_parameter<double>("low_battery_threshold", 15.0);
  const double dock_resume_threshold = this->declare_parameter<double>("dock_resume_threshold", 95.0);
  const double safety_margin_pct = this->declare_parameter<double>("safety_margin_pct", 5.0);
  max_speed_ = std::clamp(this->declare_parameter<double>("max_speed", 0.35), 0.05, 1.0);
  user_max_speed_ = max_speed_;
  const double robot_nominal_speed = this->declare_parameter<double>(
    "robot_nominal_speed", max_speed_);
  reset_doors_on_startup_ = this->declare_parameter<bool>("reset_doors_on_startup", true);
  reset_zones_on_startup_ = this->declare_parameter<bool>("reset_zones_on_startup", true);
  force_goal_param_ = this->declare_parameter<bool>("force_goal", false);
  const bool auto_resume_after_charge = this->declare_parameter<bool>(
    "auto_resume_after_charge", true);

  if (db_path.empty() || maps_dir_.empty()) {
    RCLCPP_FATAL(this->get_logger(), "Parameters 'database_path' and 'maps_directory' must be set.");
    throw std::runtime_error("Missing required parameters");
  }

  db_ = std::make_unique<WormholeDatabase>(db_path);
  if (!db_->isOpen()) {
    RCLCPP_FATAL(this->get_logger(), "Failed to open wormhole DB '%s': %s",
      db_path.c_str(), db_->lastError().c_str());
    throw std::runtime_error("SQLite database open failed");
  }

  if (reset_doors_on_startup_) {
    if (db_->resetAllDoorsOpen()) {
      RCLCPP_INFO(this->get_logger(), "[Startup] Reset all wormhole doors to OPEN.");
    } else {
      RCLCPP_WARN(this->get_logger(), "[Startup] Failed resetting doors: %s", db_->lastError().c_str());
    }
  }
  if (reset_zones_on_startup_) {
    if (db_->resetDefaultZones()) {
      RCLCPP_INFO(this->get_logger(),
        "[Startup] Cleared session zones & disabled default zones (set reset_zones_on_startup:=false to persist).");
    } else {
      RCLCPP_WARN(this->get_logger(), "[Startup] Failed resetting zones: %s", db_->lastError().c_str());
    }
  }

  if (!db_->roomExists(current_map_)) {
    RCLCPP_WARN(this->get_logger(),
      "Initial map '%s' not found in rooms table.", current_map_.c_str());
  }
  cached_edges_ = db_->getAllEdges(false);
  cached_zones_ = db_->getAllZones(false);

  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&MultiMapNavigator::onParameterChange, this, std::placeholders::_1));

  nav2_client_ = rclcpp_action::create_client<NavigateToPose>(this, bt_nav_action_name_);
  self_client_ = rclcpp_action::create_client<MultiMapNavigate>(this, "multi_map_navigate");
  load_map_client_ = this->create_client<nav2_msgs::srv::LoadMap>("/map_server/load_map");
  clear_global_client_ = this->create_client<nav2_msgs::srv::ClearEntireCostmap>(
    "/global_costmap/clear_entirely_global_costmap");
  clear_local_client_ = this->create_client<nav2_msgs::srv::ClearEntireCostmap>(
    "/local_costmap/clear_entirely_local_costmap");
  controller_param_client_ = this->create_client<rcl_interfaces::srv::SetParameters>(
    "/controller_server/set_parameters");
  diff_drive_param_client_ = this->create_client<rcl_interfaces::srv::SetParameters>(
    "/diff_drive_controller/set_parameters");

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    std::bind(&MultiMapNavigator::onScan, this, std::placeholders::_1));
  goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/goal_pose", 10,
    std::bind(&MultiMapNavigator::onGoalPoseBridge, this, std::placeholders::_1));

  initial_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/initialpose", 10);
  current_map_pub_ = this->create_publisher<std_msgs::msg::String>("/current_map", 10);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/wormhole_markers", 10);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Attach optional extension modules if compiled into the workspace
  NavigatorContext ctx = buildContext();
#ifdef HAS_BATTERY_GUARD
  BatteryConfig bcfg;
  bcfg.full_runtime_minutes = full_runtime_minutes;
  bcfg.charge_time_seconds = charge_time_seconds;
  bcfg.low_battery_threshold = low_battery_threshold;
  bcfg.dock_resume_threshold = dock_resume_threshold;
  bcfg.safety_margin_pct = safety_margin_pct;
  bcfg.robot_nominal_speed = robot_nominal_speed;
  bcfg.force_goal = force_goal_param_;
  bcfg.auto_resume_after_charge = auto_resume_after_charge;
  battery_guard_ = std::make_unique<BatteryGuard>(ctx, bcfg);
#else
  (void)full_runtime_minutes;
  (void)charge_time_seconds;
  (void)low_battery_threshold;
  (void)dock_resume_threshold;
  (void)safety_margin_pct;
  (void)robot_nominal_speed;
  (void)auto_resume_after_charge;
#endif
#ifdef HAS_DOOR_MANAGER
  door_mgr_ = std::make_unique<DoorManager>(ctx, auto_door_detect);
#else
  (void)auto_door_detect;
#endif
#ifdef HAS_ZONE_MANAGER
  zone_mgr_ = std::make_unique<ZoneManager>(ctx);
#endif
#ifdef HAS_PATROL_MANAGER
  patrol_mgr_ = std::make_unique<PatrolManager>(ctx);
#endif

  action_server_ = rclcpp_action::create_server<MultiMapNavigate>(
    this,
    "multi_map_navigate",
    std::bind(&MultiMapNavigator::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&MultiMapNavigator::handleCancel, this, std::placeholders::_1),
    std::bind(&MultiMapNavigator::handleAccepted, this, std::placeholders::_1));

  nav2_proxy_server_ = rclcpp_action::create_server<NavigateToPose>(
    this,
    "navigate_to_pose",
    std::bind(&MultiMapNavigator::handleNav2ProxyGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&MultiMapNavigator::handleNav2ProxyCancel, this, std::placeholders::_1),
    std::bind(&MultiMapNavigator::handleNav2ProxyAccepted, this, std::placeholders::_1));

  status_timer_ = this->create_wall_timer(
    100ms, std::bind(&MultiMapNavigator::publishCurrentMapAndMarkers, this));
  monitor_timer_ = this->create_wall_timer(
    200ms, std::bind(&MultiMapNavigator::autoWormholeMonitor, this));
  speed_init_timer_ = this->create_wall_timer(
    2s, [this]() {
      if (controller_param_client_->service_is_ready()) {
        applyMaxSpeed(max_speed_);
        speed_init_timer_->cancel();
      }
    });

  RCLCPP_INFO(this->get_logger(),
    "MultiMapNavigator (C++ Modular Dijkstra + max_speed=%.2f m/s) ready | map='%s' | edges=%zu",
    max_speed_, current_map_.c_str(), cached_edges_.size());
}

NavigatorContext MultiMapNavigator::buildContext()
{
  NavigatorContext ctx;
  ctx.node = this;
  ctx.db = db_.get();
  ctx.db_mtx = &db_mtx_;
  ctx.cached_edges = &cached_edges_;
  ctx.cached_zones = &cached_zones_;
  ctx.tf_buffer = tf_buffer_.get();

  ctx.get_current_map = [this]() { return current_map_; };
  ctx.get_robot_pose = [this](double & x, double & y, double & yaw) {
    return getRobotPoseInMap(x, y, yaw);
  };
  ctx.get_latest_scan = [this]() {
    std::lock_guard<std::mutex> lk(scan_mtx_);
    return latest_scan_;
  };
  ctx.make_pose_stamped = [](double x, double y, double yaw, const rclcpp::Time & stamp) {
    return makePoseStamped(x, y, yaw, stamp);
  };
  ctx.quat_to_yaw = [](const geometry_msgs::msg::Quaternion & q) { return quatToYaw(q); };
  ctx.clear_costmaps_async = [this]() {
    std::thread([this]() { clearCostmaps(); }).detach();
  };
  ctx.publish_markers = [this]() { publishCurrentMapAndMarkers(); };
  ctx.apply_max_speed = [this](double spd, bool upd) { applyMaxSpeed(spd, upd); };
  ctx.get_user_max_speed = [this]() { return user_max_speed_; };
  ctx.get_max_speed = [this]() { return max_speed_; };

  ctx.is_goal_active = [this]() { return goal_active_.load(); };
  ctx.set_goal_active = [this](bool v) { goal_active_.store(v); };
  ctx.is_preempt_requested = [this]() { return preempt_requested_.load(); };
  ctx.set_preempt_requested = [this](bool v) { preempt_requested_.store(v); };
  ctx.worker_mutex = [this]() -> std::mutex & { return worker_mtx_; };

  ctx.get_nav2_client = [this]() { return nav2_client_; };
  ctx.resolve_target = [this](
    const std::string & tl, const std::string & rm, const geometry_msgs::msg::PoseStamped & rp,
    std::string & om, geometry_msgs::msg::PoseStamped & op, std::string & ol, std::string & err) {
    return resolveTarget(tl, rm, rp, om, op, ol, err);
  };
  ctx.execute_navigation_task = [this](
    const std::string & rm, const geometry_msgs::msg::PoseStamped & rp, const std::string & lbl,
    bool skip_bat, bool force_g, const NavStatusCb & scb, const NavCancelCheck & icb,
    bool & wc, std::string & err) {
    return executeNavigationTask(rm, rp, lbl, skip_bat, force_g, scb, icb, wc, err);
  };
  ctx.route_and_navigate = [this](
    const std::string & tm, const geometry_msgs::msg::PoseStamped & tp,
    const NavStatusCb & scb, const NavCancelCheck & icb, bool & wc, std::string & err) {
    return routeAndNavigate(tm, tp, scb, icb, wc, err);
  };

  ctx.get_battery_pct = [this]() { return currentBatteryPct(); };
  ctx.is_battery_depleted = [this]() {
#ifdef HAS_BATTERY_GUARD
    return battery_guard_ && battery_guard_->isDepleted();
#else
    return false;
#endif
  };
  ctx.wait_for_battery_swap = [this](const NavStatusCb & scb, const NavCancelCheck & icb, bool & wc) {
#ifdef HAS_BATTERY_GUARD
    return battery_guard_ ? battery_guard_->waitForBatterySwapIfDepleted(scb, icb, wc) : true;
#else
    (void)scb; (void)icb; (void)wc;
    return true;
#endif
  };
  ctx.is_low_battery_detour_active = [this]() {
#ifdef HAS_BATTERY_GUARD
    return battery_guard_ && battery_guard_->isLowBatteryDetourActive();
#else
    return false;
#endif
  };
  ctx.detour_and_charge = [this](
    const NavStatusCb & scb, const NavCancelCheck & icb, bool & wc, std::string & err) {
#ifdef HAS_BATTERY_GUARD
    return battery_guard_ ? battery_guard_->detourAndCharge(scb, icb, wc, err) : true;
#else
    (void)scb; (void)icb; (void)wc; (void)err;
    return true;
#endif
  };
  ctx.should_auto_resume_after_charge = [this]() {
#ifdef HAS_BATTERY_GUARD
    return battery_guard_ ? battery_guard_->shouldAutoResumeAfterCharge() : true;
#else
    return true;
#endif
  };
  return ctx;
}

void MultiMapNavigator::applyMaxSpeed(double speed_mps, bool update_user_speed)
{
  const double clamped = std::clamp(speed_mps, 0.05, 1.0);
  max_speed_ = clamped;
  if (update_user_speed) {
    user_max_speed_ = clamped;
  }
#ifdef HAS_BATTERY_GUARD
  if (battery_guard_) {
    battery_guard_->setNominalSpeed(clamped);
  }
#endif

  if (diff_drive_param_client_->wait_for_service(300ms)) {
    auto dd_req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    rcl_interfaces::msg::Parameter p_max;
    p_max.name = "linear.x.max_velocity";
    p_max.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
    p_max.value.double_value = std::max(1.0, clamped);
    rcl_interfaces::msg::Parameter p_min;
    p_min.name = "linear.x.min_velocity";
    p_min.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
    p_min.value.double_value = -std::max(1.0, clamped);
    dd_req->parameters.push_back(p_max);
    dd_req->parameters.push_back(p_min);
    diff_drive_param_client_->async_send_request(dd_req);
  }

  if (!controller_param_client_->wait_for_service(300ms)) {
    return;
  }
  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  rcl_interfaces::msg::Parameter p;
  p.name = "FollowPath.desired_linear_vel";
  p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  p.value.double_value = clamped;
  req->parameters.push_back(p);
  controller_param_client_->async_send_request(req);
  RCLCPP_INFO(this->get_logger(),
    "[Dynamic Speed] FollowPath.desired_linear_vel = %.2f m/s (diff_drive limit unlocked)", clamped);
}

rcl_interfaces::msg::SetParametersResult MultiMapNavigator::onParameterChange(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  for (const auto & p : params) {
    if (p.get_name() == "max_speed") {
      if (p.as_double() < 0.05 || p.as_double() > 1.0) {
        res.successful = false;
        res.reason = "max_speed must be in [0.05, 1.0] m/s";
        return res;
      }
      applyMaxSpeed(p.as_double());
    } else if (p.get_name() == "force_goal") {
      force_goal_param_ = p.as_bool();
    } else if (p.get_name() == "auto_wormhole_switch") {
      auto_wormhole_switch_ = p.as_bool();
    } else if (p.get_name() == "auto_door_detect") {
#ifdef HAS_DOOR_MANAGER
      if (door_mgr_) {
        door_mgr_->setAutoDoorDetect(p.as_bool());
      }
#endif
    }
  }
#ifdef HAS_BATTERY_GUARD
  if (battery_guard_) {
    battery_guard_->updateParams(params);
  }
#endif
  return res;
}

void MultiMapNavigator::onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(scan_mtx_);
  latest_scan_ = msg;
}

float MultiMapNavigator::currentBatteryPct() const
{
#ifdef HAS_BATTERY_GUARD
  return battery_guard_ ? battery_guard_->currentBatteryPct() : 100.0f;
#else
  return 100.0f;
#endif
}

void MultiMapNavigator::onGoalPoseBridge(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::optional<std::string> target_room;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    target_room = db_->findRoomAtPoint(msg->pose.position.x, msg->pose.position.y);
  }
  if (!target_room.has_value()) {
    RCLCPP_WARN(this->get_logger(),
      "[RViz /goal_pose Bridge] Point (%.2f, %.2f) is outside all mapped rooms.",
      msg->pose.position.x, msg->pose.position.y);
    return;
  }

  RCLCPP_INFO(this->get_logger(),
    "[RViz /goal_pose Bridge] Clicked (%.2f, %.2f) -> resolved room '%s'; dispatching MultiMapNavigate!",
    msg->pose.position.x, msg->pose.position.y, target_room->c_str());

  if (!self_client_->wait_for_action_server(1s)) {
    RCLCPP_WARN(this->get_logger(), "Self multi_map_navigate client not ready.");
    return;
  }
  MultiMapNavigate::Goal g;
  g.target_map = *target_room;
  g.target_pose = *msg;
  if (g.target_pose.header.frame_id.empty()) {
    g.target_pose.header.frame_id = "map";
  }
  self_client_->async_send_goal(g);
}

rclcpp_action::GoalResponse MultiMapNavigator::handleGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const MultiMapNavigate::Goal> goal)
{
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    if (!goal->target_location.empty()) {
      if (!db_->getLocation(goal->target_location).has_value() &&
        !db_->getRoomInfo(goal->target_location).has_value())
      {
        RCLCPP_WARN(this->get_logger(),
          "Rejecting goal: unknown semantic location or room '%s'.",
          goal->target_location.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
    } else if (goal->target_map.empty() || !db_->roomExists(goal->target_map)) {
      RCLCPP_WARN(this->get_logger(),
        "Rejecting goal: unknown target_map '%s'.", goal->target_map.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
  }

  if (goal_active_.load()) {
    RCLCPP_INFO(this->get_logger(),
      "[Preempt] New MultiMapNavigate goal received -> preempting active mission.");
    preempt_requested_.store(true);
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MultiMapNavigator::handleCancel(
  const std::shared_ptr<GoalHandleMultiMap>)
{
  RCLCPP_INFO(this->get_logger(), "Cancellation requested for MultiMapNavigate goal.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MultiMapNavigator::handleAccepted(const std::shared_ptr<GoalHandleMultiMap> goal_handle)
{
  std::thread{std::bind(&MultiMapNavigator::executeGoal, this, goal_handle)}.detach();
}

rclcpp_action::GoalResponse MultiMapNavigator::handleNav2ProxyGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const NavigateToPose::Goal> goal)
{
  std::optional<std::string> target_room;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    target_room = db_->findRoomAtPoint(
      goal->pose.pose.position.x, goal->pose.pose.position.y);
  }
  if (!target_room.has_value()) {
    RCLCPP_WARN(this->get_logger(),
      "[RViz Nav2 Goal] Rejecting point (%.2f, %.2f): outside mapped rooms.",
      goal->pose.pose.position.x, goal->pose.pose.position.y);
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (goal_active_.load()) {
    RCLCPP_INFO(this->get_logger(),
      "[Preempt] New /navigate_to_pose goal received -> preempting active mission.");
    preempt_requested_.store(true);
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MultiMapNavigator::handleNav2ProxyCancel(
  const std::shared_ptr<GoalHandleNav2Server>)
{
  RCLCPP_INFO(this->get_logger(), "Cancellation requested for /navigate_to_pose goal.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MultiMapNavigator::handleNav2ProxyAccepted(
  const std::shared_ptr<GoalHandleNav2Server> goal_handle)
{
  std::thread{std::bind(&MultiMapNavigator::executeNav2ProxyGoal, this, goal_handle)}.detach();
}

void MultiMapNavigator::executeNav2ProxyGoal(
  const std::shared_ptr<GoalHandleNav2Server> goal_handle)
{
  std::lock_guard<std::mutex> worker_lk(worker_mtx_);
  preempt_requested_.store(false);

  struct ActiveGuard
  {
    std::atomic<bool> & flag;
    explicit ActiveGuard(std::atomic<bool> & f) : flag(f) { flag.store(true); }
    ~ActiveGuard() { flag.store(false); }
  } guard{goal_active_};

  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<NavigateToPose::Result>();

  const double gx = goal->pose.pose.position.x;
  const double gy = goal->pose.pose.position.y;
  std::optional<std::string> resolved_room;
  std::optional<LocationInfo> dock_loc;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    resolved_room = db_->findRoomAtPoint(gx, gy);
    dock_loc = db_->getLocation("charging_dock");
  }
  if (!resolved_room.has_value()) {
    goal_handle->abort(result);
    return;
  }

  std::string target_map = *resolved_room;
  geometry_msgs::msg::PoseStamped target_pose = goal->pose;
  if (target_pose.header.frame_id.empty()) {
    target_pose.header.frame_id = "map";
  }
  std::string target_label = "Nav2 Goal (" + target_map + ")";
  bool is_dock_goal = false;

  if (dock_loc.has_value() && target_map == dock_loc->room_name &&
    std::hypot(gx - (dock_loc->x + 0.15), gy - dock_loc->y) <= 0.85)
  {
    target_pose = makePoseStamped(dock_loc->x, dock_loc->y, dock_loc->yaw, this->now());
    target_label = "charging_dock";
    is_dock_goal = true;
    RCLCPP_INFO(this->get_logger(),
      "[RViz Nav2 Goal] Clicked (%.2f, %.2f) near charging_dock -> routing to dock (%.2f, %.2f)!",
      gx, gy, dock_loc->x, dock_loc->y);
  } else {
    RCLCPP_INFO(this->get_logger(),
      "[RViz Nav2 Goal] Routing across maps to (%.2f, %.2f) inside room '%s'.",
      gx, gy, target_map.c_str());
  }

#ifdef HAS_BATTERY_GUARD
  if (battery_guard_) {
    battery_guard_->publishDockApproach(is_dock_goal);
  }
#endif

  NavStatusCb status_cb = [this, goal_handle](const std::string &, float dist, float) {
    auto fb = std::make_shared<NavigateToPose::Feedback>();
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    if (getRobotPoseInMap(rx, ry, ryaw)) {
      fb->current_pose = makePoseStamped(rx, ry, ryaw, this->now());
    }
    fb->distance_remaining = dist;
    goal_handle->publish_feedback(fb);
  };
  NavCancelCheck is_canceled = [this, goal_handle]() {
    return goal_handle->is_canceling() || preempt_requested_.load();
  };

  bool was_canceled = false;
  std::string err;
  if (!executeNavigationTask(
      target_map, target_pose, target_label, is_dock_goal, force_goal_param_,
      status_cb, is_canceled, was_canceled, err))
  {
    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
    } else {
      RCLCPP_ERROR(this->get_logger(), "[RViz Nav2 Goal] Failed: %s", err.c_str());
      goal_handle->abort(result);
    }
    return;
  }

  RCLCPP_INFO(this->get_logger(),
    "[RViz Nav2 Goal] Goal succeeded -> reached '%s' in '%s'.",
    target_label.c_str(), current_map_.c_str());
  goal_handle->succeed(result);
}

bool MultiMapNavigator::isEdgeStillOpen(
  const std::string & from_map,
  const std::string & to_map)
{
#ifdef HAS_DOOR_MANAGER
  if (door_mgr_) {
    return door_mgr_->isEdgeStillOpen(from_map, to_map);
  }
#endif
  std::lock_guard<std::mutex> lk(db_mtx_);
  for (const auto & e : cached_edges_) {
    if (e.from_map == from_map && e.to_map == to_map) {
      return e.is_open;
    }
  }
  return false;
}

bool MultiMapNavigator::resolveTarget(
  const std::string & target_location,
  const std::string & requested_map,
  const geometry_msgs::msg::PoseStamped & requested_pose,
  std::string & out_map,
  geometry_msgs::msg::PoseStamped & out_pose,
  std::string & out_label,
  std::string & error_msg)
{
  out_map = requested_map;
  out_pose = requested_pose;
  out_label = requested_map;

  if (!target_location.empty()) {
    std::optional<LocationInfo> loc;
    std::optional<RoomInfo> room;
    {
      std::lock_guard<std::mutex> lk(db_mtx_);
      loc = db_->getLocation(target_location);
      if (!loc.has_value()) {
        room = db_->getRoomInfo(target_location);
      }
    }
    if (loc.has_value()) {
      out_map = loc->room_name;
      out_pose = makePoseStamped(loc->x, loc->y, loc->yaw, this->now());
      out_label = loc->name + " (" + loc->room_name + ")";
      return true;
    }
    if (room.has_value()) {
      out_map = room->name;
      out_pose = makePoseStamped(room->spawn_x, room->spawn_y, 0.0, this->now());
      out_label = room->label + " (" + room->name + ")";
      return true;
    }
    error_msg = "Unknown target_location or room '" + target_location + "'";
    return false;
  }

  std::optional<RoomInfo> room;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    room = db_->getRoomInfo(out_map);
  }
  if (!room.has_value()) {
    error_msg = "Unknown target_map '" + out_map + "'";
    return false;
  }
  if (std::hypot(out_pose.pose.position.x, out_pose.pose.position.y) < 1e-4 &&
    std::abs(out_pose.pose.orientation.w) < 1e-4)
  {
    out_pose = makePoseStamped(room->spawn_x, room->spawn_y, 0.0, this->now());
    out_label = room->label + " (" + room->name + ")";
  }
  if (out_pose.header.frame_id.empty()) {
    out_pose.header.frame_id = "map";
  }
  return true;
}

void MultiMapNavigator::executeGoal(const std::shared_ptr<GoalHandleMultiMap> goal_handle)
{
  std::lock_guard<std::mutex> worker_lk(worker_mtx_);
  preempt_requested_.store(false);

  struct ActiveGuard
  {
    std::atomic<bool> & flag;
    explicit ActiveGuard(std::atomic<bool> & f) : flag(f) { flag.store(true); }
    ~ActiveGuard() { flag.store(false); }
  } guard{goal_active_};

  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<MultiMapNavigate::Result>();

  std::string resolved_map, target_label, err;
  geometry_msgs::msg::PoseStamped resolved_pose;
  if (!resolveTarget(
      goal->target_location, goal->target_map, goal->target_pose,
      resolved_map, resolved_pose, target_label, err))
  {
    result->success = false;
    result->final_map = current_map_;
    result->message = err;
    goal_handle->abort(result);
    return;
  }

  const bool force_mode = goal->force_goal || force_goal_param_;
  const bool skip_battery_check = (goal->target_location == "charging_dock") ||
    (resolved_map == "hall" &&
    std::hypot(resolved_pose.pose.position.x - 5.40, resolved_pose.pose.position.y - (-1.20)) <= 0.85);

#ifdef HAS_BATTERY_GUARD
  if (battery_guard_) {
    battery_guard_->publishDockApproach(skip_battery_check);
  }
#endif

  NavStatusCb status_cb = [this, goal_handle](const std::string & st, float dist, float bat) {
    auto fb = std::make_shared<MultiMapNavigate::Feedback>();
    fb->current_map = current_map_;
    fb->status = st;
    fb->distance_remaining = dist;
    fb->battery_percentage = bat;
    goal_handle->publish_feedback(fb);
  };
  NavCancelCheck is_canceled = [this, goal_handle]() {
    return goal_handle->is_canceling() || preempt_requested_.load();
  };

  bool was_canceled = false;
  if (!executeNavigationTask(
      resolved_map, resolved_pose, target_label, skip_battery_check, force_mode,
      status_cb, is_canceled, was_canceled, err))
  {
    result->success = false;
    result->final_map = current_map_;
    if (goal_handle->is_canceling()) {
      result->message = "Goal canceled.";
      goal_handle->canceled(result);
    } else if (was_canceled) {
      result->message = "Preempted by new goal.";
      goal_handle->abort(result);
    } else {
      result->message = err;
      RCLCPP_ERROR(this->get_logger(), "%s", err.c_str());
      goal_handle->abort(result);
    }
    return;
  }

  result->success = true;
  result->final_map = current_map_;
  result->message = "Reached '" + target_label + "' in '" + current_map_ + "'.";
  RCLCPP_INFO(this->get_logger(), "%s", result->message.c_str());
  goal_handle->succeed(result);
}

bool MultiMapNavigator::executeNavigationTask(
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
#ifdef HAS_BATTERY_GUARD
  if (battery_guard_) {
    return battery_guard_->executeNavigationTask(
      resolved_map, resolved_pose, target_label, skip_battery_check, force_goal,
      status_cb, is_canceled, was_canceled, error_msg);
  }
#endif
  (void)target_label;
  (void)skip_battery_check;
  (void)force_goal;
  return routeAndNavigate(
    resolved_map, resolved_pose, status_cb, is_canceled, was_canceled, error_msg);
}

bool MultiMapNavigator::routeAndNavigate(
  const std::string & target_map,
  const geometry_msgs::msg::PoseStamped & target_pose,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
  was_canceled = false;
  int replan_guard = 0;

  while (current_map_ != target_map && replan_guard++ < 16) {
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    getRobotPoseInMap(rx, ry, ryaw);

    std::pair<std::vector<WormholeEdge>, double> dijkstra_res;
    {
      std::lock_guard<std::mutex> lk(db_mtx_);
      dijkstra_res = db_->findShortestPath(
        current_map_, target_map, rx, ry,
        target_pose.pose.position.x, target_pose.pose.position.y);
    }
    WormholeEdge next_edge;
    double est_dist = dijkstra_res.second;
    std::size_t hop_count = dijkstra_res.first.size();
    if (!dijkstra_res.first.empty()) {
      next_edge = dijkstra_res.first.front();
    } else {
#ifdef HAS_DOOR_MANAGER
      std::pair<std::vector<WormholeEdge>, double> any_res;
      {
        std::lock_guard<std::mutex> lk(db_mtx_);
        any_res = db_->findShortestPath(
          current_map_, target_map, rx, ry,
          target_pose.pose.position.x, target_pose.pose.position.y, false);
      }
      if (!any_res.first.empty() && any_res.first.front().is_open) {
        next_edge = any_res.first.front();
        est_dist = any_res.second;
        hop_count = any_res.first.size();
        RCLCPP_INFO(this->get_logger(),
          "[WAIT-AT-DOOR] Traversing open corridor '%s -> %s' toward closed doorway on route to '%s'.",
          next_edge.from_map.c_str(), next_edge.to_map.c_str(), target_map.c_str());
      } else if (door_mgr_) {
        if (door_mgr_->waitAtClosedDoorUntilOpenOrPreempted(
            target_map, target_pose, status_cb, is_canceled, was_canceled, error_msg))
        {
          replan_guard = 0;
          continue;
        }
        return false;
      } else {
        error_msg = "No open wormhole path found from '" + current_map_ + "' to '" + target_map + "'.";
        return false;
      }
#else
      error_msg = "No open wormhole path found from '" + current_map_ + "' to '" + target_map + "'.";
      return false;
#endif
    }

    RCLCPP_INFO(this->get_logger(),
      "Dijkstra planned %zu-hop route (%s -> %s, est_dist=%.2fm)",
      hop_count, current_map_.c_str(), target_map.c_str(), est_dist);

    const WormholeResult wr = driveThroughWormhole(next_edge, status_cb, is_canceled, error_msg);
    if (wr == WormholeResult::DOOR_CLOSED_REPLAN) {
      RCLCPP_WARN(this->get_logger(),
        "[MID-RUN REPLAN] Recomputing shortest open route from '%s' -> '%s'...",
        current_map_.c_str(), target_map.c_str());
      continue;
    }
    if (wr == WormholeResult::CANCELED) {
      was_canceled = true;
      return false;
    }
    if (wr != WormholeResult::SWITCHED) {
      return false;
    }
  }

  if (current_map_ != target_map) {
    error_msg = "Exceeded maximum mid-run replanning attempts reaching '" + target_map + "'.";
    return false;
  }

  auto final_pose = target_pose;
  if (final_pose.header.frame_id.empty()) {
    final_pose.header.frame_id = "map";
  }
  final_pose.header.stamp = this->now();
  const std::string status = "Navigating to goal in '" + current_map_ + "'";
  return navigateToPose(final_pose, status_cb, is_canceled, was_canceled, status, error_msg);
}

WormholeResult MultiMapNavigator::driveThroughWormhole(
  const WormholeEdge & edge,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  std::string & error_msg)
{
  if (!nav2_client_->wait_for_action_server(5s)) {
    error_msg = "/navigate_to_pose action server unavailable";
    return WormholeResult::FAILED;
  }

  const double lookahead_x = edge.entry_x + 0.45 * std::cos(edge.entry_yaw);
  const double lookahead_y = edge.entry_y + 0.45 * std::sin(edge.entry_yaw);

  NavigateToPose::Goal nav_goal;
  nav_goal.pose = makePoseStamped(lookahead_x, lookahead_y, edge.entry_yaw, this->now());

  const std::string status_str =
    "Driving continuously through wormhole (" + edge.from_map + " -> " + edge.to_map + ")";

  auto send_opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  send_opts.feedback_callback =
    [this, status_cb, &status_str](
    GoalHandleNav2::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> fb)
    {
      if (status_cb) {
        status_cb(status_str, fb->distance_remaining, currentBatteryPct());
      }
    };

  auto goal_future = nav2_client_->async_send_goal(nav_goal, send_opts);
  while (rclcpp::ok()) {
    if (is_canceled && is_canceled()) {
      return WormholeResult::CANCELED;
    }
    if (goal_future.wait_for(50ms) == std::future_status::ready) {
      break;
    }
  }
  if (!rclcpp::ok()) {
    error_msg = "ROS shutting down";
    return WormholeResult::FAILED;
  }

  auto nav_handle = goal_future.get();
  if (!nav_handle) {
    error_msg = "Nav2 rejected NavigateToPose wormhole approach goal";
    return WormholeResult::FAILED;
  }

  auto result_future = nav2_client_->async_get_result(nav_handle);
  const double trigger_radius = std::max(0.45, edge.overlap_radius);
#ifdef HAS_DOOR_MANAGER
  DoorApproachWatch door_watch;
#endif

  while (rclcpp::ok()) {
    if (is_canceled && is_canceled()) {
      nav2_client_->async_cancel_goal(nav_handle);
      result_future.wait_for(600ms);
      std::this_thread::sleep_for(150ms);
      return WormholeResult::CANCELED;
    }

#ifdef HAS_BATTERY_GUARD
    if (battery_guard_ && battery_guard_->isDepleted()) {
      nav2_client_->async_cancel_goal(nav_handle);
      result_future.wait_for(600ms);
      std::this_thread::sleep_for(150ms);
      bool dummy_cancel = false;
      if (!battery_guard_->waitForBatterySwapIfDepleted(status_cb, is_canceled, dummy_cancel)) {
        return WormholeResult::CANCELED;
      }
      return WormholeResult::DOOR_CLOSED_REPLAN;
    }
#endif

    if (!isEdgeStillOpen(edge.from_map, edge.to_map)) {
      RCLCPP_WARN(this->get_logger(),
        "[MID-RUN REPLAN] Door '%s <-> %s' closed mid-navigation! Cancelling approach and detouring!",
        edge.from_map.c_str(), edge.to_map.c_str());
      if (status_cb) {
        status_cb("MID-RUN REPLAN: Door closed -> re-routing!", 0.0f, currentBatteryPct());
      }
      nav2_client_->async_cancel_goal(nav_handle);
      std::this_thread::sleep_for(300ms);
      return WormholeResult::DOOR_CLOSED_REPLAN;
    }

    double rx = 0.0, ry = 0.0, ryaw = edge.entry_yaw;
    double dist_to_entry = 99.0;
    if (getRobotPoseInMap(rx, ry, ryaw)) {
      dist_to_entry = std::hypot(rx - edge.entry_x, ry - edge.entry_y);
      if (dist_to_entry <= trigger_radius) {
        RCLCPP_INFO(this->get_logger(),
          "Wormhole overlap entered (dist=%.2fm <= %.2fm): switching '%s' -> '%s' on the fly!",
          dist_to_entry, trigger_radius, edge.from_map.c_str(), edge.to_map.c_str());
        return switchMapOnTheFly(edge, ryaw, error_msg)
          ? WormholeResult::SWITCHED
          : WormholeResult::FAILED;
      }
    }

#ifdef HAS_DOOR_MANAGER
    if (door_mgr_ &&
      door_mgr_->checkBlockedDuringApproach(edge, trigger_radius, dist_to_entry, door_watch, status_cb))
    {
      nav2_client_->async_cancel_goal(nav_handle);
      result_future.wait_for(400ms);
      return WormholeResult::DOOR_CLOSED_REPLAN;
    }
#endif

    if (result_future.wait_for(50ms) == std::future_status::ready) {
      const auto wrapped = result_future.get();
      if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
        return switchMapOnTheFly(edge, edge.entry_yaw, error_msg)
          ? WormholeResult::SWITCHED
          : WormholeResult::FAILED;
      }
#ifdef HAS_BATTERY_GUARD
      if (battery_guard_ && battery_guard_->isDepleted()) {
        nav2_client_->async_cancel_goal(nav_handle);
        std::this_thread::sleep_for(300ms);
        bool dummy_cancel = false;
        if (!battery_guard_->waitForBatterySwapIfDepleted(status_cb, is_canceled, dummy_cancel)) {
          return WormholeResult::CANCELED;
        }
        return WormholeResult::DOOR_CLOSED_REPLAN;
      }
#endif
      if (!isEdgeStillOpen(edge.from_map, edge.to_map)) {
        return WormholeResult::DOOR_CLOSED_REPLAN;
      }
#ifdef HAS_DOOR_MANAGER
      if (door_mgr_ && door_mgr_->checkBlockedAfterFailure(edge, dist_to_entry)) {
        return WormholeResult::DOOR_CLOSED_REPLAN;
      }
#endif
      error_msg = "Nav2 wormhole approach ended with code " +
        std::to_string(static_cast<int>(wrapped.code));
      return WormholeResult::FAILED;
    }
  }

  error_msg = "ROS shutting down";
  return WormholeResult::FAILED;
}

bool MultiMapNavigator::navigateToPose(
  const geometry_msgs::msg::PoseStamped & pose,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  const std::string & phase_status,
  std::string & error_msg)
{
  was_canceled = false;
  if (!nav2_client_->wait_for_action_server(5s)) {
    error_msg = "/navigate_to_pose action server unavailable";
    return false;
  }

  NavigateToPose::Goal nav_goal;
  nav_goal.pose = pose;

  auto send_opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  send_opts.feedback_callback =
    [this, status_cb, &phase_status](
    GoalHandleNav2::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> fb)
    {
      if (status_cb) {
        status_cb(phase_status, fb->distance_remaining, currentBatteryPct());
      }
    };

  while (rclcpp::ok()) {
    auto goal_future = nav2_client_->async_send_goal(nav_goal, send_opts);
    while (rclcpp::ok()) {
      if (is_canceled && is_canceled()) {
        was_canceled = true;
        return false;
      }
      if (goal_future.wait_for(100ms) == std::future_status::ready) {
        break;
      }
    }
    if (!rclcpp::ok()) {
      error_msg = "ROS shutting down";
      return false;
    }

    auto nav_handle = goal_future.get();
    if (!nav_handle) {
      error_msg = "Nav2 rejected NavigateToPose goal";
      return false;
    }

    bool swapped_and_retry = false;
    auto result_future = nav2_client_->async_get_result(nav_handle);
    while (rclcpp::ok()) {
      if (is_canceled && is_canceled()) {
        nav2_client_->async_cancel_goal(nav_handle);
        result_future.wait_for(600ms);
        std::this_thread::sleep_for(150ms);
        was_canceled = true;
        return false;
      }
#ifdef HAS_BATTERY_GUARD
      if (battery_guard_ && battery_guard_->isDepleted()) {
        nav2_client_->async_cancel_goal(nav_handle);
        result_future.wait_for(600ms);
        std::this_thread::sleep_for(150ms);
        if (!battery_guard_->waitForBatterySwapIfDepleted(status_cb, is_canceled, was_canceled)) {
          return false;
        }
        swapped_and_retry = true;
        break;
      }
#endif
      if (result_future.wait_for(100ms) == std::future_status::ready) {
        const auto wrapped = result_future.get();
        if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
          return true;
        }
        error_msg = "Nav2 NavigateToPose ended with code " +
          std::to_string(static_cast<int>(wrapped.code));
        return false;
      }
    }
    if (swapped_and_retry) {
      nav_goal.pose.header.stamp = this->now();
      continue;
    }
    break;
  }
  error_msg = "ROS shutting down";
  return false;
}

bool MultiMapNavigator::switchMapOnTheFly(
  const WormholeEdge & edge,
  double current_yaw,
  std::string & error_msg)
{
  std::optional<std::string> yaml_name;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    yaml_name = db_->getRoomMapYaml(edge.to_map);
  }
  if (!yaml_name.has_value()) {
    error_msg = "Missing map_yaml entry in rooms table for '" + edge.to_map + "'";
    return false;
  }

  const fs::path full_yaml = fs::path(maps_dir_) / yaml_name.value();
  if (!fs::exists(full_yaml)) {
    error_msg = "Map YAML does not exist on disk: " + full_yaml.string();
    return false;
  }

  if (!callLoadMap(full_yaml.string(), error_msg)) {
    return false;
  }

  const double origin_shift = std::hypot(
    edge.target_x - edge.entry_x,
    edge.target_y - edge.entry_y);

  if (origin_shift > 0.05) {
    std::this_thread::sleep_for(250ms);
    publishInitialPose(edge.target_x, edge.target_y, current_yaw);
    std::this_thread::sleep_for(650ms);
    clearCostmaps();
    std::this_thread::sleep_for(500ms);
  } else {
    std::this_thread::sleep_for(350ms);
    clearCostmaps();
    std::this_thread::sleep_for(400ms);
  }

  current_map_ = edge.to_map;
  publishCurrentMapAndMarkers();
  RCLCPP_INFO(this->get_logger(),
    "On-the-fly map switch '%s' -> '%s' completed (origin_shift=%.3fm)",
    edge.from_map.c_str(), edge.to_map.c_str(), origin_shift);
  return true;
}

bool MultiMapNavigator::callLoadMap(const std::string & map_yaml_path, std::string & error_msg)
{
  if (!load_map_client_->wait_for_service(5s)) {
    error_msg = "/map_server/load_map service unavailable";
    return false;
  }

  auto req = std::make_shared<nav2_msgs::srv::LoadMap::Request>();
  req->map_url = map_yaml_path;

  auto future = load_map_client_->async_send_request(req);
  if (future.wait_for(10s) != std::future_status::ready) {
    error_msg = "Timed out waiting for /map_server/load_map";
    return false;
  }

  const auto resp = future.get();
  if (resp->result != nav2_msgs::srv::LoadMap::Response::RESULT_SUCCESS) {
    error_msg = "map_server returned LoadMap error code " + std::to_string(resp->result);
    return false;
  }
  return true;
}

void MultiMapNavigator::publishInitialPose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.frame_id = "map";
  msg.header.stamp = this->now();
  msg.pose.pose.position.x = x;
  msg.pose.pose.position.y = y;
  msg.pose.pose.orientation.z = std::sin(yaw * 0.5);
  msg.pose.pose.orientation.w = std::cos(yaw * 0.5);
  msg.pose.covariance[0] = 0.08;
  msg.pose.covariance[7] = 0.08;
  msg.pose.covariance[35] = 0.05;
  initial_pose_pub_->publish(msg);
}

void MultiMapNavigator::clearCostmaps()
{
  auto clear_one = [this](
    const rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr & client,
    const char * name)
  {
    if (!client->wait_for_service(2s)) {
      RCLCPP_WARN(this->get_logger(), "Costmap clear service '%s' unavailable.", name);
      return;
    }
    auto req = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
    auto fut = client->async_send_request(req);
    if (fut.wait_for(3s) != std::future_status::ready) {
      RCLCPP_WARN(this->get_logger(), "Costmap clear '%s' timed out.", name);
    }
  };
  clear_one(clear_global_client_, "/global_costmap/clear_entirely_global_costmap");
  clear_one(clear_local_client_, "/local_costmap/clear_entirely_local_costmap");
}

void MultiMapNavigator::publishCurrentMapAndMarkers()
{
  std::lock_guard<std::mutex> m_lk(marker_mtx_);
  std_msgs::msg::String msg;
  msg.data = current_map_;
  current_map_pub_->publish(msg);

  if (++cloud_tick_div_ >= 2) {
    cloud_tick_div_ = 0;
#ifdef HAS_DOOR_MANAGER
    if (door_mgr_) {
      door_mgr_->publishClosedDoorsCloud();
    }
#endif
#ifdef HAS_ZONE_MANAGER
    if (zone_mgr_) {
      zone_mgr_->publishZonesCloud();
    }
#endif
  }

  visualization_msgs::msg::MarkerArray arr;
  std::vector<WormholeEdge> edges;
  std::vector<RoomInfo> rooms;
  std::vector<ZoneInfo> zones;
  std::optional<LocationInfo> dock_loc;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    edges = cached_edges_;
    rooms = db_->getAllRooms();
    zones = cached_zones_;
    dock_loc = db_->getLocation("charging_dock");
  }

  const auto stamp = this->now();
  if (!cleared_legacy_markers_) {
    visualization_msgs::msg::Marker del;
    del.header.frame_id = "map";
    del.header.stamp = stamp;
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(del);
    cleared_legacy_markers_ = true;
  }

  int mid = 0;
  for (const auto & r : rooms) {
    if (r.name == current_map_) {
      visualization_msgs::msg::Marker room_lbl;
      room_lbl.header.frame_id = "map";
      room_lbl.header.stamp = stamp;
      room_lbl.ns = "room_name";
      room_lbl.id = mid++;
      room_lbl.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      room_lbl.action = visualization_msgs::msg::Marker::ADD;
      room_lbl.pose.position.x = r.spawn_x;
      room_lbl.pose.position.y = r.spawn_y;
      room_lbl.pose.position.z = 1.40;
      room_lbl.scale.z = 0.55;
      room_lbl.color.r = 0.05f;
      room_lbl.color.g = 0.25f;
      room_lbl.color.b = 0.88f;
      room_lbl.color.a = 1.0f;
      room_lbl.text = r.label;
      arr.markers.push_back(room_lbl);
      break;
    }
  }

  if (dock_loc.has_value()) {
    const double dx = dock_loc->x;
    const double dy = dock_loc->y;
    auto add_dock_box = [&](double px, double py, double pz, double sx, double sy, double sz,
        float r, float g, float b, float a) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "map";
        m.header.stamp = stamp;
        m.ns = "charging_dock";
        m.id = mid++;
        m.type = visualization_msgs::msg::Marker::CUBE;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = px;
        m.pose.position.y = py;
        m.pose.position.z = pz;
        m.pose.orientation.w = 1.0;
        m.scale.x = sx;
        m.scale.y = sy;
        m.scale.z = sz;
        m.color.r = r;
        m.color.g = g;
        m.color.b = b;
        m.color.a = a;
        arr.markers.push_back(m);
      };

    add_dock_box(dx + 0.06, dy, 0.008, 1.04, 0.76, 0.016, 0.11f, 0.13f, 0.16f, 0.92f);
    add_dock_box(dx - 0.44, dy, 0.020, 0.035, 0.76, 0.010, 0.06f, 0.94f, 0.44f, 0.98f);
    add_dock_box(dx + 0.06, dy + 0.365, 0.020, 1.04, 0.035, 0.010, 0.06f, 0.94f, 0.44f, 0.98f);
    add_dock_box(dx + 0.06, dy - 0.365, 0.020, 1.04, 0.035, 0.010, 0.06f, 0.94f, 0.44f, 0.98f);
    add_dock_box(dx + 0.02, dy, 0.022, 0.70, 0.09, 0.008, 0.16f, 1.00f, 0.52f, 0.98f);
    add_dock_box(dx + 0.58, dy, 0.18, 0.16, 0.58, 0.36, 0.15f, 0.17f, 0.22f, 0.95f);
    add_dock_box(dx + 0.49, dy, 0.33, 0.03, 0.46, 0.055, 0.12f, 1.00f, 0.48f, 1.0f);

    visualization_msgs::msg::Marker dock_lbl;
    dock_lbl.header.frame_id = "map";
    dock_lbl.header.stamp = stamp;
    dock_lbl.ns = "charging_dock";
    dock_lbl.id = mid++;
    dock_lbl.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    dock_lbl.action = visualization_msgs::msg::Marker::ADD;
    dock_lbl.pose.position.x = dx + 0.20;
    dock_lbl.pose.position.y = dy;
    dock_lbl.pose.position.z = 0.62;
    dock_lbl.scale.z = 0.24;
    dock_lbl.color.r = 0.10f;
    dock_lbl.color.g = 0.98f;
    dock_lbl.color.b = 0.48f;
    dock_lbl.color.a = 1.0f;
    dock_lbl.text = "CHARGING DOCK";
    arr.markers.push_back(dock_lbl);
  }

  bool door_animating = false;
  std::string marker_sig = current_map_ + "|";
#ifdef HAS_DOOR_MANAGER
  if (door_mgr_) {
    door_mgr_->appendDoorMarkers(arr, edges, stamp, mid, marker_sig, door_animating);
  }
#else
  (void)edges;
#endif
#ifdef HAS_ZONE_MANAGER
  if (zone_mgr_) {
    zone_mgr_->appendZoneMarkers(arr, zones, current_map_, stamp, marker_sig);
  }
#else
  (void)zones;
#endif

  if (door_animating || marker_sig != last_marker_sig_ || ++marker_tick_div_ >= 10) {
    last_marker_sig_ = marker_sig;
    marker_tick_div_ = 0;
    marker_pub_->publish(arr);
  }
}

void MultiMapNavigator::autoWormholeMonitor()
{
  double rx = 0.0, ry = 0.0, ryaw = 0.0;
  if (!getRobotPoseInMap(rx, ry, ryaw)) {
    return;
  }

#ifdef HAS_ZONE_MANAGER
  if (zone_mgr_) {
    zone_mgr_->updateZoneSpeedThrottle(rx, ry);
  }
#endif
#ifdef HAS_DOOR_MANAGER
  if (door_mgr_) {
    door_mgr_->checkAutoReopen(rx, ry);
  }
#endif

  if (!auto_wormhole_switch_ || goal_active_.load() || switching_map_.load()) {
    return;
  }

  std::vector<WormholeEdge> edges;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    edges = cached_edges_;
  }
  for (const auto & edge : edges) {
    if (!edge.is_open || edge.from_map != current_map_) {
      continue;
    }
    const double dx = rx - edge.entry_x;
    const double dy = ry - edge.entry_y;
    const double ux = std::cos(edge.entry_yaw);
    const double uy = std::sin(edge.entry_yaw);
    const double forward_dist = dx * ux + dy * uy;
    const double lateral_dist = std::abs(-dx * uy + dy * ux);

    if (forward_dist >= 0.15 && forward_dist <= 0.85 && lateral_dist <= 0.85) {
      if (switching_map_.exchange(true)) {
        return;
      }
      RCLCPP_INFO(this->get_logger(),
        "[Auto-Wormhole] Detected doorway crossing '%s' -> '%s' (forward=%.2fm); loading next map...",
        edge.from_map.c_str(), edge.to_map.c_str(), forward_dist);
      std::thread([this, edge, ryaw]() {
        struct SwitchGuard
        {
          std::atomic<bool> & flag;
          ~SwitchGuard() { flag.store(false); }
        } sguard{switching_map_};
        std::string err;
        if (!switchMapOnTheFly(edge, ryaw, err)) {
          RCLCPP_WARN(this->get_logger(), "[Auto-Wormhole] Map switch failed: %s", err.c_str());
        }
      }).detach();
      return;
    }
  }
}

bool MultiMapNavigator::getRobotPoseInMap(double & x, double & y, double & yaw) const
{
  try {
    const auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    yaw = quatToYaw(tf.transform.rotation);
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

geometry_msgs::msg::PoseStamped MultiMapNavigator::makePoseStamped(
  double x, double y, double yaw, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.header.stamp = stamp;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.z = std::sin(yaw * 0.5);
  pose.pose.orientation.w = std::cos(yaw * 0.5);
  return pose;
}

double MultiMapNavigator::quatToYaw(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace mobile_robot_multimap

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mobile_robot_multimap::MultiMapNavigator>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
