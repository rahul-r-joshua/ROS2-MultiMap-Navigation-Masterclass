/*
 * ================================================================================
 * Milestone 7 — C++ DoorManager Implementation
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Implements dynamic doorway blocking, wait-at-closed-door logic, RViz
 * interactive doorway cubes, /closed_doors_cloud, and LiDAR auto-reopen.
 * ================================================================================
 */

#include "mobile_robot_multimap/door_manager.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <future>
#include <optional>
#include <thread>

#include "tf2/exceptions.h"

namespace mobile_robot_multimap
{

using namespace std::chrono_literals;

DoorManager::DoorManager(const NavigatorContext & ctx, bool auto_door_detect)
: ctx_(ctx), auto_door_detect_(auto_door_detect)
{
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    for (const auto & e : *ctx_.cached_edges) {
      if (e.from_map < e.to_map) {
        door_angles_[e.from_map + "|" + e.to_map] = e.is_open ? 0.0 : 1.0;
      }
    }
  }

  set_wormhole_srv_ = ctx_.node->create_service<mobile_robot_msgs::srv::SetWormholeState>(
    "/set_wormhole_state",
    std::bind(&DoorManager::handleSetWormholeState, this,
      std::placeholders::_1, std::placeholders::_2));
  probe_door_srv_ = ctx_.node->create_service<mobile_robot_msgs::srv::ProbeDoor>(
    "/probe_door",
    std::bind(&DoorManager::handleProbeDoor, this,
      std::placeholders::_1, std::placeholders::_2));

  closed_doors_pub_ = ctx_.node->create_publisher<sensor_msgs::msg::PointCloud2>(
    "/closed_doors_cloud", 10);
  interactive_server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>(
    "wormhole_interactive_markers", ctx_.node);
  syncInteractiveDoorMarkers();
}

bool DoorManager::isEdgeStillOpen(const std::string & from_map, const std::string & to_map) const
{
  std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
  for (const auto & e : *ctx_.cached_edges) {
    if (e.from_map == from_map && e.to_map == to_map) {
      return e.is_open;
    }
  }
  return true;
}

void DoorManager::handleSetWormholeState(
  const std::shared_ptr<mobile_robot_msgs::srv::SetWormholeState::Request> req,
  std::shared_ptr<mobile_robot_msgs::srv::SetWormholeState::Response> res)
{
  bool updated = false;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    if (ctx_.db->setWormholeOpen(req->from_map, req->to_map, req->is_open, req->bidirectional)) {
      *ctx_.cached_edges = ctx_.db->getAllEdges(false);
      updated = true;
      auto_closed_edges_.erase(req->from_map + "|" + req->to_map);
      auto_clear_since_.erase(req->from_map + "|" + req->to_map);
      if (req->bidirectional) {
        auto_closed_edges_.erase(req->to_map + "|" + req->from_map);
        auto_clear_since_.erase(req->to_map + "|" + req->from_map);
      }
    }
  }
  if (updated) {
    res->success = true;
    res->message = "Updated wormhole '" + req->from_map + " -> " + req->to_map +
      "' is_open=" + (req->is_open ? "true" : "false");
    RCLCPP_INFO(ctx_.node->get_logger(), "[Dynamic Door] %s", res->message.c_str());
    publishClosedDoorsCloud();
    ctx_.publish_markers();
    syncInteractiveDoorMarkers();
    if (req->is_open) {
      ctx_.clear_costmaps_async();
    }
  } else {
    res->success = false;
    res->message = ctx_.db->lastError();
    RCLCPP_WARN(ctx_.node->get_logger(), "[Dynamic Door] Failed: %s", res->message.c_str());
  }
}

void DoorManager::handleProbeDoor(
  const std::shared_ptr<mobile_robot_msgs::srv::ProbeDoor::Request> req,
  std::shared_ptr<mobile_robot_msgs::srv::ProbeDoor::Response> res)
{
  const std::string cur_map = ctx_.get_current_map();
  std::optional<WormholeEdge> target_edge;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    for (const auto & e : *ctx_.cached_edges) {
      if ((e.from_map == req->from_map && e.to_map == req->to_map) ||
        (req->from_map.empty() && e.from_map == cur_map && e.to_map == req->to_map))
      {
        target_edge = e;
        break;
      }
    }
  }
  if (!target_edge.has_value()) {
    res->success = false;
    res->is_open = false;
    res->min_clearance = 0.0f;
    res->message = "No matching wormhole edge for '" + req->from_map + " -> " + req->to_map + "'";
    return;
  }

  double min_clr = 10.0;
  int hits = 0;
  const bool blocked = probeDoorWithScan(*target_edge, min_clr, hits);
  const bool new_open = !blocked;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    ctx_.db->setWormholeOpen(target_edge->from_map, target_edge->to_map, new_open, true);
    *ctx_.cached_edges = ctx_.db->getAllEdges(false);
    auto_closed_edges_.erase(target_edge->from_map + "|" + target_edge->to_map);
    auto_closed_edges_.erase(target_edge->to_map + "|" + target_edge->from_map);
    auto_clear_since_.erase(target_edge->from_map + "|" + target_edge->to_map);
    auto_clear_since_.erase(target_edge->to_map + "|" + target_edge->from_map);
  }
  publishClosedDoorsCloud();
  ctx_.publish_markers();
  syncInteractiveDoorMarkers();
  if (new_open) {
    ctx_.clear_costmaps_async();
  }
  res->success = true;
  res->is_open = new_open;
  res->min_clearance = static_cast<float>(min_clr);
  res->message = blocked
    ? ("Doorway '" + target_edge->from_map + " <-> " + target_edge->to_map +
      "' blocked on LiDAR (" + std::to_string(hits) + " hits, min=" + std::to_string(min_clr) +
      "m) -> marked CLOSED")
    : ("Doorway '" + target_edge->from_map + " <-> " + target_edge->to_map +
      "' clear on LiDAR -> marked OPEN");
  RCLCPP_INFO(ctx_.node->get_logger(), "[Probe Door] %s", res->message.c_str());
}

void DoorManager::publishClosedDoorsCloud()
{
  std::vector<WormholeEdge> edges;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    edges = *ctx_.cached_edges;
  }

  std::vector<float> pts;
  for (const auto & e : edges) {
    if (e.from_map > e.to_map || e.is_open) {
      continue;
    }
    const double ux = std::cos(e.entry_yaw);
    const double uy = std::sin(e.entry_yaw);
    const double tx = -uy;
    const double ty = ux;
    for (double s = -0.90; s <= 0.901; s += 0.06) {
      for (double w = -0.06; w <= 0.061; w += 0.06) {
        pts.push_back(static_cast<float>(e.entry_x + s * tx + w * ux));
        pts.push_back(static_cast<float>(e.entry_y + s * ty + w * uy));
        pts.push_back(0.15f);
      }
    }
  }

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "map";
  cloud.header.stamp = ctx_.node->now();
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(pts.size() / 3);
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = 12;
  cloud.row_step = cloud.point_step * cloud.width;

  const char * names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    sensor_msgs::msg::PointField f;
    f.name = names[i];
    f.offset = static_cast<uint32_t>(i * 4);
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    cloud.fields.push_back(f);
  }
  cloud.data.resize(pts.size() * sizeof(float));
  if (!pts.empty()) {
    std::memcpy(cloud.data.data(), pts.data(), cloud.data.size());
  }
  closed_doors_pub_->publish(cloud);
}

void DoorManager::syncInteractiveDoorMarkers()
{
  if (!interactive_server_) {
    return;
  }
  std::vector<WormholeEdge> edges;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    edges = *ctx_.cached_edges;
  }
  const auto stamp = ctx_.node->now();
  for (const auto & e : edges) {
    if (e.from_map > e.to_map) {
      continue;
    }
    const std::string key = e.from_map + "|" + e.to_map;
    visualization_msgs::msg::InteractiveMarker im;
    im.header.frame_id = "map";
    im.header.stamp = stamp;
    im.name = key;
    im.description = "";
    im.pose.position.x = e.entry_x;
    im.pose.position.y = e.entry_y;
    im.pose.position.z = 1.35;
    im.scale = 0.65f;

    visualization_msgs::msg::InteractiveMarkerControl ctrl;
    ctrl.name = "toggle_btn";
    ctrl.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::BUTTON;
    ctrl.always_visible = true;

    visualization_msgs::msg::Marker box;
    box.type = visualization_msgs::msg::Marker::CUBE;
    box.scale.x = 0.48;
    box.scale.y = 0.48;
    box.scale.z = 0.28;
    box.color.r = e.is_open ? 0.00f : 0.95f;
    box.color.g = e.is_open ? 0.72f : 0.08f;
    box.color.b = e.is_open ? 0.28f : 0.08f;
    box.color.a = 0.95f;
    ctrl.markers.push_back(box);

    visualization_msgs::msg::Marker lbl;
    lbl.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    lbl.pose.position.y = -0.48;
    lbl.pose.position.z = 0.25;
    lbl.scale.z = 0.34;
    lbl.color.r = e.is_open ? 0.00f : 0.90f;
    lbl.color.g = e.is_open ? 0.52f : 0.05f;
    lbl.color.b = e.is_open ? 0.18f : 0.05f;
    lbl.color.a = 1.0f;
    lbl.text = e.is_open ? "OPEN" : "CLOSED";
    ctrl.markers.push_back(lbl);
    im.controls.push_back(ctrl);

    interactive_server_->insert(
      im, std::bind(&DoorManager::onInteractiveDoorFeedback, this, std::placeholders::_1));
  }
  interactive_server_->applyChanges();
}

void DoorManager::onInteractiveDoorFeedback(
  const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & fb)
{
  if (fb->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::BUTTON_CLICK) {
    return;
  }
  const auto pos = fb->marker_name.find('|');
  if (pos == std::string::npos) {
    return;
  }
  const std::string from_map = fb->marker_name.substr(0, pos);
  const std::string to_map = fb->marker_name.substr(pos + 1);
  bool new_open = true;
  bool updated = false;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    for (const auto & e : *ctx_.cached_edges) {
      if (e.from_map == from_map && e.to_map == to_map) {
        new_open = !e.is_open;
        if (ctx_.db->setWormholeOpen(from_map, to_map, new_open, true)) {
          *ctx_.cached_edges = ctx_.db->getAllEdges(false);
          auto_closed_edges_.erase(from_map + "|" + to_map);
          auto_closed_edges_.erase(to_map + "|" + from_map);
          auto_clear_since_.erase(from_map + "|" + to_map);
          auto_clear_since_.erase(to_map + "|" + from_map);
          updated = true;
        }
        break;
      }
    }
  }
  if (updated) {
    RCLCPP_INFO(ctx_.node->get_logger(),
      "[RViz Interactive Door] Clicked '%s <-> %s' -> marked %s",
      from_map.c_str(), to_map.c_str(), new_open ? "OPEN" : "CLOSED");
    publishClosedDoorsCloud();
    ctx_.publish_markers();
    syncInteractiveDoorMarkers();
    if (new_open) {
      ctx_.clear_costmaps_async();
    }
  }
}

void DoorManager::appendDoorMarkers(
  visualization_msgs::msg::MarkerArray & arr,
  const std::vector<WormholeEdge> & edges,
  const rclcpp::Time & stamp,
  int & mid,
  std::string & marker_sig,
  bool & door_animating)
{
  for (const auto & e : edges) {
    if (e.from_map > e.to_map) {
      continue;
    }
    const std::string key = e.from_map + "|" + e.to_map;
    marker_sig += e.is_open ? "1" : "0";
    const double target_prog = e.is_open ? 0.0 : 1.0;
    auto it = door_angles_.find(key);
    if (it == door_angles_.end()) {
      door_angles_[key] = target_prog;
    }
    double & prog = door_angles_[key];
    const double diff = target_prog - prog;
    if (std::abs(diff) <= 0.16) {
      if (std::abs(diff) > 1e-6) {
        door_animating = true;
      }
      prog = target_prog;
    } else {
      door_animating = true;
      prog += (diff > 0.0 ? 0.16 : -0.16);
    }

    const int door_id = mid++;
    visualization_msgs::msg::Marker barrier;
    barrier.header.frame_id = "map";
    barrier.header.stamp = stamp;
    barrier.ns = "closed_doors";
    barrier.id = door_id;

    if (e.is_open && prog <= 0.02) {
      barrier.action = visualization_msgs::msg::Marker::DELETE;
      arr.markers.push_back(barrier);
      continue;
    }

    const double wall_yaw = e.entry_yaw + M_PI_2;
    const double tx = std::cos(wall_yaw);
    const double ty = std::sin(wall_yaw);
    const double full_w = 1.76;
    const double cur_w = std::max(0.10, full_w * prog);
    const double offset_from_jamb = 0.5 * cur_w - 0.5 * full_w;

    barrier.type = visualization_msgs::msg::Marker::CUBE;
    barrier.action = visualization_msgs::msg::Marker::ADD;
    barrier.pose.position.x = e.entry_x + offset_from_jamb * tx;
    barrier.pose.position.y = e.entry_y + offset_from_jamb * ty;
    barrier.pose.position.z = 0.52;
    barrier.pose.orientation.z = std::sin(wall_yaw * 0.5);
    barrier.pose.orientation.w = std::cos(wall_yaw * 0.5);
    barrier.scale.x = cur_w;
    barrier.scale.y = 0.12;
    barrier.scale.z = 1.04;
    barrier.color.r = 0.95f;
    barrier.color.g = 0.12f;
    barrier.color.b = 0.12f;
    barrier.color.a = static_cast<float>(0.35 + 0.55 * prog);
    arr.markers.push_back(barrier);
  }
}

bool DoorManager::probeDoorWithScan(
  const WormholeEdge & edge,
  double & min_clearance,
  int & hit_count) const
{
  min_clearance = 10.0;
  hit_count = 0;
  auto scan = ctx_.get_latest_scan();
  if (!scan) {
    return false;
  }

  geometry_msgs::msg::TransformStamped tf;
  try {
    const std::string frame = scan->header.frame_id.empty() ? "lidar_link" : scan->header.frame_id;
    tf = ctx_.tf_buffer->lookupTransform("map", frame, tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    return false;
  }

  const double sx = tf.transform.translation.x;
  const double sy = tf.transform.translation.y;
  const double syaw = ctx_.quat_to_yaw(tf.transform.rotation);
  const double ux = std::cos(edge.entry_yaw);
  const double uy = std::sin(edge.entry_yaw);
  const double tx = -uy;
  const double ty = ux;

  double min_lat = 10.0;
  double max_lat = -10.0;
  for (size_t i = 0; i < scan->ranges.size(); ++i) {
    const float r = scan->ranges[i];
    if (!std::isfinite(r) || r < std::max(0.18f, scan->range_min) || r > scan->range_max) {
      continue;
    }
    const double ang = syaw + scan->angle_min + static_cast<double>(i) * scan->angle_increment;
    const double px = sx + static_cast<double>(r) * std::cos(ang);
    const double py = sy + static_cast<double>(r) * std::sin(ang);
    const double dx = px - edge.entry_x;
    const double dy = py - edge.entry_y;
    const double d_along = dx * ux + dy * uy;
    const double d_lat = dx * tx + dy * ty;
    if (std::abs(d_along) <= 0.45 && std::abs(d_lat) <= 0.65) {
      ++hit_count;
      min_clearance = std::min(min_clearance, static_cast<double>(r));
      min_lat = std::min(min_lat, d_lat);
      max_lat = std::max(max_lat, d_lat);
    }
  }
  return (hit_count >= 4) && ((max_lat - min_lat) >= 0.25);
}

bool DoorManager::isDoorwayVisiblyClearWithScan(const WormholeEdge & edge) const
{
  double min_clr = 10.0;
  int hits = 0;
  if (probeDoorWithScan(edge, min_clr, hits) || hits > 0) {
    return false;
  }
  auto scan = ctx_.get_latest_scan();
  if (!scan) {
    return false;
  }
  geometry_msgs::msg::TransformStamped tf;
  try {
    const std::string frame = scan->header.frame_id.empty() ? "lidar_link" : scan->header.frame_id;
    tf = ctx_.tf_buffer->lookupTransform("map", frame, tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    return false;
  }
  const double sx = tf.transform.translation.x;
  const double sy = tf.transform.translation.y;
  const double syaw = ctx_.quat_to_yaw(tf.transform.rotation);
  const double vx = edge.entry_x - sx;
  const double vy = edge.entry_y - sy;
  const double dist_door = std::hypot(vx, vy);
  if (dist_door < 0.35 || dist_door > 6.5) {
    return false;
  }

  int through_rays = 0;
  for (size_t i = 0; i < scan->ranges.size(); ++i) {
    const float r = scan->ranges[i];
    if (!std::isfinite(r) || r < std::max(0.18f, scan->range_min)) {
      continue;
    }
    const double ang = syaw + scan->angle_min + static_cast<double>(i) * scan->angle_increment;
    const double rx_dir = std::cos(ang);
    const double ry_dir = std::sin(ang);
    const double proj = vx * rx_dir + vy * ry_dir;
    const double perp = std::abs(vx * (-ry_dir) + vy * rx_dir);
    if (proj > 0.30 && perp <= 0.45 && static_cast<double>(r) >= dist_door + 0.45) {
      ++through_rays;
      if (through_rays >= 3) {
        return true;
      }
    }
  }
  return false;
}

void DoorManager::markAutoClosed(const WormholeEdge & edge)
{
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    ctx_.db->setWormholeOpen(edge.from_map, edge.to_map, false, true);
    *ctx_.cached_edges = ctx_.db->getAllEdges(false);
    auto_closed_edges_.insert(edge.from_map + "|" + edge.to_map);
    auto_closed_edges_.insert(edge.to_map + "|" + edge.from_map);
  }
  publishClosedDoorsCloud();
  ctx_.publish_markers();
  syncInteractiveDoorMarkers();
}

bool DoorManager::checkBlockedDuringApproach(
  const WormholeEdge & edge,
  double trigger_radius,
  double dist_to_entry,
  DoorApproachWatch & watch,
  const NavStatusCb & status_cb)
{
  if (!auto_door_detect_ || dist_to_entry > 6.0 || dist_to_entry <= trigger_radius) {
    return false;
  }
  double min_clr = 10.0;
  int hits = 0;
  if (probeDoorWithScan(edge, min_clr, hits)) {
    if (!watch.blocked_timer_active) {
      watch.blocked_timer_active = true;
      watch.blocked_since = std::chrono::steady_clock::now();
    } else {
      const double held = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - watch.blocked_since).count();
      if (held >= 1.5) {
        RCLCPP_WARN(ctx_.node->get_logger(),
          "[AUTO-DOOR DETECT] LiDAR confirms '%s <-> %s' physically blocked (%d hits, min=%.2fm) -> auto-closing & replanning!",
          edge.from_map.c_str(), edge.to_map.c_str(), hits, min_clr);
        markAutoClosed(edge);
        if (status_cb) {
          status_cb("AUTO-DOOR DETECT: Physical door closed -> replanning!", 0.0f, ctx_.get_battery_pct());
        }
        return true;
      }
    }
  } else {
    watch.blocked_timer_active = false;
  }
  return false;
}

bool DoorManager::checkBlockedAfterFailure(const WormholeEdge & edge, double dist_to_entry)
{
  if (!auto_door_detect_ || dist_to_entry > 6.5) {
    return false;
  }
  double min_clr = 10.0;
  int hits = 0;
  if (probeDoorWithScan(edge, min_clr, hits)) {
    RCLCPP_WARN(ctx_.node->get_logger(),
      "[AUTO-DOOR DETECT] Nav2 failed at '%s <-> %s' with LiDAR blockage (%d hits) -> closing & replanning!",
      edge.from_map.c_str(), edge.to_map.c_str(), hits);
    markAutoClosed(edge);
    return true;
  }
  return false;
}

void DoorManager::checkAutoReopen(double rx, double ry)
{
  if (!auto_door_detect_) {
    return;
  }
  const std::string cur_map = ctx_.get_current_map();
  std::vector<WormholeEdge> edges;
  std::set<std::string> auto_closed_copy;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    edges = *ctx_.cached_edges;
    auto_closed_copy = auto_closed_edges_;
  }
  if (auto_closed_copy.empty()) {
    return;
  }

  for (const auto & edge : edges) {
    if (edge.is_open || edge.from_map != cur_map) {
      continue;
    }
    const std::string key = edge.from_map + "|" + edge.to_map;
    if (auto_closed_copy.count(key) == 0) {
      continue;
    }
    const double dist_door = std::hypot(rx - edge.entry_x, ry - edge.entry_y);
    if (dist_door <= 6.5 && isDoorwayVisiblyClearWithScan(edge)) {
      auto it = auto_clear_since_.find(key);
      const auto now = std::chrono::steady_clock::now();
      if (it == auto_clear_since_.end()) {
        auto_clear_since_[key] = now;
      } else if (std::chrono::duration<double>(now - it->second).count() >= 1.5) {
        RCLCPP_INFO(ctx_.node->get_logger(),
          "[AUTO-DOOR DETECT] LiDAR confirms '%s <-> %s' is physically clear again -> auto-reopening!",
          edge.from_map.c_str(), edge.to_map.c_str());
        {
          std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
          ctx_.db->setWormholeOpen(edge.from_map, edge.to_map, true, true);
          *ctx_.cached_edges = ctx_.db->getAllEdges(false);
          auto_closed_edges_.erase(edge.from_map + "|" + edge.to_map);
          auto_closed_edges_.erase(edge.to_map + "|" + edge.from_map);
        }
        auto_clear_since_.erase(key);
        publishClosedDoorsCloud();
        ctx_.publish_markers();
        syncInteractiveDoorMarkers();
        ctx_.clear_costmaps_async();
        break;
      }
    } else {
      auto_clear_since_.erase(key);
    }
  }
}

bool DoorManager::waitAtClosedDoorUntilOpenOrPreempted(
  const std::string & target_map,
  const geometry_msgs::msg::PoseStamped & target_pose,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
  was_canceled = false;
  const std::string cur_map = ctx_.get_current_map();
  double rx = 0.0, ry = 0.0, ryaw = 0.0;
  ctx_.get_robot_pose(rx, ry, ryaw);
  std::pair<std::vector<WormholeEdge>, double> any_res;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    any_res = ctx_.db->findShortestPath(
      cur_map, target_map, rx, ry,
      target_pose.pose.position.x, target_pose.pose.position.y, false);
  }
  if (any_res.first.empty()) {
    error_msg = "No wormhole path found from '" + cur_map + "' to '" + target_map + "'.";
    return false;
  }

  const WormholeEdge wait_edge = any_res.first.front();
  const double dist_to_door = std::hypot(rx - wait_edge.entry_x, ry - wait_edge.entry_y);
  const std::string wait_msg = "Door '" + wait_edge.from_map + " <-> " + wait_edge.to_map +
    "' CLOSED -> waiting near doorway until opened";

  auto check_open_path = [&]() -> bool {
    double px = 0.0, py = 0.0, pyaw = 0.0;
    ctx_.get_robot_pose(px, py, pyaw);
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    return !ctx_.db->findShortestPath(
      ctx_.get_current_map(), target_map, px, py,
      target_pose.pose.position.x, target_pose.pose.position.y, true).first.empty();
  };

  auto nav2_client = ctx_.get_nav2_client();

  RCLCPP_WARN(ctx_.node->get_logger(),
    "[WAIT-AT-DOOR] Path to '%s' blocked by closed door '%s <-> %s' -> approaching doorway & waiting...",
    target_map.c_str(), wait_edge.from_map.c_str(), wait_edge.to_map.c_str());

  if (dist_to_door > 1.20 && nav2_client->wait_for_action_server(2s)) {
    const double wx = wait_edge.entry_x - 0.85 * std::cos(wait_edge.entry_yaw);
    const double wy = wait_edge.entry_y - 0.85 * std::sin(wait_edge.entry_yaw);
    nav2_msgs::action::NavigateToPose::Goal nav_goal;
    nav_goal.pose = ctx_.make_pose_stamped(wx, wy, wait_edge.entry_yaw, ctx_.node->now());

    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions opts;
    opts.feedback_callback = [status_cb, wait_msg, this](
        rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr,
        const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> fb) {
        if (status_cb) {
          status_cb(wait_msg, fb->distance_remaining, ctx_.get_battery_pct());
        }
      };

    auto gh_future = nav2_client->async_send_goal(nav_goal, opts);
    while (rclcpp::ok() && gh_future.wait_for(50ms) != std::future_status::ready) {
      if (is_canceled && is_canceled()) {
        was_canceled = true;
        return false;
      }
    }
    if (gh_future.wait_for(0ms) == std::future_status::ready) {
      auto nav_handle = gh_future.get();
      if (nav_handle) {
        auto res_future = nav2_client->async_get_result(nav_handle);
        while (rclcpp::ok() && res_future.wait_for(50ms) != std::future_status::ready) {
          if (is_canceled && is_canceled()) {
            nav2_client->async_cancel_goal(nav_handle);
            res_future.wait_for(400ms);
            was_canceled = true;
            return false;
          }
          if (check_open_path()) {
            nav2_client->async_cancel_goal(nav_handle);
            res_future.wait_for(400ms);
            publishClosedDoorsCloud();
            ctx_.clear_costmaps_async();
            std::this_thread::sleep_for(250ms);
            RCLCPP_INFO(ctx_.node->get_logger(),
              "[WAIT-AT-DOOR] Door reopened during approach! Resuming route to '%s'.",
              target_map.c_str());
            return true;
          }
          if (ctx_.is_low_battery_detour_active && ctx_.is_low_battery_detour_active()) {
            nav2_client->async_cancel_goal(nav_handle);
            res_future.wait_for(400ms);
            ctx_.detour_and_charge(status_cb, is_canceled, was_canceled, error_msg);
            if (was_canceled) {
              return false;
            }
            return ctx_.should_auto_resume_after_charge ? ctx_.should_auto_resume_after_charge() : true;
          }
        }
      }
    }
  }

  while (rclcpp::ok()) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    if (ctx_.wait_for_battery_swap &&
      !ctx_.wait_for_battery_swap(status_cb, is_canceled, was_canceled))
    {
      return false;
    }
    if (ctx_.is_low_battery_detour_active && ctx_.is_low_battery_detour_active()) {
      ctx_.detour_and_charge(status_cb, is_canceled, was_canceled, error_msg);
      if (was_canceled) {
        return false;
      }
      if (ctx_.should_auto_resume_after_charge && !ctx_.should_auto_resume_after_charge()) {
        error_msg = "Docked on low battery while waiting at closed door.";
        return false;
      }
      return true;
    }
    if (check_open_path()) {
      publishClosedDoorsCloud();
      ctx_.clear_costmaps_async();
      std::this_thread::sleep_for(250ms);
      RCLCPP_INFO(ctx_.node->get_logger(),
        "[WAIT-AT-DOOR] Door '%s <-> %s' opened! Resuming route to '%s'.",
        wait_edge.from_map.c_str(), wait_edge.to_map.c_str(), target_map.c_str());
      return true;
    }
    if (status_cb) {
      double px = 0.0, py = 0.0, pyaw = 0.0;
      ctx_.get_robot_pose(px, py, pyaw);
      const float rem = static_cast<float>(std::hypot(px - wait_edge.entry_x, py - wait_edge.entry_y));
      status_cb(wait_msg, rem, ctx_.get_battery_pct());
    }
    std::this_thread::sleep_for(200ms);
  }
  error_msg = "ROS shutting down while waiting at closed door.";
  return false;
}

}  // namespace mobile_robot_multimap
