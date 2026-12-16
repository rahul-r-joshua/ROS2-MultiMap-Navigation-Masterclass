/*
 * ================================================================================
 * Milestone 8 — C++ ZoneManager Implementation
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Handles /set_zone service requests, rasterizes NO_GO zones into
 * /zone_obstacles_cloud, and dynamically throttles speed in SLOW_ZONE areas.
 * ================================================================================
 */

#include "mobile_robot_multimap/zone_manager.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>

namespace mobile_robot_multimap
{

ZoneManager::ZoneManager(const NavigatorContext & ctx)
: ctx_(ctx)
{
  set_zone_srv_ = ctx_.node->create_service<mobile_robot_msgs::srv::SetZone>(
    "/set_zone",
    std::bind(&ZoneManager::handleSetZone, this,
      std::placeholders::_1, std::placeholders::_2));
  zones_cloud_pub_ = ctx_.node->create_publisher<sensor_msgs::msg::PointCloud2>(
    "/zone_obstacles_cloud", 10);
}

void ZoneManager::handleSetZone(
  const std::shared_ptr<mobile_robot_msgs::srv::SetZone::Request> req,
  std::shared_ptr<mobile_robot_msgs::srv::SetZone::Response> res)
{
  if (req->name.empty()) {
    res->success = false;
    res->message = "Zone name cannot be empty.";
    return;
  }

  bool ok = false;
  bool should_clear_costmap = false;
  std::string msg;
  const std::string cur_map = ctx_.get_current_map();
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    if (req->remove) {
      ok = ctx_.db->removeZone(req->name);
      msg = ok ? ("Removed zone '" + req->name + "'") : ctx_.db->lastError();
      should_clear_costmap = ok;
    } else if (req->vertices.empty()) {
      ok = ctx_.db->setZoneEnabled(req->name, req->enabled);
      msg = ok
        ? ("Updated zone '" + req->name + "' enabled=" + (req->enabled ? "true" : "false"))
        : ctx_.db->lastError();
      should_clear_costmap = ok && !req->enabled;
    } else {
      std::string zt = req->zone_type;
      for (auto & c : zt) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
      }
      if (zt != "NO_GO" && zt != "SLOW_ZONE") {
        res->success = false;
        res->message = "zone_type must be 'NO_GO' or 'SLOW_ZONE'.";
        return;
      }
      if (req->vertices.size() < 3) {
        res->success = false;
        res->message = "Polygon zone requires at least 3 vertices.";
        return;
      }
      ZoneInfo z;
      z.name = req->name;
      z.room_name = req->room_name.empty() ? cur_map : req->room_name;
      z.zone_type = zt;
      for (const auto & pt : req->vertices) {
        z.vertices.push_back({pt.x, pt.y});
      }
      z.speed_limit = (req->speed_limit > 0.05f)
        ? std::clamp(static_cast<double>(req->speed_limit), 0.05, 1.0)
        : 0.18;
      z.enabled = req->enabled;
      ok = ctx_.db->upsertZone(z);
      msg = ok
        ? ("Saved zone '" + z.name + "' (" + z.zone_type + ") in '" + z.room_name + "'")
        : ctx_.db->lastError();
      should_clear_costmap = ok && !z.enabled;
    }
    if (ok) {
      *ctx_.cached_zones = ctx_.db->getAllZones(false);
    }
  }

  res->success = ok;
  res->message = msg;
  if (ok) {
    publishZonesCloud();
    ctx_.publish_markers();
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    if (ctx_.get_robot_pose(rx, ry, ryaw)) {
      updateZoneSpeedThrottle(rx, ry);
    }
    if (should_clear_costmap) {
      ctx_.clear_costmaps_async();
    }
    RCLCPP_INFO(ctx_.node->get_logger(), "[Semantic Zones] %s", msg.c_str());
  } else {
    RCLCPP_WARN(ctx_.node->get_logger(), "[Semantic Zones] %s", msg.c_str());
  }
}

void ZoneManager::publishZonesCloud()
{
  const std::string cur_map = ctx_.get_current_map();
  std::vector<ZoneInfo> zones;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    zones = *ctx_.cached_zones;
  }

  std::vector<float> pts;
  for (const auto & z : zones) {
    if (!z.enabled || z.zone_type != "NO_GO" || z.room_name != cur_map || z.vertices.size() < 3) {
      continue;
    }
    double xmin = z.vertices[0].x, xmax = z.vertices[0].x;
    double ymin = z.vertices[0].y, ymax = z.vertices[0].y;
    for (const auto & v : z.vertices) {
      xmin = std::min(xmin, v.x);
      xmax = std::max(xmax, v.x);
      ymin = std::min(ymin, v.y);
      ymax = std::max(ymax, v.y);
    }
    const size_t n_v = z.vertices.size();
    for (size_t i = 0; i < n_v; ++i) {
      const auto & v0 = z.vertices[i];
      const auto & v1 = z.vertices[(i + 1) % n_v];
      const double seg = std::hypot(v1.x - v0.x, v1.y - v0.y);
      const int steps = std::max(1, static_cast<int>(seg / 0.10));
      for (int k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(steps);
        pts.push_back(static_cast<float>(v0.x + t * (v1.x - v0.x)));
        pts.push_back(static_cast<float>(v0.y + t * (v1.y - v0.y)));
        pts.push_back(0.15f);
      }
    }
    for (double y = ymin; y <= ymax + 1e-6; y += 0.15) {
      for (double x = xmin; x <= xmax + 1e-6; x += 0.15) {
        if (WormholeDatabase::pointInPolygon(x, y, z.vertices)) {
          pts.push_back(static_cast<float>(x));
          pts.push_back(static_cast<float>(y));
          pts.push_back(0.15f);
        }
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
  zones_cloud_pub_->publish(cloud);
}

void ZoneManager::appendZoneMarkers(
  visualization_msgs::msg::MarkerArray & arr,
  const std::vector<ZoneInfo> & zones,
  const std::string & current_map,
  const rclcpp::Time & stamp,
  std::string & marker_sig)
{
  int zone_mid = 0;
  for (const auto & z : zones) {
    if (!z.enabled || z.room_name != current_map || z.vertices.size() < 3) {
      continue;
    }
    marker_sig += ";" + z.name + ":" + z.zone_type + ":" + std::to_string(z.vertices.size());
    const bool is_nogo = (z.zone_type == "NO_GO");
    visualization_msgs::msg::Marker poly;
    poly.header.frame_id = "map";
    poly.header.stamp = stamp;
    poly.ns = "zones";
    poly.id = zone_mid++;
    poly.type = visualization_msgs::msg::Marker::LINE_STRIP;
    poly.action = visualization_msgs::msg::Marker::ADD;
    poly.scale.x = 0.08;
    poly.color.r = 0.98f;
    poly.color.g = is_nogo ? 0.16f : 0.72f;
    poly.color.b = is_nogo ? 0.10f : 0.05f;
    poly.color.a = 0.95f;
    double cx = 0.0, cy = 0.0;
    for (const auto & v : z.vertices) {
      geometry_msgs::msg::Point pt;
      pt.x = v.x;
      pt.y = v.y;
      pt.z = 0.05;
      poly.points.push_back(pt);
      cx += v.x;
      cy += v.y;
    }
    geometry_msgs::msg::Point close_pt;
    close_pt.x = z.vertices.front().x;
    close_pt.y = z.vertices.front().y;
    close_pt.z = 0.05;
    poly.points.push_back(close_pt);
    arr.markers.push_back(poly);

    visualization_msgs::msg::Marker lbl;
    lbl.header.frame_id = "map";
    lbl.header.stamp = stamp;
    lbl.ns = "zones";
    lbl.id = zone_mid++;
    lbl.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    lbl.action = visualization_msgs::msg::Marker::ADD;
    lbl.pose.position.x = cx / static_cast<double>(z.vertices.size());
    lbl.pose.position.y = cy / static_cast<double>(z.vertices.size());
    lbl.pose.position.z = 0.45;
    lbl.scale.z = 0.22;
    lbl.color.r = poly.color.r;
    lbl.color.g = poly.color.g;
    lbl.color.b = poly.color.b;
    lbl.color.a = 1.0f;
    lbl.text = is_nogo
      ? ("NO-GO: " + z.name)
      : ("SLOW (" + std::to_string(z.speed_limit).substr(0, 4) + "m/s): " + z.name);
    arr.markers.push_back(lbl);
  }
  for (int stale_id = zone_mid; stale_id < prev_zone_marker_count_; ++stale_id) {
    visualization_msgs::msg::Marker del_z;
    del_z.header.frame_id = "map";
    del_z.header.stamp = stamp;
    del_z.ns = "zones";
    del_z.id = stale_id;
    del_z.action = visualization_msgs::msg::Marker::DELETE;
    arr.markers.push_back(del_z);
  }
  prev_zone_marker_count_ = zone_mid;
}

void ZoneManager::updateZoneSpeedThrottle(double rx, double ry)
{
  const std::string cur_map = ctx_.get_current_map();
  const double user_speed = ctx_.get_user_max_speed();
  const double cur_speed = ctx_.get_max_speed();
  std::vector<ZoneInfo> zones;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    zones = *ctx_.cached_zones;
  }
  std::string matched_name;
  double matched_limit = user_speed;
  for (const auto & z : zones) {
    if (!z.enabled || z.zone_type != "SLOW_ZONE" || z.room_name != cur_map) {
      continue;
    }
    if (WormholeDatabase::pointInPolygon(rx, ry, z.vertices)) {
      if (matched_name.empty() || z.speed_limit < matched_limit) {
        matched_name = z.name;
        matched_limit = std::min(user_speed, z.speed_limit);
      }
    }
  }
  if (!matched_name.empty()) {
    if (active_slow_zone_ != matched_name || std::abs(cur_speed - matched_limit) > 0.01) {
      active_slow_zone_ = matched_name;
      RCLCPP_INFO(ctx_.node->get_logger(),
        "[SLOW_ZONE] Entered '%s' -> throttling max_speed to %.2f m/s",
        matched_name.c_str(), matched_limit);
      ctx_.apply_max_speed(matched_limit, false);
    }
  } else if (!active_slow_zone_.empty()) {
    RCLCPP_INFO(ctx_.node->get_logger(),
      "[SLOW_ZONE] Exited '%s' -> restoring max_speed to %.2f m/s",
      active_slow_zone_.c_str(), user_speed);
    active_slow_zone_.clear();
    ctx_.apply_max_speed(user_speed, false);
  }
}

}  // namespace mobile_robot_multimap
