/*
 * =============================================================================
 * Workshop 4 C++ Interactive Wormhole, Location & Zone Recorder Node / CLI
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

#include "mobile_robot_multimap/wormhole_recorder.hpp"

#include <sqlite3.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

namespace mobile_robot_multimap
{

std::string WormholeRecorderApp::defaultDbPath()
{
  try {
    return ament_index_cpp::get_package_share_directory("mobile_robot_multimap") +
      "/database/wormholes.db";
  } catch (const std::exception &) {
    namespace fs = std::filesystem;
    for (const auto & rel : {"src/mobile_robot_multimap/database/wormholes.db", "database/wormholes.db"}) {
      if (fs::exists(rel)) {
        return fs::absolute(rel).string();
      }
    }
    const char * home = std::getenv("HOME");
    return std::string(home ? home : "/tmp") +
      "/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db";
  }
}

Pose2D WormholeRecorderApp::captureLivePose(bool use_clicked_point)
{
  Pose2D out;
  auto node = rclcpp::Node::make_shared("wormhole_recorder_cpp");

  if (use_clicked_point) {
    bool got = false;
    auto sub = node->create_subscription<geometry_msgs::msg::PointStamped>(
      "/clicked_point", 10,
      [&out, &got](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
        out.x = msg->point.x;
        out.y = msg->point.y;
        out.yaw = 0.0;
        out.valid = true;
        got = true;
      });
    RCLCPP_INFO(node->get_logger(),
      "Waiting for RViz 'Publish Point' click on /clicked_point...");
    while (rclcpp::ok() && !got) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(50ms);
    }
    (void)sub;
    return out;
  }

  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  auto tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
  RCLCPP_INFO(node->get_logger(),
    "Reading live robot pose (map -> base_footprint)...");
  for (int i = 0; i < 30 && rclcpp::ok(); ++i) {
    rclcpp::spin_some(node);
    try {
      const auto tf = tf_buffer->lookupTransform("map", "base_footprint", tf2::TimePointZero);
      const auto & q = tf.transform.rotation;
      out.x = tf.transform.translation.x;
      out.y = tf.transform.translation.y;
      out.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      out.valid = true;
      return out;
    } catch (const tf2::TransformException &) {
    }
    std::this_thread::sleep_for(100ms);
  }
  (void)tf_listener;
  return out;
}

std::vector<ZoneVertex> WormholeRecorderApp::captureClickedPolygon(int point_count)
{
  std::vector<ZoneVertex> pts;
  const int target = std::max(3, point_count);
  auto node = rclcpp::Node::make_shared("wormhole_zone_clicker");
  auto sub = node->create_subscription<geometry_msgs::msg::PointStamped>(
    "/clicked_point", 10,
    [&pts, target](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
      if (static_cast<int>(pts.size()) >= target) {
        return;
      }
      pts.push_back({msg->point.x, msg->point.y});
      std::cout << "  [" << pts.size() << "/" << target << "] Captured corner ("
                << msg->point.x << ", " << msg->point.y << ")\n";
    });
  std::cout << "Click " << target << " polygon corners in RViz using 'Publish Point'...\n";
  while (rclcpp::ok() && static_cast<int>(pts.size()) < target) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }
  (void)sub;
  return pts;
}

int WormholeRecorderApp::cmdList(const std::string & db_path)
{
  WormholeDatabase db(db_path);
  if (!db.isOpen()) {
    std::cerr << "Error opening DB '" << db_path << "': " << db.lastError() << "\n";
    return 1;
  }

  std::cout << "=== ROOMS ===\n";
  for (const auto & r : db.getAllRooms()) {
    std::cout << "  " << std::left << std::setw(15) << r.name
              << " | " << std::setw(22) << r.label
              << " | " << r.map_yaml << "\n";
  }

  std::cout << "\n=== WORMHOLES ===\n";
  for (const auto & w : db.getAllEdges(false)) {
    std::cout << "  #" << std::right << std::setw(2) << w.id << " "
              << std::left << std::setw(12) << w.from_map
              << " -> " << std::setw(12) << w.to_map
              << " @ (" << std::right << std::fixed << std::setprecision(2)
              << std::setw(6) << w.entry_x << ", " << std::setw(6) << w.entry_y << ") "
              << (w.is_open ? "[OPEN]" : "[CLOSED]") << "\n";
  }

  std::cout << "\n=== SEMANTIC LOCATIONS ===\n";
  for (const auto & l : db.getAllLocations()) {
    std::cout << "  " << std::left << std::setw(16) << l.name
              << " | " << std::setw(12) << l.room_name
              << " @ (" << std::right << std::fixed << std::setprecision(2)
              << std::setw(6) << l.x << ", " << std::setw(6) << l.y << ") | "
              << l.description << "\n";
  }

  std::cout << "\n=== SEMANTIC ZONES ===\n";
  for (const auto & z : db.getAllZones(false)) {
    std::cout << "  " << std::left << std::setw(18) << z.name
              << " | " << std::setw(12) << z.room_name
              << " | " << std::setw(9) << z.zone_type
              << " | limit=" << std::fixed << std::setprecision(2) << z.speed_limit << "m/s"
              << " | " << (z.enabled ? "[ENABLED]" : "[DISABLED]") << "\n";
  }
  return 0;
}

int WormholeRecorderApp::cmdAddRoom(
  const std::string & db_path,
  const std::string & name,
  const std::string & map_yaml,
  const std::string & label,
  double spawn_x,
  double spawn_y)
{
  sqlite3 * conn = nullptr;
  if (sqlite3_open(db_path.c_str(), &conn) != SQLITE_OK) {
    std::cerr << "Failed to open SQLite DB: " << (conn ? sqlite3_errmsg(conn) : "null") << "\n";
    if (conn) sqlite3_close(conn);
    return 1;
  }
  sqlite3_stmt * stmt = nullptr;
  const char * sql =
    "INSERT OR REPLACE INTO rooms (name, label, map_yaml, spawn_x, spawn_y) "
    "VALUES (?, ?, ?, ?, ?);";
  if (sqlite3_prepare_v2(conn, sql, -1, &stmt, nullptr) != SQLITE_OK) {
    std::cerr << "SQLite error: " << sqlite3_errmsg(conn) << "\n";
    sqlite3_close(conn);
    return 1;
  }
  const std::string eff_label = label.empty() ? name : label;
  sqlite3_bind_text(stmt, 1, name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 2, eff_label.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 3, map_yaml.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_double(stmt, 4, spawn_x);
  sqlite3_bind_double(stmt, 5, spawn_y);
  const int rc = sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  sqlite3_close(conn);
  if (rc != SQLITE_DONE) {
    std::cerr << "Failed inserting room '" << name << "'.\n";
    return 1;
  }
  std::cout << "Added/updated room '" << name << "' (" << map_yaml << ")\n";
  return 0;
}

int WormholeRecorderApp::cmdRecordWormhole(
  const std::string & db_path,
  const std::string & from_map,
  const std::string & to_map,
  bool use_click,
  bool has_explicit_coords,
  double x,
  double y,
  double yaw,
  bool bidirectional)
{
  if (!has_explicit_coords) {
    const Pose2D p = captureLivePose(use_click);
    if (!p.valid) {
      std::cerr << "Error: could not capture pose (start localization or pass --coords X Y YAW).\n";
      return 1;
    }
    x = p.x;
    y = p.y;
    yaw = p.yaw;
  }

  sqlite3 * conn = nullptr;
  if (sqlite3_open(db_path.c_str(), &conn) != SQLITE_OK) {
    std::cerr << "Failed to open SQLite DB.\n";
    if (conn) sqlite3_close(conn);
    return 1;
  }

  const auto insert_edge = [&](const std::string & a, const std::string & b, double eyaw) {
    sqlite3_stmt * s = nullptr;
    const char * sql =
      "INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, "
      "target_x, target_y, target_yaw, overlap_radius, is_open) "
      "VALUES (?, ?, ?, ?, ?, ?, ?, ?, 0.65, 1);";
    if (sqlite3_prepare_v2(conn, sql, -1, &s, nullptr) != SQLITE_OK) {
      return false;
    }
    sqlite3_bind_text(s, 1, a.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(s, 2, b.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_double(s, 3, x);
    sqlite3_bind_double(s, 4, y);
    sqlite3_bind_double(s, 5, eyaw);
    sqlite3_bind_double(s, 6, x);
    sqlite3_bind_double(s, 7, y);
    sqlite3_bind_double(s, 8, eyaw);
    const int rc = sqlite3_step(s);
    sqlite3_finalize(s);
    return rc == SQLITE_DONE;
  };

  bool ok = insert_edge(from_map, to_map, yaw);
  if (ok && bidirectional) {
    ok = insert_edge(to_map, from_map, yaw + M_PI);
  }
  sqlite3_close(conn);
  if (!ok) {
    std::cerr << "Error inserting wormhole.\n";
    return 1;
  }
  std::cout << "Recorded wormhole " << from_map << " <-> " << to_map
            << " @ (" << std::fixed << std::setprecision(2) << x << ", " << y
            << ", yaw=" << yaw << ")\n";
  return 0;
}

int WormholeRecorderApp::cmdRecordLocation(
  const std::string & db_path,
  const std::string & name,
  const std::string & room_name,
  const std::string & desc,
  bool use_click,
  bool has_explicit_coords,
  double x,
  double y,
  double yaw)
{
  if (!has_explicit_coords) {
    const Pose2D p = captureLivePose(use_click);
    if (!p.valid) {
      std::cerr << "Error: could not capture pose.\n";
      return 1;
    }
    x = p.x;
    y = p.y;
    yaw = p.yaw;
  }

  sqlite3 * conn = nullptr;
  if (sqlite3_open(db_path.c_str(), &conn) != SQLITE_OK) {
    if (conn) sqlite3_close(conn);
    return 1;
  }
  sqlite3_stmt * s = nullptr;
  const char * sql =
    "INSERT OR REPLACE INTO locations (name, room_name, x, y, yaw, description) "
    "VALUES (?, ?, ?, ?, ?, ?);";
  if (sqlite3_prepare_v2(conn, sql, -1, &s, nullptr) != SQLITE_OK) {
    sqlite3_close(conn);
    return 1;
  }
  const std::string eff_desc = desc.empty() ? ("Saved location " + name) : desc;
  sqlite3_bind_text(s, 1, name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(s, 2, room_name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_double(s, 3, x);
  sqlite3_bind_double(s, 4, y);
  sqlite3_bind_double(s, 5, yaw);
  sqlite3_bind_text(s, 6, eff_desc.c_str(), -1, SQLITE_TRANSIENT);
  const int rc = sqlite3_step(s);
  sqlite3_finalize(s);
  sqlite3_close(conn);
  if (rc != SQLITE_DONE) {
    return 1;
  }
  std::cout << "Recorded location '" << name << "' in '" << room_name << "' @ ("
            << std::fixed << std::setprecision(2) << x << ", " << y << ")\n";
  return 0;
}

int WormholeRecorderApp::cmdSetDoor(
  const std::string & from_map,
  const std::string & to_map,
  bool is_open)
{
  auto node = rclcpp::Node::make_shared("wormhole_recorder_cpp");
  auto client = node->create_client<mobile_robot_msgs::srv::SetWormholeState>("/set_wormhole_state");
  if (!client->wait_for_service(5s)) {
    std::cerr << "Error: /set_wormhole_state service unavailable.\n";
    return 1;
  }
  auto req = std::make_shared<mobile_robot_msgs::srv::SetWormholeState::Request>();
  req->from_map = from_map;
  req->to_map = to_map;
  req->is_open = is_open;
  req->bidirectional = true;
  auto fut = client->async_send_request(req);
  if (rclcpp::spin_until_future_complete(node, fut) != rclcpp::FutureReturnCode::SUCCESS) {
    std::cerr << "Service call failed.\n";
    return 1;
  }
  const auto res = fut.get();
  std::cout << res->message << "\n";
  return res->success ? 0 : 1;
}

int WormholeRecorderApp::cmdRemoveRoom(const std::string & db_path, const std::string & name)
{
  sqlite3 * conn = nullptr;
  if (sqlite3_open(db_path.c_str(), &conn) != SQLITE_OK) {
    if (conn) sqlite3_close(conn);
    return 1;
  }
  sqlite3_stmt * s = nullptr;
  int rc = SQLITE_ERROR;
  if (sqlite3_prepare_v2(conn, "DELETE FROM rooms WHERE name = ?;", -1, &s, nullptr) == SQLITE_OK) {
    sqlite3_bind_text(s, 1, name.c_str(), -1, SQLITE_TRANSIENT);
    rc = sqlite3_step(s);
    sqlite3_finalize(s);
  }
  const int changes = sqlite3_changes(conn);
  sqlite3_close(conn);
  if (rc != SQLITE_DONE) return 1;
  std::cout << "Removed room '" << name << "' (rows=" << changes << ")\n";
  return 0;
}

int WormholeRecorderApp::cmdRemoveLocation(const std::string & db_path, const std::string & name)
{
  sqlite3 * conn = nullptr;
  if (sqlite3_open(db_path.c_str(), &conn) != SQLITE_OK) {
    if (conn) sqlite3_close(conn);
    return 1;
  }
  sqlite3_stmt * s = nullptr;
  int rc = SQLITE_ERROR;
  if (sqlite3_prepare_v2(conn, "DELETE FROM locations WHERE name = ?;", -1, &s, nullptr) == SQLITE_OK) {
    sqlite3_bind_text(s, 1, name.c_str(), -1, SQLITE_TRANSIENT);
    rc = sqlite3_step(s);
    sqlite3_finalize(s);
  }
  const int changes = sqlite3_changes(conn);
  sqlite3_close(conn);
  if (rc != SQLITE_DONE) return 1;
  std::cout << "Removed location '" << name << "' (rows=" << changes << ")\n";
  return 0;
}

int WormholeRecorderApp::cmdRemoveWormhole(
  const std::string & db_path,
  const std::string & from_map,
  const std::string & to_map)
{
  sqlite3 * conn = nullptr;
  if (sqlite3_open(db_path.c_str(), &conn) != SQLITE_OK) {
    if (conn) sqlite3_close(conn);
    return 1;
  }
  sqlite3_stmt * s = nullptr;
  int rc = SQLITE_ERROR;
  const char * sql =
    "DELETE FROM wormholes WHERE (from_map = ? AND to_map = ?) OR (from_map = ? AND to_map = ?);";
  if (sqlite3_prepare_v2(conn, sql, -1, &s, nullptr) == SQLITE_OK) {
    sqlite3_bind_text(s, 1, from_map.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(s, 2, to_map.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(s, 3, to_map.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(s, 4, from_map.c_str(), -1, SQLITE_TRANSIENT);
    rc = sqlite3_step(s);
    sqlite3_finalize(s);
  }
  const int changes = sqlite3_changes(conn);
  sqlite3_close(conn);
  if (rc != SQLITE_DONE) return 1;
  std::cout << "Removed wormhole '" << from_map << " <-> " << to_map << "' (rows=" << changes << ")\n";
  return 0;
}

int WormholeRecorderApp::cmdProbeDoor(const std::string & from_map, const std::string & to_map)
{
  auto node = rclcpp::Node::make_shared("wormhole_recorder_cpp");
  auto client = node->create_client<mobile_robot_msgs::srv::ProbeDoor>("/probe_door");
  if (!client->wait_for_service(5s)) {
    std::cerr << "Error: /probe_door service unavailable.\n";
    return 1;
  }
  auto req = std::make_shared<mobile_robot_msgs::srv::ProbeDoor::Request>();
  req->from_map = from_map;
  req->to_map = to_map;
  auto fut = client->async_send_request(req);
  if (rclcpp::spin_until_future_complete(node, fut) != rclcpp::FutureReturnCode::SUCCESS) {
    std::cerr << "Service call failed.\n";
    return 1;
  }
  const auto res = fut.get();
  std::cout << res->message << "\n";
  return res->success ? 0 : 1;
}

int WormholeRecorderApp::cmdSetZone(const std::string & db_path, const std::string & name, bool enabled)
{
  auto node = rclcpp::Node::make_shared("wormhole_recorder_cpp");
  auto client = node->create_client<mobile_robot_msgs::srv::SetZone>("/set_zone");
  if (client->wait_for_service(1s)) {
    auto req = std::make_shared<mobile_robot_msgs::srv::SetZone::Request>();
    req->name = name;
    req->enabled = enabled;
    auto fut = client->async_send_request(req);
    if (rclcpp::spin_until_future_complete(node, fut) == rclcpp::FutureReturnCode::SUCCESS) {
      const auto res = fut.get();
      std::cout << res->message << "\n";
      return res->success ? 0 : 1;
    }
  }
  WormholeDatabase db(db_path);
  if (!db.setZoneEnabled(name, enabled)) {
    std::cerr << "Error: " << db.lastError() << "\n";
    return 1;
  }
  std::cout << "Updated zone '" << name << "' enabled=" << (enabled ? "true" : "false") << " in DB\n";
  return 0;
}

int WormholeRecorderApp::cmdAddZone(const std::string & db_path, const ZoneInfo & zone)
{
  auto node = rclcpp::Node::make_shared("wormhole_recorder_cpp");
  auto client = node->create_client<mobile_robot_msgs::srv::SetZone>("/set_zone");
  if (client->wait_for_service(1s)) {
    auto req = std::make_shared<mobile_robot_msgs::srv::SetZone::Request>();
    req->name = zone.name;
    req->room_name = zone.room_name;
    req->zone_type = zone.zone_type;
    req->speed_limit = static_cast<float>(zone.speed_limit);
    req->enabled = zone.enabled;
    for (const auto & v : zone.vertices) {
      geometry_msgs::msg::Point pt;
      pt.x = v.x;
      pt.y = v.y;
      req->vertices.push_back(pt);
    }
    auto fut = client->async_send_request(req);
    if (rclcpp::spin_until_future_complete(node, fut) == rclcpp::FutureReturnCode::SUCCESS) {
      const auto res = fut.get();
      std::cout << res->message << "\n";
      return res->success ? 0 : 1;
    }
  }
  WormholeDatabase db(db_path);
  if (!db.upsertZone(zone)) {
    std::cerr << "Error: " << db.lastError() << "\n";
    return 1;
  }
  std::cout << "Saved zone '" << zone.name << "' (" << zone.zone_type << ") to DB\n";
  return 0;
}

int WormholeRecorderApp::cmdRemoveZone(const std::string & db_path, const std::string & name)
{
  auto node = rclcpp::Node::make_shared("wormhole_recorder_cpp");
  auto client = node->create_client<mobile_robot_msgs::srv::SetZone>("/set_zone");
  if (client->wait_for_service(1s)) {
    auto req = std::make_shared<mobile_robot_msgs::srv::SetZone::Request>();
    req->name = name;
    req->remove = true;
    auto fut = client->async_send_request(req);
    if (rclcpp::spin_until_future_complete(node, fut) == rclcpp::FutureReturnCode::SUCCESS) {
      const auto res = fut.get();
      std::cout << res->message << "\n";
      return res->success ? 0 : 1;
    }
  }
  WormholeDatabase db(db_path);
  if (!db.removeZone(name)) {
    std::cerr << "Error: " << db.lastError() << "\n";
    return 1;
  }
  std::cout << "Removed zone '" << name << "' from DB\n";
  return 0;
}

}  // namespace mobile_robot_multimap

static void printUsage()
{
  std::cout
    << "Usage: ros2 run mobile_robot_multimap wormhole_recorder [--db PATH] <cmd> ...\n"
    << "Commands:\n"
    << "  list\n"
    << "  add-room <name> <map_yaml> [--label TEXT] [--spawn X Y]\n"
    << "  record-wormhole <from_map> <to_map> [--click | --coords X Y YAW | --entry-x X --entry-y Y --entry-yaw YAW] [--bidirectional | --one-way]\n"
    << "  record-location <name> <room_name> [--desc TEXT] [--click | --coords X Y YAW]\n"
    << "  set-door <from_map> <to_map> <open|closed>\n"
    << "  probe-door <from_map> <to_map>\n"
    << "  add-zone <name> <room_name|auto> <NO_GO|SLOW_ZONE> [--poly X1 Y1 X2 Y2 X3 Y3 ... | --click [--points N]] [--speed S] [--disabled]\n"
    << "  set-zone <name> <enabled|disabled>\n"
    << "  remove-zone <name>\n"
    << "  remove-room <name>\n"
    << "  remove-location <name>\n"
    << "  remove-wormhole <from_map> <to_map>\n";
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::string db_path = mobile_robot_multimap::WormholeRecorderApp::defaultDbPath();
  std::vector<std::string> args;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--db" && i + 1 < argc) {
      db_path = argv[++i];
    } else {
      args.push_back(a);
    }
  }
  if (args.empty()) {
    printUsage();
    rclcpp::shutdown();
    return 1;
  }

  int rc = 1;
  const std::string & cmd = args[0];
  if (cmd == "list") {
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdList(db_path);
  } else if (cmd == "add-room" && args.size() >= 3) {
    std::string label;
    double sx = 0.0, sy = 0.0;
    for (size_t i = 3; i < args.size(); ++i) {
      if (args[i] == "--label" && i + 1 < args.size()) label = args[++i];
      else if (args[i] == "--spawn" && i + 2 < args.size()) {
        sx = std::stod(args[++i]);
        sy = std::stod(args[++i]);
      }
    }
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdAddRoom(db_path, args[1], args[2], label, sx, sy);
  } else if (cmd == "record-wormhole" && args.size() >= 3) {
    bool click = false, explicit_coords = false, bidir = true;
    double x = 0.0, y = 0.0, yaw = 0.0;
    for (size_t i = 3; i < args.size(); ++i) {
      if (args[i] == "--click") click = true;
      else if (args[i] == "--one-way") bidir = false;
      else if (args[i] == "--bidirectional") bidir = true;
      else if (args[i] == "--entry-x" && i + 1 < args.size()) {
        explicit_coords = true;
        x = std::stod(args[++i]);
      } else if (args[i] == "--entry-y" && i + 1 < args.size()) {
        explicit_coords = true;
        y = std::stod(args[++i]);
      } else if (args[i] == "--entry-yaw" && i + 1 < args.size()) {
        explicit_coords = true;
        yaw = std::stod(args[++i]);
      } else if (args[i] == "--coords" && i + 3 < args.size()) {
        explicit_coords = true;
        x = std::stod(args[++i]);
        y = std::stod(args[++i]);
        yaw = std::stod(args[++i]);
      }
    }
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdRecordWormhole(
      db_path, args[1], args[2], click, explicit_coords, x, y, yaw, bidir);
  } else if (cmd == "record-location" && args.size() >= 3) {
    bool click = false, explicit_coords = false;
    double x = 0.0, y = 0.0, yaw = 0.0;
    std::string desc;
    for (size_t i = 3; i < args.size(); ++i) {
      if (args[i] == "--click") click = true;
      else if (args[i] == "--desc" && i + 1 < args.size()) desc = args[++i];
      else if (args[i] == "--coords" && i + 3 < args.size()) {
        explicit_coords = true;
        x = std::stod(args[++i]);
        y = std::stod(args[++i]);
        yaw = std::stod(args[++i]);
      }
    }
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdRecordLocation(
      db_path, args[1], args[2], desc, click, explicit_coords, x, y, yaw);
  } else if (cmd == "set-door" && args.size() >= 4) {
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdSetDoor(args[1], args[2], args[3] == "open");
  } else if (cmd == "probe-door" && args.size() >= 3) {
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdProbeDoor(args[1], args[2]);
  } else if (cmd == "set-zone" && args.size() >= 3) {
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdSetZone(db_path, args[1], args[2] == "enabled" || args[2] == "enable" || args[2] == "on");
  } else if (cmd == "remove-zone" && args.size() >= 2) {
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdRemoveZone(db_path, args[1]);
  } else if (cmd == "add-zone" && args.size() >= 4) {
    mobile_robot_multimap::ZoneInfo z;
    z.name = args[1];
    z.room_name = args[2];
    z.zone_type = args[3];
    for (auto & c : z.zone_type) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    z.enabled = true;
    z.speed_limit = 0.18;
    bool use_click = false;
    int click_points = 4;
    for (size_t i = 4; i < args.size(); ++i) {
      if (args[i] == "--speed" && i + 1 < args.size()) {
        z.speed_limit = std::stod(args[++i]);
      } else if (args[i] == "--disabled") {
        z.enabled = false;
      } else if (args[i] == "--click") {
        use_click = true;
      } else if (args[i] == "--points" && i + 1 < args.size()) {
        click_points = std::max(3, std::stoi(args[++i]));
      } else if (args[i] == "--poly") {
        for (size_t j = i + 1; j + 1 < args.size(); j += 2) {
          if (args[j].rfind("--", 0) == 0 || args[j + 1].rfind("--", 0) == 0) {
            break;
          }
          z.vertices.push_back({std::stod(args[j]), std::stod(args[j + 1])});
          i = j + 1;
        }
      }
    }
    if (use_click) {
      z.vertices = mobile_robot_multimap::WormholeRecorderApp::captureClickedPolygon(click_points);
    }
    if (z.vertices.size() < 3) {
      std::cerr << "Error: add-zone requires --poly with >= 3 (X Y) pairs or --click.\n";
    } else {
      double cx = 0.0, cy = 0.0;
      for (const auto & v : z.vertices) {
        cx += v.x;
        cy += v.y;
      }
      cx /= static_cast<double>(z.vertices.size());
      cy /= static_cast<double>(z.vertices.size());
      std::string rl = z.room_name;
      for (auto & c : rl) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
      mobile_robot_multimap::WormholeDatabase room_db(db_path);
      const auto detected = room_db.isOpen() ? room_db.findRoomAtPoint(cx, cy) : std::nullopt;
      if (rl == "auto" || rl == "current") {
        z.room_name = detected.value_or("");
        if (!z.room_name.empty()) {
          std::cout << "Auto-detected room '" << z.room_name << "' from polygon center ("
                    << cx << ", " << cy << ").\n";
        }
      } else if (use_click && detected.has_value() && *detected != z.room_name) {
        std::cout << "Note: Clicked points center (" << cx << ", " << cy << ") is inside '"
                  << *detected << "' (not '" << z.room_name << "') -> assigning zone to '"
                  << *detected << "'.\n";
        z.room_name = *detected;
      }
      rc = mobile_robot_multimap::WormholeRecorderApp::cmdAddZone(db_path, z);
    }
  } else if (cmd == "remove-room" && args.size() >= 2) {
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdRemoveRoom(db_path, args[1]);
  } else if (cmd == "remove-location" && args.size() >= 2) {
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdRemoveLocation(db_path, args[1]);
  } else if (cmd == "remove-wormhole" && args.size() >= 3) {
    rc = mobile_robot_multimap::WormholeRecorderApp::cmdRemoveWormhole(db_path, args[1], args[2]);
  } else {
    printUsage();
  }

  rclcpp::shutdown();
  return rc;
}
