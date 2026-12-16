/*
 * =============================================================================
 * Workshop 4 C++ WormholeDatabase & Distance-Weighted Dijkstra Implementation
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

#include "mobile_robot_multimap/wormhole_db.hpp"

#include <sqlite3.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <queue>
#include <sstream>
#include <unordered_map>

namespace mobile_robot_multimap
{

namespace
{
class SqliteHandle
{
public:
  SqliteHandle(const std::string & path, int flags = SQLITE_OPEN_READONLY)
  {
    rc_ = sqlite3_open_v2(path.c_str(), &db_, flags, nullptr);
  }
  ~SqliteHandle()
  {
    if (db_ != nullptr) {
      sqlite3_close(db_);
    }
  }
  sqlite3 * get() const { return db_; }
  int rc() const { return rc_; }

private:
  sqlite3 * db_{nullptr};
  int rc_{SQLITE_ERROR};
};
}  // namespace

WormholeDatabase::WormholeDatabase(const std::string & db_path)
: db_path_(db_path)
{
  SqliteHandle handle(db_path_);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = handle.get() ? sqlite3_errmsg(handle.get()) : "Failed to open SQLite DB";
    open_ok_ = false;
    return;
  }
  open_ok_ = true;
}

bool WormholeDatabase::roomExists(const std::string & room_name) const
{
  return getRoomMapYaml(room_name).has_value();
}

std::optional<std::string> WormholeDatabase::getRoomMapYaml(const std::string & room_name) const
{
  const auto info = getRoomInfo(room_name);
  if (!info.has_value()) {
    return std::nullopt;
  }
  return info->map_yaml;
}

std::optional<RoomInfo> WormholeDatabase::getRoomInfo(const std::string & room_name) const
{
  SqliteHandle handle(db_path_);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return std::nullopt;
  }

  const char * sql =
    "SELECT name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax "
    "FROM rooms WHERE name = ? LIMIT 1;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(handle.get(), sql, -1, &stmt, nullptr) != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return std::nullopt;
  }

  sqlite3_bind_text(stmt, 1, room_name.c_str(), -1, SQLITE_TRANSIENT);

  std::optional<RoomInfo> result;
  if (sqlite3_step(stmt) == SQLITE_ROW) {
    RoomInfo r;
    const auto * c0 = sqlite3_column_text(stmt, 0);
    const auto * c1 = sqlite3_column_text(stmt, 1);
    const auto * c2 = sqlite3_column_text(stmt, 2);
    r.name = c0 ? reinterpret_cast<const char *>(c0) : "";
    r.label = c1 ? reinterpret_cast<const char *>(c1) : "";
    r.map_yaml = c2 ? reinterpret_cast<const char *>(c2) : "";
    r.spawn_x = sqlite3_column_double(stmt, 3);
    r.spawn_y = sqlite3_column_double(stmt, 4);
    r.xmin = sqlite3_column_double(stmt, 5);
    r.xmax = sqlite3_column_double(stmt, 6);
    r.ymin = sqlite3_column_double(stmt, 7);
    r.ymax = sqlite3_column_double(stmt, 8);
    result = r;
  }
  sqlite3_finalize(stmt);
  return result;
}

std::vector<RoomInfo> WormholeDatabase::getAllRooms() const
{
  std::vector<RoomInfo> rooms;
  SqliteHandle handle(db_path_);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return rooms;
  }

  const char * sql =
    "SELECT name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax FROM rooms;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(handle.get(), sql, -1, &stmt, nullptr) != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return rooms;
  }

  while (sqlite3_step(stmt) == SQLITE_ROW) {
    RoomInfo r;
    r.name = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 0));
    r.label = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 1));
    r.map_yaml = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 2));
    r.spawn_x = sqlite3_column_double(stmt, 3);
    r.spawn_y = sqlite3_column_double(stmt, 4);
    r.xmin = sqlite3_column_double(stmt, 5);
    r.xmax = sqlite3_column_double(stmt, 6);
    r.ymin = sqlite3_column_double(stmt, 7);
    r.ymax = sqlite3_column_double(stmt, 8);
    rooms.push_back(std::move(r));
  }
  sqlite3_finalize(stmt);
  return rooms;
}

std::optional<std::string> WormholeDatabase::findRoomAtPoint(double x, double y) const
{
  for (const auto & r : getAllRooms()) {
    if (x >= r.xmin && x <= r.xmax && y >= r.ymin && y <= r.ymax) {
      return r.name;
    }
  }
  return std::nullopt;
}

std::optional<LocationInfo> WormholeDatabase::getLocation(const std::string & name) const
{
  SqliteHandle handle(db_path_);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return std::nullopt;
  }

  const char * sql =
    "SELECT name, room_name, x, y, yaw, description FROM locations WHERE name = ? LIMIT 1;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(handle.get(), sql, -1, &stmt, nullptr) != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return std::nullopt;
  }

  sqlite3_bind_text(stmt, 1, name.c_str(), -1, SQLITE_TRANSIENT);
  std::optional<LocationInfo> out;
  if (sqlite3_step(stmt) == SQLITE_ROW) {
    LocationInfo loc;
    loc.name = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 0));
    loc.room_name = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 1));
    loc.x = sqlite3_column_double(stmt, 2);
    loc.y = sqlite3_column_double(stmt, 3);
    loc.yaw = sqlite3_column_double(stmt, 4);
    const unsigned char * desc = sqlite3_column_text(stmt, 5);
    loc.description = desc ? reinterpret_cast<const char *>(desc) : "";
    out = std::move(loc);
  }
  sqlite3_finalize(stmt);
  return out;
}

std::vector<LocationInfo> WormholeDatabase::getAllLocations() const
{
  std::vector<LocationInfo> locs;
  SqliteHandle handle(db_path_);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return locs;
  }

  const char * sql = "SELECT name, room_name, x, y, yaw, description FROM locations;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(handle.get(), sql, -1, &stmt, nullptr) != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return locs;
  }

  while (sqlite3_step(stmt) == SQLITE_ROW) {
    LocationInfo loc;
    loc.name = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 0));
    loc.room_name = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 1));
    loc.x = sqlite3_column_double(stmt, 2);
    loc.y = sqlite3_column_double(stmt, 3);
    loc.yaw = sqlite3_column_double(stmt, 4);
    const unsigned char * desc = sqlite3_column_text(stmt, 5);
    loc.description = desc ? reinterpret_cast<const char *>(desc) : "";
    locs.push_back(std::move(loc));
  }
  sqlite3_finalize(stmt);
  return locs;
}

std::vector<WormholeEdge> WormholeDatabase::getAllEdges(bool only_open) const
{
  std::vector<WormholeEdge> edges;
  SqliteHandle handle(db_path_);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return edges;
  }

  const char * sql = only_open
    ? "SELECT id, from_map, to_map, entry_x, entry_y, entry_yaw, "
      "target_x, target_y, target_yaw, overlap_radius, is_open FROM wormholes WHERE is_open = 1;"
    : "SELECT id, from_map, to_map, entry_x, entry_y, entry_yaw, "
      "target_x, target_y, target_yaw, overlap_radius, is_open FROM wormholes;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(handle.get(), sql, -1, &stmt, nullptr) != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return edges;
  }

  while (sqlite3_step(stmt) == SQLITE_ROW) {
    WormholeEdge e;
    e.id = sqlite3_column_int(stmt, 0);
    e.from_map = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 1));
    e.to_map = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 2));
    e.entry_x = sqlite3_column_double(stmt, 3);
    e.entry_y = sqlite3_column_double(stmt, 4);
    e.entry_yaw = sqlite3_column_double(stmt, 5);
    e.target_x = sqlite3_column_double(stmt, 6);
    e.target_y = sqlite3_column_double(stmt, 7);
    e.target_yaw = sqlite3_column_double(stmt, 8);
    e.overlap_radius = sqlite3_column_double(stmt, 9);
    e.is_open = sqlite3_column_int(stmt, 10) != 0;
    edges.push_back(std::move(e));
  }
  sqlite3_finalize(stmt);
  return edges;
}

bool WormholeDatabase::resetAllDoorsOpen()
{
  SqliteHandle handle(db_path_, SQLITE_OPEN_READWRITE);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = handle.get() ? sqlite3_errmsg(handle.get()) : "Failed to open DB read-write";
    return false;
  }
  char * err_msg = nullptr;
  const int rc = sqlite3_exec(handle.get(), "UPDATE wormholes SET is_open = 1;", nullptr, nullptr, &err_msg);
  if (rc != SQLITE_OK) {
    last_error_ = err_msg ? err_msg : sqlite3_errmsg(handle.get());
    if (err_msg) {
      sqlite3_free(err_msg);
    }
    return false;
  }
  return true;
}

bool WormholeDatabase::resetDefaultZones()
{
  SqliteHandle handle(db_path_, SQLITE_OPEN_READWRITE);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = handle.get() ? sqlite3_errmsg(handle.get()) : "Failed to open DB read-write";
    return false;
  }
  char * err_msg = nullptr;
  const int rc = sqlite3_exec(
    handle.get(),
    "DELETE FROM zones WHERE name NOT IN ('hall_wet_floor', 'hall_caution_zone');"
    "UPDATE zones SET enabled = 0 WHERE name IN ('hall_wet_floor', 'hall_caution_zone');",
    nullptr, nullptr, &err_msg);
  if (rc != SQLITE_OK) {
    last_error_ = err_msg ? err_msg : sqlite3_errmsg(handle.get());
    if (err_msg) {
      sqlite3_free(err_msg);
    }
    return false;
  }
  return true;
}

bool WormholeDatabase::setWormholeOpen(
  const std::string & from_map,
  const std::string & to_map,
  bool is_open,
  bool bidirectional)
{
  SqliteHandle handle(db_path_, SQLITE_OPEN_READWRITE);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = handle.get() ? sqlite3_errmsg(handle.get()) : "Failed to open DB read-write";
    return false;
  }

  const char * sql = bidirectional
    ? "UPDATE wormholes SET is_open = ? WHERE (from_map = ? AND to_map = ?) OR (from_map = ? AND to_map = ?);"
    : "UPDATE wormholes SET is_open = ? WHERE from_map = ? AND to_map = ?;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(handle.get(), sql, -1, &stmt, nullptr) != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return false;
  }

  sqlite3_bind_int(stmt, 1, is_open ? 1 : 0);
  sqlite3_bind_text(stmt, 2, from_map.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 3, to_map.c_str(), -1, SQLITE_TRANSIENT);
  if (bidirectional) {
    sqlite3_bind_text(stmt, 4, to_map.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(stmt, 5, from_map.c_str(), -1, SQLITE_TRANSIENT);
  }

  const int step_rc = sqlite3_step(stmt);
  const int changes = sqlite3_changes(handle.get());
  sqlite3_finalize(stmt);

  if (step_rc != SQLITE_DONE) {
    last_error_ = sqlite3_errmsg(handle.get());
    return false;
  }
  if (changes == 0) {
    last_error_ = "No matching wormhole edge found between '" + from_map + "' and '" + to_map + "'";
    return false;
  }
  return true;
}

std::pair<std::vector<WormholeEdge>, double> WormholeDatabase::findShortestPath(
  const std::string & from_map,
  const std::string & to_map,
  double start_x,
  double start_y,
  double goal_x,
  double goal_y,
  bool only_open) const
{
  if (from_map == to_map) {
    return {{}, std::hypot(goal_x - start_x, goal_y - start_y)};
  }

  const auto edges = getAllEdges(only_open);
  std::unordered_map<std::string, std::vector<WormholeEdge>> adj;
  for (const auto & e : edges) {
    adj[e.from_map].push_back(e);
  }

  struct State
  {
    double cost;
    std::string room;
    double px;
    double py;
    bool operator>(const State & other) const { return cost > other.cost; }
  };

  std::priority_queue<State, std::vector<State>, std::greater<State>> pq;
  std::unordered_map<std::string, double> best_cost;
  std::unordered_map<std::string, WormholeEdge> parent_edge;

  best_cost[from_map] = 0.0;
  pq.push({0.0, from_map, start_x, start_y});

  constexpr double kDoorPenalty = 0.5;
  double best_goal_total = std::numeric_limits<double>::infinity();

  while (!pq.empty()) {
    const auto cur = pq.top();
    pq.pop();

    if (cur.cost > best_cost[cur.room] + 1e-6) {
      continue;
    }
    if (cur.room == to_map) {
      best_goal_total = cur.cost + std::hypot(goal_x - cur.px, goal_y - cur.py);
      break;
    }

    auto it = adj.find(cur.room);
    if (it == adj.end()) {
      continue;
    }
    for (const auto & e : it->second) {
      const double step_dist = std::hypot(e.entry_x - cur.px, e.entry_y - cur.py) + kDoorPenalty;
      const double next_cost = cur.cost + step_dist;
      auto bit = best_cost.find(e.to_map);
      if (bit == best_cost.end() || next_cost < bit->second) {
        best_cost[e.to_map] = next_cost;
        parent_edge[e.to_map] = e;
        pq.push({next_cost, e.to_map, e.target_x, e.target_y});
      }
    }
  }

  if (!std::isfinite(best_goal_total)) {
    return {{}, std::numeric_limits<double>::infinity()};
  }

  std::vector<WormholeEdge> path;
  std::string cur = to_map;
  while (cur != from_map) {
    const auto & e = parent_edge.at(cur);
    path.push_back(e);
    cur = e.from_map;
  }
  std::reverse(path.begin(), path.end());
  return {path, best_goal_total};
}

std::vector<WormholeEdge> WormholeDatabase::findPath(
  const std::string & from_map,
  const std::string & to_map) const
{
  return findShortestPath(from_map, to_map, 0.0, 0.0, 0.0, 0.0).first;
}

std::vector<ZoneVertex> WormholeDatabase::parsePolygonJson(const std::string & json)
{
  std::vector<ZoneVertex> pts;
  std::vector<double> nums;
  const char * p = json.c_str();
  while (*p) {
    if (std::isdigit(static_cast<unsigned char>(*p)) || *p == '-' || *p == '+') {
      char * end = nullptr;
      const double v = std::strtod(p, &end);
      if (end != p) {
        nums.push_back(v);
        p = end;
        continue;
      }
    }
    ++p;
  }
  for (size_t i = 0; i + 1 < nums.size(); i += 2) {
    pts.push_back({nums[i], nums[i + 1]});
  }
  return pts;
}

std::string WormholeDatabase::serializePolygonJson(const std::vector<ZoneVertex> & poly)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << "[";
  for (size_t i = 0; i < poly.size(); ++i) {
    if (i > 0) oss << ", ";
    oss << "[" << poly[i].x << ", " << poly[i].y << "]";
  }
  oss << "]";
  return oss.str();
}

bool WormholeDatabase::pointInPolygon(double x, double y, const std::vector<ZoneVertex> & poly)
{
  if (poly.size() < 3) return false;
  bool inside = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const double xi = poly[i].x, yi = poly[i].y;
    const double xj = poly[j].x, yj = poly[j].y;
    const bool intersect = ((yi > y) != (yj > y)) &&
      (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi);
    if (intersect) inside = !inside;
  }
  return inside;
}

std::vector<ZoneInfo> WormholeDatabase::getAllZones(bool only_enabled) const
{
  std::vector<ZoneInfo> zones;
  SqliteHandle handle(db_path_);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = handle.get() ? sqlite3_errmsg(handle.get()) : "Failed to open SQLite DB";
    return zones;
  }
  const char * sql = only_enabled
    ? "SELECT name, room_name, zone_type, polygon_json, speed_limit, enabled FROM zones WHERE enabled = 1;"
    : "SELECT name, room_name, zone_type, polygon_json, speed_limit, enabled FROM zones;";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(handle.get(), sql, -1, &stmt, nullptr) != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return zones;
  }
  while (sqlite3_step(stmt) == SQLITE_ROW) {
    ZoneInfo z;
    z.name = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 0));
    z.room_name = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 1));
    z.zone_type = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 2));
    const unsigned char * poly_raw = sqlite3_column_text(stmt, 3);
    z.vertices = parsePolygonJson(poly_raw ? reinterpret_cast<const char *>(poly_raw) : "[]");
    z.speed_limit = sqlite3_column_double(stmt, 4);
    z.enabled = sqlite3_column_int(stmt, 5) != 0;
    zones.push_back(std::move(z));
  }
  sqlite3_finalize(stmt);
  return zones;
}

std::optional<ZoneInfo> WormholeDatabase::getZone(const std::string & name) const
{
  for (const auto & z : getAllZones(false)) {
    if (z.name == name) return z;
  }
  return std::nullopt;
}

bool WormholeDatabase::upsertZone(const ZoneInfo & zone)
{
  SqliteHandle handle(db_path_, SQLITE_OPEN_READWRITE);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = handle.get() ? sqlite3_errmsg(handle.get()) : "Failed to open DB read-write";
    return false;
  }
  const char * sql =
    "INSERT OR REPLACE INTO zones (name, room_name, zone_type, polygon_json, speed_limit, enabled) "
    "VALUES (?, ?, ?, ?, ?, ?);";
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(handle.get(), sql, -1, &stmt, nullptr) != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return false;
  }
  const std::string poly_json = serializePolygonJson(zone.vertices);
  sqlite3_bind_text(stmt, 1, zone.name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 2, zone.room_name.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 3, zone.zone_type.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_text(stmt, 4, poly_json.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_double(stmt, 5, zone.speed_limit);
  sqlite3_bind_int(stmt, 6, zone.enabled ? 1 : 0);
  const int rc = sqlite3_step(stmt);
  sqlite3_finalize(stmt);
  if (rc != SQLITE_DONE) {
    last_error_ = sqlite3_errmsg(handle.get());
    return false;
  }
  return true;
}

bool WormholeDatabase::setZoneEnabled(const std::string & name, bool enabled)
{
  SqliteHandle handle(db_path_, SQLITE_OPEN_READWRITE);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = handle.get() ? sqlite3_errmsg(handle.get()) : "Failed to open DB read-write";
    return false;
  }
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(handle.get(), "UPDATE zones SET enabled = ? WHERE name = ?;", -1, &stmt, nullptr) != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return false;
  }
  sqlite3_bind_int(stmt, 1, enabled ? 1 : 0);
  sqlite3_bind_text(stmt, 2, name.c_str(), -1, SQLITE_TRANSIENT);
  const int rc = sqlite3_step(stmt);
  const int changes = sqlite3_changes(handle.get());
  sqlite3_finalize(stmt);
  if (rc != SQLITE_DONE) {
    last_error_ = sqlite3_errmsg(handle.get());
    return false;
  }
  if (changes == 0) {
    last_error_ = "No zone named '" + name + "' found";
    return false;
  }
  return true;
}

bool WormholeDatabase::removeZone(const std::string & name)
{
  SqliteHandle handle(db_path_, SQLITE_OPEN_READWRITE);
  if (handle.rc() != SQLITE_OK) {
    last_error_ = handle.get() ? sqlite3_errmsg(handle.get()) : "Failed to open DB read-write";
    return false;
  }
  sqlite3_stmt * stmt = nullptr;
  if (sqlite3_prepare_v2(handle.get(), "DELETE FROM zones WHERE name = ?;", -1, &stmt, nullptr) != SQLITE_OK) {
    last_error_ = sqlite3_errmsg(handle.get());
    return false;
  }
  sqlite3_bind_text(stmt, 1, name.c_str(), -1, SQLITE_TRANSIENT);
  const int rc = sqlite3_step(stmt);
  const int changes = sqlite3_changes(handle.get());
  sqlite3_finalize(stmt);
  if (rc != SQLITE_DONE) {
    last_error_ = sqlite3_errmsg(handle.get());
    return false;
  }
  if (changes == 0) {
    last_error_ = "No zone named '" + name + "' found";
    return false;
  }
  return true;
}

}  // namespace mobile_robot_multimap
