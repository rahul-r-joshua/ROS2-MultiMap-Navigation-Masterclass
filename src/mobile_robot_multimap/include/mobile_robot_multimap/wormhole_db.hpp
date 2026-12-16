/*
 * =============================================================================
 * Workshop 4 C++ WormholeDatabase & Distance-Weighted Dijkstra Header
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

#ifndef MOBILE_ROBOT_MULTIMAP__WORMHOLE_DB_HPP_
#define MOBILE_ROBOT_MULTIMAP__WORMHOLE_DB_HPP_

#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace mobile_robot_multimap
{

struct RoomInfo
{
  std::string name;
  std::string label;
  std::string map_yaml;
  double spawn_x{0.0};
  double spawn_y{0.0};
  double xmin{-12.0};
  double xmax{12.0};
  double ymin{-9.0};
  double ymax{9.0};
};

struct WormholeEdge
{
  int id{0};
  std::string from_map;
  std::string to_map;
  double entry_x{0.0};
  double entry_y{0.0};
  double entry_yaw{0.0};
  double target_x{0.0};
  double target_y{0.0};
  double target_yaw{0.0};
  double overlap_radius{0.65};
  bool is_open{true};
};

struct LocationInfo
{
  std::string name;
  std::string room_name;
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  std::string description;
};

struct ZoneVertex
{
  double x{0.0};
  double y{0.0};
};

struct ZoneInfo
{
  std::string name;
  std::string room_name;
  std::string zone_type;
  std::vector<ZoneVertex> vertices;
  double speed_limit{0.18};
  bool enabled{true};
};

class WormholeDatabase
{
public:
  explicit WormholeDatabase(const std::string & db_path);

  bool isOpen() const { return !db_path_.empty() && open_ok_; }
  const std::string & lastError() const { return last_error_; }

  bool roomExists(const std::string & room_name) const;
  std::optional<std::string> getRoomMapYaml(const std::string & room_name) const;
  std::optional<RoomInfo> getRoomInfo(const std::string & room_name) const;
  std::vector<RoomInfo> getAllRooms() const;
  std::optional<std::string> findRoomAtPoint(double x, double y) const;

  std::optional<LocationInfo> getLocation(const std::string & name) const;
  std::vector<LocationInfo> getAllLocations() const;

  std::vector<WormholeEdge> getAllEdges(bool only_open = false) const;
  bool resetAllDoorsOpen();
  bool resetDefaultZones();
  bool setWormholeOpen(
    const std::string & from_map,
    const std::string & to_map,
    bool is_open,
    bool bidirectional);

  // Distance-weighted Dijkstra shortest path across open wormholes
  std::pair<std::vector<WormholeEdge>, double> findShortestPath(
    const std::string & from_map,
    const std::string & to_map,
    double start_x,
    double start_y,
    double goal_x,
    double goal_y,
    bool only_open = true) const;

  std::vector<WormholeEdge> findPath(
    const std::string & from_map,
    const std::string & to_map) const;

  std::vector<ZoneInfo> getAllZones(bool only_enabled = false) const;
  std::optional<ZoneInfo> getZone(const std::string & name) const;
  bool upsertZone(const ZoneInfo & zone);
  bool setZoneEnabled(const std::string & name, bool enabled);
  bool removeZone(const std::string & name);
  static bool pointInPolygon(double x, double y, const std::vector<ZoneVertex> & poly);
  static std::vector<ZoneVertex> parsePolygonJson(const std::string & json);
  static std::string serializePolygonJson(const std::vector<ZoneVertex> & poly);

private:
  std::string db_path_;
  bool open_ok_{false};
  mutable std::string last_error_;
};

}  // namespace mobile_robot_multimap

#endif  // MOBILE_ROBOT_MULTIMAP__WORMHOLE_DB_HPP_
