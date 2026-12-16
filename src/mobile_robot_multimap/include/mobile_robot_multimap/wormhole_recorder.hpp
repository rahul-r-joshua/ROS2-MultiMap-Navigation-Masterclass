/*
 * =============================================================================
 * Workshop 4 C++ Interactive Wormhole, Location & Zone Recorder CLI Header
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

#ifndef MOBILE_ROBOT_MULTIMAP__WORMHOLE_RECORDER_HPP_
#define MOBILE_ROBOT_MULTIMAP__WORMHOLE_RECORDER_HPP_

#include <string>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "mobile_robot_msgs/srv/probe_door.hpp"
#include "mobile_robot_msgs/srv/set_wormhole_state.hpp"
#include "mobile_robot_msgs/srv/set_zone.hpp"
#include "mobile_robot_multimap/wormhole_db.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mobile_robot_multimap
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool valid{false};
};

class WormholeRecorderApp
{
public:
  static std::string defaultDbPath();
  static Pose2D captureLivePose(bool use_clicked_point);
  static std::vector<ZoneVertex> captureClickedPolygon(int point_count);
  static int cmdList(const std::string & db_path);
  static int cmdAddRoom(
    const std::string & db_path,
    const std::string & name,
    const std::string & map_yaml,
    const std::string & label,
    double spawn_x,
    double spawn_y);
  static int cmdRecordWormhole(
    const std::string & db_path,
    const std::string & from_map,
    const std::string & to_map,
    bool use_click,
    bool has_explicit_coords,
    double x,
    double y,
    double yaw,
    bool bidirectional);
  static int cmdRecordLocation(
    const std::string & db_path,
    const std::string & name,
    const std::string & room_name,
    const std::string & desc,
    bool use_click,
    bool has_explicit_coords,
    double x,
    double y,
    double yaw);
  static int cmdSetDoor(
    const std::string & from_map,
    const std::string & to_map,
    bool is_open);
  static int cmdRemoveRoom(const std::string & db_path, const std::string & name);
  static int cmdRemoveLocation(const std::string & db_path, const std::string & name);
  static int cmdRemoveWormhole(
    const std::string & db_path,
    const std::string & from_map,
    const std::string & to_map);
  static int cmdProbeDoor(
    const std::string & from_map,
    const std::string & to_map);
  static int cmdSetZone(
    const std::string & db_path,
    const std::string & name,
    bool enabled);
  static int cmdAddZone(
    const std::string & db_path,
    const ZoneInfo & zone);
  static int cmdRemoveZone(
    const std::string & db_path,
    const std::string & name);
};

}  // namespace mobile_robot_multimap

#endif  // MOBILE_ROBOT_MULTIMAP__WORMHOLE_RECORDER_HPP_
