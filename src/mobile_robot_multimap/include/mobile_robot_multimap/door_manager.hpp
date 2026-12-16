/*
 * ================================================================================
 * Milestone 7 — C++ DoorManager Header
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Dynamic door control (/set_wormhole_state, /probe_door), RViz interactive
 * toggle cubes, /closed_doors_cloud barriers, and LiDAR auto-door detection.
 * ================================================================================
 */

#pragma once

#include <chrono>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "interactive_markers/interactive_marker_server.hpp"
#include "mobile_robot_msgs/srv/probe_door.hpp"
#include "mobile_robot_msgs/srv/set_wormhole_state.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "visualization_msgs/msg/interactive_marker.hpp"
#include "visualization_msgs/msg/interactive_marker_feedback.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "mobile_robot_multimap/navigator_types.hpp"

namespace mobile_robot_multimap
{

struct DoorApproachWatch
{
  bool blocked_timer_active{false};
  std::chrono::steady_clock::time_point blocked_since;
};

/**
 * @brief Dynamic doors (/set_wormhole_state, /probe_door),
 *        RViz interactive doorway toggle cubes, /closed_doors_cloud barriers,
 *        wait-at-closed-door logic, and LiDAR auto-door detect & self-healing reopen.
 */
class DoorManager
{
public:
  DoorManager(const NavigatorContext & ctx, bool auto_door_detect);

  void setAutoDoorDetect(bool enabled) { auto_door_detect_ = enabled; }
  bool autoDoorDetect() const { return auto_door_detect_; }

  bool isEdgeStillOpen(const std::string & from_map, const std::string & to_map) const;

  void publishClosedDoorsCloud();
  void syncInteractiveDoorMarkers();
  void appendDoorMarkers(
    visualization_msgs::msg::MarkerArray & arr,
    const std::vector<WormholeEdge> & edges,
    const rclcpp::Time & stamp,
    int & mid,
    std::string & marker_sig,
    bool & door_animating);

  bool probeDoorWithScan(
    const WormholeEdge & edge,
    double & min_clearance,
    int & hit_count) const;
  bool isDoorwayVisiblyClearWithScan(const WormholeEdge & edge) const;

  bool waitAtClosedDoorUntilOpenOrPreempted(
    const std::string & target_map,
    const geometry_msgs::msg::PoseStamped & target_pose,
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    std::string & error_msg);

  bool checkBlockedDuringApproach(
    const WormholeEdge & edge,
    double trigger_radius,
    double dist_to_entry,
    DoorApproachWatch & watch,
    const NavStatusCb & status_cb);

  bool checkBlockedAfterFailure(
    const WormholeEdge & edge,
    double dist_to_entry);

  void checkAutoReopen(double rx, double ry);

private:
  void markAutoClosed(const WormholeEdge & edge);

  void handleSetWormholeState(
    const std::shared_ptr<mobile_robot_msgs::srv::SetWormholeState::Request> req,
    std::shared_ptr<mobile_robot_msgs::srv::SetWormholeState::Response> res);
  void handleProbeDoor(
    const std::shared_ptr<mobile_robot_msgs::srv::ProbeDoor::Request> req,
    std::shared_ptr<mobile_robot_msgs::srv::ProbeDoor::Response> res);
  void onInteractiveDoorFeedback(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & fb);

  NavigatorContext ctx_;
  bool auto_door_detect_{true};

  std::set<std::string> auto_closed_edges_;
  std::map<std::string, std::chrono::steady_clock::time_point> auto_clear_since_;
  std::map<std::string, double> door_angles_;

  rclcpp::Service<mobile_robot_msgs::srv::SetWormholeState>::SharedPtr set_wormhole_srv_;
  rclcpp::Service<mobile_robot_msgs::srv::ProbeDoor>::SharedPtr probe_door_srv_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr closed_doors_pub_;
  std::shared_ptr<interactive_markers::InteractiveMarkerServer> interactive_server_;
};

}  // namespace mobile_robot_multimap
