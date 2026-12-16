/*
 * ================================================================================
 * Milestone 8 — C++ ZoneManager Header
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Per-room NO_GO keep-out & SLOW_ZONE speed polygons via /set_zone,
 * /zone_obstacles_cloud PointCloud2, RViz overlays, and live speed throttle.
 * ================================================================================
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include "mobile_robot_msgs/srv/set_zone.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "mobile_robot_multimap/navigator_types.hpp"

namespace mobile_robot_multimap
{

/**
 * @brief Semantic keep-out (NO_GO) & speed (SLOW_ZONE)
 *        polygons via /set_zone, /zone_obstacles_cloud, RViz zone overlays,
 *        and live dynamic speed throttling.
 */
class ZoneManager
{
public:
  explicit ZoneManager(const NavigatorContext & ctx);

  void publishZonesCloud();
  void appendZoneMarkers(
    visualization_msgs::msg::MarkerArray & arr,
    const std::vector<ZoneInfo> & zones,
    const std::string & current_map,
    const rclcpp::Time & stamp,
    std::string & marker_sig);
  void updateZoneSpeedThrottle(double rx, double ry);

private:
  void handleSetZone(
    const std::shared_ptr<mobile_robot_msgs::srv::SetZone::Request> req,
    std::shared_ptr<mobile_robot_msgs::srv::SetZone::Response> res);

  NavigatorContext ctx_;
  std::string active_slow_zone_;
  int prev_zone_marker_count_{0};

  rclcpp::Service<mobile_robot_msgs::srv::SetZone>::SharedPtr set_zone_srv_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr zones_cloud_pub_;
};

}  // namespace mobile_robot_multimap
