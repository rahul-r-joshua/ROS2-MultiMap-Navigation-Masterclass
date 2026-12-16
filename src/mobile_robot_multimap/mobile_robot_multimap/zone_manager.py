"""
================================================================================
Milestone 8 — Python ZoneManager Module
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Per-room NO_GO keep-out & SLOW_ZONE speed polygons via /set_zone,
/zone_obstacles_cloud publishing, and dynamic SLOW_ZONE throttling.
================================================================================
"""

import threading

from sensor_msgs.msg import PointCloud2

from mobile_robot_msgs.srv import SetZone

from mobile_robot_multimap.rviz_markers import build_zones_cloud
from mobile_robot_multimap.wormhole_db import WormholeDatabase, ZoneInfo


class ZoneManager:
    """Manages /set_zone, /zone_obstacles_cloud, and live SLOW_ZONE speed throttling."""

    def __init__(self, host):
        self.host = host
        self.active_slow_zone = ""
        self.set_zone_srv = host.create_service(
            SetZone, "/set_zone", self.handle_set_zone, callback_group=host.cb_group
        )
        self.zones_cloud_pub = host.create_publisher(PointCloud2, "/zone_obstacles_cloud", 10)

    def publish_zones_cloud(self) -> None:
        with self.host._db_lock:
            zones = list(self.host.cached_zones)
        cloud = build_zones_cloud(self.host.current_map, zones, self.host.get_clock().now().to_msg())
        self.zones_cloud_pub.publish(cloud)

    def update_zone_speed_throttle(self, rx: float, ry: float) -> None:
        with self.host._db_lock:
            zones = list(self.host.cached_zones)
        matched_name = ""
        matched_limit = self.host.user_max_speed
        for z in zones:
            if not z.enabled or z.zone_type != "SLOW_ZONE" or z.room_name != self.host.current_map:
                continue
            if WormholeDatabase.point_in_polygon(rx, ry, z.vertices):
                if not matched_name or z.speed_limit < matched_limit:
                    matched_name = z.name
                    matched_limit = min(self.host.user_max_speed, z.speed_limit)
        if matched_name:
            if self.active_slow_zone != matched_name or abs(self.host.max_speed - matched_limit) > 0.01:
                self.active_slow_zone = matched_name
                self.host.get_logger().info(
                    f"[SLOW_ZONE] Entered '{matched_name}' -> throttling max_speed to {matched_limit:.2f} m/s"
                )
                threading.Thread(
                    target=self.host._apply_max_speed, args=(matched_limit, False, False), daemon=True
                ).start()
        elif self.active_slow_zone:
            self.host.get_logger().info(
                f"[SLOW_ZONE] Exited '{self.active_slow_zone}' -> restoring max_speed to {self.host.user_max_speed:.2f} m/s"
            )
            self.active_slow_zone = ""
            threading.Thread(
                target=self.host._apply_max_speed, args=(self.host.user_max_speed, False, False), daemon=True
            ).start()

    def handle_set_zone(self, req, res):
        if not req.name:
            res.success = False
            res.message = "Zone name cannot be empty."
            return res

        should_clear = False
        with self.host._db_lock:
            if req.remove:
                ok, msg = self.host.db.remove_zone(req.name)
                should_clear = ok
            elif not req.vertices:
                ok, msg = self.host.db.set_zone_enabled(req.name, bool(req.enabled))
                should_clear = ok and (not req.enabled)
            else:
                zt = req.zone_type.strip().upper()
                if zt not in ("NO_GO", "SLOW_ZONE"):
                    res.success = False
                    res.message = "zone_type must be 'NO_GO' or 'SLOW_ZONE'."
                    return res
                if len(req.vertices) < 3:
                    res.success = False
                    res.message = "Polygon zone requires at least 3 vertices."
                    return res
                zone = ZoneInfo(
                    name=req.name,
                    room_name=req.room_name or self.host.current_map,
                    zone_type=zt,
                    vertices=[(float(v.x), float(v.y)) for v in req.vertices],
                    speed_limit=max(0.05, min(1.0, float(req.speed_limit))) if req.speed_limit > 0.05 else 0.18,
                    enabled=bool(req.enabled),
                )
                ok, msg = self.host.db.upsert_zone(zone)
                should_clear = ok and (not zone.enabled)
            if ok:
                self.host.cached_zones = self.host.db.get_all_zones(only_enabled=False)

        res.success = ok
        res.message = msg
        if ok:
            self.publish_zones_cloud()
            self.host._publish_current_map_and_markers()
            pose = self.host._get_robot_pose()
            if pose is not None:
                self.update_zone_speed_throttle(pose[0], pose[1])
            if should_clear:
                threading.Thread(target=self.host._clear_costmaps, daemon=True).start()
            self.host.get_logger().info(f"[Semantic Zones] {msg}")
        else:
            self.host.get_logger().warn(f"[Semantic Zones] {msg}")
        return res
