"""
================================================================================
RViz MarkerArray & Nav2 Door Costmap Barrier PointCloud2 Builders
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
================================================================================
"""

import math
import struct
from typing import Dict, List, Optional

from geometry_msgs.msg import Point
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker, MarkerArray

from mobile_robot_multimap.wormhole_db import LocationInfo, RoomInfo, WormholeDatabase, WormholeEdge, ZoneInfo


def build_closed_doors_cloud(edges: List[WormholeEdge], stamp) -> PointCloud2:
    buf = bytearray()
    count = 0
    for e in edges:
        if e.from_map > e.to_map or e.is_open:
            continue
        ux, uy = math.cos(e.entry_yaw), math.sin(e.entry_yaw)
        tx, ty = -uy, ux
        s = -0.90
        while s <= 0.901:
            for w in (-0.06, 0.0, 0.06):
                buf.extend(
                    struct.pack(
                        "<fff",
                        e.entry_x + s * tx + w * ux,
                        e.entry_y + s * ty + w * uy,
                        0.15,
                    )
                )
                count += 1
            s += 0.06

    cloud = PointCloud2()
    cloud.header.frame_id = "map"
    cloud.header.stamp = stamp
    cloud.height = 1
    cloud.width = count
    cloud.is_bigendian = False
    cloud.is_dense = True
    cloud.point_step = 12
    cloud.row_step = 12 * count
    cloud.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    cloud.data = bytes(buf)
    return cloud


def build_zones_cloud(current_map: str, zones: List[ZoneInfo], stamp) -> PointCloud2:
    buf = bytearray()
    count = 0
    for z in zones:
        if not z.enabled or z.zone_type != "NO_GO" or z.room_name != current_map or len(z.vertices) < 3:
            continue
        xs = [p[0] for p in z.vertices]
        ys = [p[1] for p in z.vertices]
        xmin, xmax = min(xs), max(xs)
        ymin, ymax = min(ys), max(ys)
        # Perimeter + interior grid at 0.12 m spacing
        n_v = len(z.vertices)
        for i in range(n_v):
            x0, y0 = z.vertices[i]
            x1, y1 = z.vertices[(i + 1) % n_v]
            seg_len = math.hypot(x1 - x0, y1 - y0)
            steps = max(1, int(seg_len / 0.10))
            for k in range(steps + 1):
                t = k / float(steps)
                buf.extend(struct.pack("<fff", x0 + t * (x1 - x0), y0 + t * (y1 - y0), 0.15))
                count += 1
        y = ymin
        while y <= ymax + 1e-6:
            x = xmin
            while x <= xmax + 1e-6:
                if WormholeDatabase.point_in_polygon(x, y, z.vertices):
                    buf.extend(struct.pack("<fff", x, y, 0.15))
                    count += 1
                x += 0.15
            y += 0.15

    cloud = PointCloud2()
    cloud.header.frame_id = "map"
    cloud.header.stamp = stamp
    cloud.height = 1
    cloud.width = count
    cloud.is_bigendian = False
    cloud.is_dense = True
    cloud.point_step = 12
    cloud.row_step = 12 * count
    cloud.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    cloud.data = bytes(buf)
    return cloud


def build_wormhole_markers(
    current_map: str,
    rooms: List[RoomInfo],
    edges: List[WormholeEdge],
    dock_loc: Optional[LocationInfo],
    door_angles: Dict[str, float],
    stamp,
    clear_legacy: bool,
    zones: Optional[List[ZoneInfo]] = None,
) -> MarkerArray:
    arr = MarkerArray()
    if clear_legacy:
        del_m = Marker()
        del_m.header.frame_id = "map"
        del_m.header.stamp = stamp
        del_m.action = Marker.DELETEALL
        arr.markers.append(del_m)

    mid = 0
    for r in rooms:
        if r.name == current_map:
            lbl = Marker()
            lbl.header.frame_id = "map"
            lbl.header.stamp = stamp
            lbl.ns = "room_name"
            lbl.id = mid
            mid += 1
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = r.spawn_x
            lbl.pose.position.y = r.spawn_y
            lbl.pose.position.z = 1.40
            lbl.scale.z = 0.55
            lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = 0.05, 0.25, 0.88, 1.0
            lbl.text = r.label
            arr.markers.append(lbl)
            break

    if dock_loc:
        dx, dy = dock_loc.x, dock_loc.y

        def _add_box(px, py, pz, sx, sy, sz, r, g, b, a):
            nonlocal mid
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = stamp
            m.ns = "charging_dock"
            m.id = mid
            mid += 1
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = float(px)
            m.pose.position.y = float(py)
            m.pose.position.z = float(pz)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
            m.color.r, m.color.g, m.color.b, m.color.a = float(r), float(g), float(b), float(a)
            arr.markers.append(m)

        # Dark graphite beveled dock apron + neon emerald border + alignment lane + tower
        _add_box(dx + 0.06, dy, 0.008, 1.04, 0.76, 0.016, 0.11, 0.13, 0.16, 0.92)
        _add_box(dx - 0.44, dy, 0.020, 0.035, 0.76, 0.010, 0.06, 0.94, 0.44, 0.98)
        _add_box(dx + 0.06, dy + 0.365, 0.020, 1.04, 0.035, 0.010, 0.06, 0.94, 0.44, 0.98)
        _add_box(dx + 0.06, dy - 0.365, 0.020, 1.04, 0.035, 0.010, 0.06, 0.94, 0.44, 0.98)
        _add_box(dx + 0.02, dy, 0.022, 0.70, 0.09, 0.008, 0.16, 1.00, 0.52, 0.98)
        _add_box(dx + 0.58, dy, 0.18, 0.16, 0.58, 0.36, 0.15, 0.17, 0.22, 0.95)
        _add_box(dx + 0.49, dy, 0.33, 0.03, 0.46, 0.055, 0.12, 1.00, 0.48, 1.0)

        dock_lbl = Marker()
        dock_lbl.header.frame_id = "map"
        dock_lbl.header.stamp = stamp
        dock_lbl.ns = "charging_dock"
        dock_lbl.id = mid
        mid += 1
        dock_lbl.type = Marker.TEXT_VIEW_FACING
        dock_lbl.action = Marker.ADD
        dock_lbl.pose.position.x = float(dx + 0.20)
        dock_lbl.pose.position.y = float(dy)
        dock_lbl.pose.position.z = 0.62
        dock_lbl.scale.z = 0.24
        dock_lbl.color.r, dock_lbl.color.g, dock_lbl.color.b, dock_lbl.color.a = 0.10, 0.98, 0.48, 1.0
        dock_lbl.text = "CHARGING DOCK"
        arr.markers.append(dock_lbl)

    for e in edges:
        if e.from_map > e.to_map:
            continue
        key = f"{e.from_map}|{e.to_map}"
        target_prog = 0.0 if e.is_open else 1.0
        prog = door_angles.get(key, target_prog)
        diff = target_prog - prog
        if abs(diff) <= 0.16:
            prog = target_prog
        else:
            prog += 0.16 if diff > 0.0 else -0.16
        door_angles[key] = prog

        door_id = mid
        mid += 1
        barrier = Marker()
        barrier.header.frame_id = "map"
        barrier.header.stamp = stamp
        barrier.ns = "closed_doors"
        barrier.id = door_id

        if e.is_open and prog <= 0.02:
            barrier.action = Marker.DELETE
            arr.markers.append(barrier)
            continue

        wall_yaw = e.entry_yaw + math.pi * 0.5
        tx, ty = math.cos(wall_yaw), math.sin(wall_yaw)
        full_w = 1.76
        cur_w = max(0.10, full_w * prog)
        offset_from_jamb = 0.5 * cur_w - 0.5 * full_w

        barrier.type = Marker.CUBE
        barrier.action = Marker.ADD
        barrier.pose.position.x = e.entry_x + offset_from_jamb * tx
        barrier.pose.position.y = e.entry_y + offset_from_jamb * ty
        barrier.pose.position.z = 0.52
        barrier.pose.orientation.z = math.sin(wall_yaw * 0.5)
        barrier.pose.orientation.w = math.cos(wall_yaw * 0.5)
        barrier.scale.x, barrier.scale.y, barrier.scale.z = cur_w, 0.12, 1.04
        barrier.color.r, barrier.color.g, barrier.color.b = 0.95, 0.12, 0.12
        barrier.color.a = float(0.35 + 0.55 * prog)
        arr.markers.append(barrier)

    zone_mid = 0
    if zones:
        for z in zones:
            if not z.enabled or z.room_name != current_map or len(z.vertices) < 3:
                continue
            poly = Marker()
            poly.header.frame_id = "map"
            poly.header.stamp = stamp
            poly.ns = "zones"
            poly.id = zone_mid
            zone_mid += 1
            poly.type = Marker.LINE_STRIP
            poly.action = Marker.ADD
            poly.scale.x = 0.08
            is_nogo = (z.zone_type == "NO_GO")
            poly.color.r = 0.98
            poly.color.g = 0.16 if is_nogo else 0.72
            poly.color.b = 0.10 if is_nogo else 0.05
            poly.color.a = 0.95
            for vx, vy in z.vertices + [z.vertices[0]]:
                pt = Point()
                pt.x, pt.y, pt.z = float(vx), float(vy), 0.05
                poly.points.append(pt)
            arr.markers.append(poly)

            lbl = Marker()
            lbl.header.frame_id = "map"
            lbl.header.stamp = stamp
            lbl.ns = "zones"
            lbl.id = zone_mid
            zone_mid += 1
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = sum(v[0] for v in z.vertices) / len(z.vertices)
            lbl.pose.position.y = sum(v[1] for v in z.vertices) / len(z.vertices)
            lbl.pose.position.z = 0.45
            lbl.scale.z = 0.22
            lbl.color.r, lbl.color.g, lbl.color.b, lbl.color.a = poly.color.r, poly.color.g, poly.color.b, 1.0
            lbl.text = f"NO-GO: {z.name}" if is_nogo else f"SLOW ({z.speed_limit:.2f}m/s): {z.name}"
            arr.markers.append(lbl)

    prev_z_cnt = door_angles.get("__prev_zone_markers__", 0)
    for stale_id in range(zone_mid, int(prev_z_cnt)):
        del_z = Marker()
        del_z.header.frame_id = "map"
        del_z.header.stamp = stamp
        del_z.ns = "zones"
        del_z.id = stale_id
        del_z.action = Marker.DELETE
        arr.markers.append(del_z)
    door_angles["__prev_zone_markers__"] = zone_mid

    return arr
