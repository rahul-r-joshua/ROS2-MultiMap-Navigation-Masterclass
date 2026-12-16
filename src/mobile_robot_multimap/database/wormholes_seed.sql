-- =============================================================================
-- Workshop 4 Seed Data: 8 Rooms, 18 Directed Wormholes, 13 Locations & 2 Zones
-- -----------------------------------------------------------------------------
-- Author & Maintainer: Rahul Ramasamy
-- GitHub: https://github.com/rahul-r-joshua
-- Portfolio: https://rahul-r-joshua.github.io/portfolio/
-- LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
-- Email: rahul.r.joshua123@gmail.com
--
-- Workshop Edition for ROS 2 Mobile Robotics Workshop.
-- =============================================================================

DELETE FROM zones;
DELETE FROM locations;
DELETE FROM wormholes;
DELETE FROM rooms;
INSERT INTO rooms (name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax) VALUES ('hall', 'Grand Living Hall', 'hall_map.yaml', 0.0000, 0.0000, -6.0000, 6.0000, -4.0000, 4.0000);
INSERT INTO rooms (name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax) VALUES ('bedroom_1', 'Master Bedroom 1', 'bedroom_1_map.yaml', -7.0000, 6.5000, -12.0000, -2.0000, 4.0000, 9.0000);
INSERT INTO rooms (name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax) VALUES ('bathroom', 'Central Bathroom', 'bathroom_map.yaml', 0.0000, 6.5000, -2.0000, 2.0000, 4.0000, 9.0000);
INSERT INTO rooms (name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax) VALUES ('bedroom_2', 'Guest Bedroom 2', 'bedroom_2_map.yaml', 7.0000, 6.5000, 2.0000, 12.0000, 4.0000, 9.0000);
INSERT INTO rooms (name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax) VALUES ('study', 'Home Study / Office', 'study_map.yaml', -9.0000, 0.0000, -12.0000, -6.0000, -4.0000, 4.0000);
INSERT INTO rooms (name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax) VALUES ('bedroom_3', 'Kids Bedroom 3', 'bedroom_3_map.yaml', -7.0000, -6.5000, -12.0000, -2.0000, -9.0000, -4.0000);
INSERT INTO rooms (name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax) VALUES ('dining_room', 'Dining Room', 'dining_room_map.yaml', 2.0000, -6.5000, -2.0000, 6.0000, -9.0000, -4.0000);
INSERT INTO rooms (name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax) VALUES ('kitchen', 'Kitchen', 'kitchen_map.yaml', 9.0000, -2.5000, 6.0000, 12.0000, -9.0000, 4.0000);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('hall', 'bedroom_1', -4.0000, 4.0000, 1.5708, -4.0000, 4.0000, 1.5708, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('bedroom_1', 'hall', -4.0000, 4.0000, -1.5708, -4.0000, 4.0000, -1.5708, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('hall', 'bathroom', 0.0000, 4.0000, 1.5708, 0.0000, 4.0000, 1.5708, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('bathroom', 'hall', 0.0000, 4.0000, -1.5708, 0.0000, 4.0000, -1.5708, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('hall', 'bedroom_2', 4.0000, 4.0000, 1.5708, 4.0000, 4.0000, 1.5708, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('bedroom_2', 'hall', 4.0000, 4.0000, -1.5708, 4.0000, 4.0000, -1.5708, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('hall', 'study', -6.0000, 0.0000, 3.1416, -6.0000, 0.0000, 3.1416, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('study', 'hall', -6.0000, 0.0000, -0.0000, -6.0000, 0.0000, -0.0000, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('hall', 'bedroom_3', -4.0000, -4.0000, -1.5708, -4.0000, -4.0000, -1.5708, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('bedroom_3', 'hall', -4.0000, -4.0000, 1.5708, -4.0000, -4.0000, 1.5708, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('hall', 'dining_room', 2.0000, -4.0000, -1.5708, 2.0000, -4.0000, -1.5708, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('dining_room', 'hall', 2.0000, -4.0000, 1.5708, 2.0000, -4.0000, 1.5708, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('hall', 'kitchen', 6.0000, 0.0000, 0.0000, 6.0000, 0.0000, 0.0000, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('kitchen', 'hall', 6.0000, 0.0000, -3.1416, 6.0000, 0.0000, -3.1416, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('bedroom_3', 'dining_room', -2.0000, -6.5000, 0.0000, -2.0000, -6.5000, 0.0000, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('dining_room', 'bedroom_3', -2.0000, -6.5000, -3.1416, -2.0000, -6.5000, -3.1416, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('dining_room', 'kitchen', 6.0000, -6.5000, 0.0000, 6.0000, -6.5000, 0.0000, 0.5500, 1);
INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) VALUES ('kitchen', 'dining_room', 6.0000, -6.5000, -3.1416, 6.0000, -6.5000, -3.1416, 0.5500, 1);
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('charging_dock', 'hall', 5.2500, -1.2000, 0.0000, 'Auto-charging dock station in Grand Hall');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('hall_center', 'hall', 0.0000, 0.0000, 0.0000, 'Center of Grand Living Hall');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('sofa', 'hall', -0.6000, 0.5000, 3.1416, 'In front of Living Room Sofa & Coffee Table');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('tv_area', 'hall', 3.8000, 2.0000, 0.0000, 'In front of Living Room TV Console');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('master_bed', 'bedroom_1', -7.0000, 6.5000, 3.1416, 'Master Bedroom 1 center beside King Bed');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('guest_bed', 'bedroom_2', 7.0000, 6.5000, 0.0000, 'Guest Bedroom 2 center');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('kids_bed', 'bedroom_3', -7.0000, -6.5000, 3.1416, 'Kids Bedroom 3 center');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('bathroom', 'bathroom', 0.0000, 6.0000, 1.5708, 'Central Bathroom');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('study_desk', 'study', -9.0000, 1.4000, 3.1416, 'In front of Home Study Desk');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('home_gym', 'study', -8.5000, -2.0000, 3.1416, 'Home Gym / Fitness area in Study');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('dining_table', 'dining_room', 2.0000, -5.5000, -1.5708, 'Dining Room table area');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('kitchen_counter', 'kitchen', 8.5000, -1.5000, 0.0000, 'Main Kitchen counter');
INSERT INTO locations (name, room_name, x, y, yaw, description) VALUES ('fridge', 'kitchen', 9.2000, 2.5000, 0.0000, 'Kitchen Refrigerator');
INSERT INTO zones (name, room_name, zone_type, polygon_json, speed_limit, enabled) VALUES ('hall_wet_floor', 'hall', 'NO_GO', '[[1.2, -2.8], [2.8, -2.8], [2.8, -1.6], [1.2, -1.6]]', 0.0, 0);
INSERT INTO zones (name, room_name, zone_type, polygon_json, speed_limit, enabled) VALUES ('hall_caution_zone', 'hall', 'SLOW_ZONE', '[[-2.8, -2.5], [0.8, -2.5], [0.8, -0.8], [-2.8, -0.8]]', 0.18, 0);
