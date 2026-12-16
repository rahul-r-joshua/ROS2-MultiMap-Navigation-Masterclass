-- =============================================================================
-- Workshop 4 SQLite Schema: Rooms, Wormholes, Locations & Semantic Zones
-- -----------------------------------------------------------------------------
-- Author & Maintainer: Rahul Ramasamy
-- GitHub: https://github.com/rahul-r-joshua
-- Portfolio: https://rahul-r-joshua.github.io/portfolio/
-- LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
-- Email: rahul.r.joshua123@gmail.com
--
-- Workshop Edition for ROS 2 Mobile Robotics Workshop.
-- =============================================================================

CREATE TABLE IF NOT EXISTS rooms (
    name TEXT PRIMARY KEY,
    label TEXT NOT NULL,
    map_yaml TEXT NOT NULL,
    spawn_x REAL NOT NULL,
    spawn_y REAL NOT NULL,
    xmin REAL NOT NULL DEFAULT -12.0,
    xmax REAL NOT NULL DEFAULT 12.0,
    ymin REAL NOT NULL DEFAULT -9.0,
    ymax REAL NOT NULL DEFAULT 9.0
);

CREATE TABLE IF NOT EXISTS wormholes (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    from_map TEXT NOT NULL,
    to_map TEXT NOT NULL,
    entry_x REAL NOT NULL,
    entry_y REAL NOT NULL,
    entry_yaw REAL NOT NULL,
    target_x REAL NOT NULL,
    target_y REAL NOT NULL,
    target_yaw REAL NOT NULL,
    overlap_radius REAL NOT NULL DEFAULT 0.65,
    is_open INTEGER NOT NULL DEFAULT 1,
    FOREIGN KEY (from_map) REFERENCES rooms(name),
    FOREIGN KEY (to_map) REFERENCES rooms(name)
);

CREATE TABLE IF NOT EXISTS locations (
    name TEXT PRIMARY KEY,
    room_name TEXT NOT NULL,
    x REAL NOT NULL,
    y REAL NOT NULL,
    yaw REAL NOT NULL DEFAULT 0.0,
    description TEXT NOT NULL DEFAULT '',
    FOREIGN KEY (room_name) REFERENCES rooms(name)
);

CREATE TABLE IF NOT EXISTS zones (
    name TEXT PRIMARY KEY,
    room_name TEXT NOT NULL,
    zone_type TEXT NOT NULL CHECK(zone_type IN ('NO_GO', 'SLOW_ZONE')),
    polygon_json TEXT NOT NULL,
    speed_limit REAL NOT NULL DEFAULT 0.18,
    enabled INTEGER NOT NULL DEFAULT 1,
    FOREIGN KEY (room_name) REFERENCES rooms(name)
);
