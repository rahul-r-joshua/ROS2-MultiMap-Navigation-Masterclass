# 🏠 ROS2-MultiMap-Navigation-Masterclass (`src/README.md` — Complete Code & Step-by-Step Manual)

> **Complete Beginner-to-Production Workshop 4 Implementation Manual (`src/README.md`): Built Cleanly on Top of Workshop 3 (`ros2_autonomous_navigation_ws`)! Includes EVERY full C++, Python, CMake, XML, SQL, YAML, RViz, Launch file, and step-by-step verification command across all 11 Milestones — from the AWS-Style 8-Room Home (`24.2m × 18.2m`, 9 Doorways / 18 Directed Wormholes) and SQLite Dijkstra Routing through Dynamic LiDAR Self-Healing Doors (`/probe_door`), Semantic `NO_GO`/`SLOW_ZONE` Polygons (`/set_zone`), Battery Watchdog + AprilTag `36h11` Precision Docking, Multi-Waypoint `PatrolRooms`, and Real Raspberry Pi 4/5 Hardware Deployment.**

> 📖 **Quick Reference & Main Repository Portal:** [← Back to Root `README.md`](../README.md) · **Author:** [Rahul Ramasamy](https://github.com/rahul-r-joshua)

---

## 🧭 Curriculum Progression (Workshops 1–4)

| Workshop | Focus | Repository / Workspace |
| :--- | :--- | :--- |
| **Workshop 1** | ROS 2 Humble Core (Nodes, Topics, Services, Actions, `max_speed` Params) | [ROS2-Robotics-Masterclass](https://github.com/rahul-r-joshua/ROS2-Robotics-Masterclass) (`ros2_basics_ws`) |
| **Workshop 2** | 4-Wheel URDF Robot, Gazebo Physics, Kinematics, Controllers | [ROS2-Mobile-Robot-Masterclass](https://github.com/rahul-r-joshua/ROS2-Mobile-Robot-Masterclass) (`ros2_mobile_robot_ws`) |
| **Workshop 3** | SLAM, AMCL, Costmaps, Custom C++ Planners & Controllers, Nav2 | [ROS2-Autonomous-Navigation-Masterclass](https://github.com/rahul-r-joshua/ROS2-Autonomous-Navigation-Masterclass) (`ros2_autonomous_navigation_ws`) |
| **Workshop 4** | **Multi-Map Navigation, LiDAR Self-Healing Doors, Semantic Zones, Patrols, AprilTag Dock & Real Hardware** | **[ROS2-MultiMap-Navigation-Masterclass](https://github.com/rahul-r-joshua/ROS2-MultiMap-Navigation-Masterclass)** (`ros2_multimap_navigation_ws`) |

---

## 📌 Table of Contents
- [Prerequisites](#prerequisites)
- [Installation & Workspace Setup](#installation-and-setup)
- [Automated Scripts & Utilities Reference](#automated-scripts-reference)
- [Workspace Structure](#-workspace-structure)
- [Big Home Floorplan (8 Rooms, 9 Doorways & 13 Semantic Locations)](#big-home-floorplan)
- [Step 0: Manual Setup from Workshop 3 & Create `mobile_robot_multimap` Package](#step-0-prerequisites-copy-workshop-3-stack--create-mobile_robot_multimap-package)
- [Milestone 1: AWS-Style 8-Room World, Props Setup & New World Launcher (`multimap_world.launch.py`)](#milestone-1-aws-style-8-room-world-props-setup--new-world-launcher)
- [Milestone 2: Per-Room Solid-Obstacle Maps (`0.025 m/px`), AMCL Config & Room-by-Room SLAM Guide](#milestone-2-per-room-solid-obstacle-maps-0025-mpx-amcl-config--room-by-room-slam-guide)
- [Milestone 3: SQLite Wormhole Schema, Semantic Locations, C++ DB Library & Python DB Module](#milestone-3-sqlite-wormhole-schema-semantic-locations-c-db-library--python-db-module)
- [Milestone 4: Custom Multi-Map, Patrol, Door & Battery Interfaces (`mobile_robot_msgs`)](#milestone-4-custom-multi-map-patrol-door--battery-interfaces-mobile_robot_msgs)
- [Milestone 5: Dual-Stack C++ & Python Action Servers, Preemption, Live `max_speed` & CLI Clients](#milestone-5-dual-stack-c-and-python-action-servers-preemption-live-max_speed--cli-clients)
- [Milestone 6: Simulated Robot Master Bringup (`multi_map_navigation_bringup.launch.py`), Build & Cross-Room Navigation](#milestone-6-simulated-robot-master-bringup-multi_map_navigation_bringup-launch-py-build--cross-room-navigation)
- [Milestone 7: Dynamic Door State, LiDAR Auto-Detect Closed Doors (`/probe_door`) & Mid-Run Replan](#milestone-7-dynamic-door-state-lidar-auto-detect-closed-doors-probe_door--mid-run-replan)
- [Milestone 8: Per-Room Keep-Out (`NO_GO`) & Speed-Zone (`SLOW_ZONE`) Polygons (`/set_zone`)](#milestone-8-per-room-keep-out-no_go--speed-zone-slow_zone-polygons-set_zone)
- [Milestone 9: Dynamic Battery Watchdog (`.hpp`/`.cpp`/`.py`), AprilTag Precision Docking, `--force` & `/swap_battery`](#milestone-9-dynamic-battery-watchdog-hppcpppy-apriltag-precision-docking---force--swap_battery)
- [Milestone 10: Multi-Waypoint Patrol Tours (`PatrolRooms`), Schedules & Diagnostic Commands](#milestone-10-multi-waypoint-patrol-tours-patrolrooms-schedules--diagnostic-commands)
- [Milestone 11: Real Physical Robot Hardware Deployment (Raspberry Pi, RPLiDAR, USB Camera & Remote RViz2)](#milestone-11-real-physical-robot-hardware-deployment-raspberry-pi-rplidar-usb-camera--remote-rviz2)
- [Simulator, Language & Real Hardware Launch Matrix (`classic`, `ign`, `gz`, `hardware`)](#-simulator-language--real-hardware-launch-matrix-classic-ign-gz-hardware)
- [Troubleshooting & Common Error Issues](#troubleshooting--common-error-issues)
- [Project Features, Live Controls & Commands Table](#project-features-table)
- [How `database/wormholes.db` Is Created, Built & Updated](#how-wormholes-db)
- [Quick Reference Cheat Sheet](#-quick-reference-cheat-sheet)
- [Automated Setup, Build & 55-Check Pre-Flight Verification Scripts (`scripts/`)](#automated-scripts-full-code)

---

## 📁 Workspace Structure

Notice how ALL Workshop 1–3 packages copied from `~/ros2_autonomous_navigation_ws` stay **unmodified**; Workshop 4's dedicated maps, worlds, 3D models, configs, RViz, launchers, and source code all live cleanly inside **`mobile_robot_multimap`** (plus custom `.action`/`.srv`/`.msg` definitions in `mobile_robot_msgs`):

```text
ros2_multimap_navigation_ws/
├── assets/
│   ├── simulation_demo.svg            # Animated 8-room Big Home, Door/Zone & Dock SVG visualizer
│   ├── system_architecture.svg        # 5-Layer Multi-Map, Nav2 & Hardware Architecture blueprint
│   └── sim_demo.gif                   # 72-frame animated multi-room navigation + detour + dock demo
├── src/
│   ├── README.md                      # ★ THIS COMPLETE WORKSHOP 4 CODE & STEP-BY-STEP MANUAL ★
│   ├── mobile_robot_description/      # Unchanged Workshop 3 URDF/Xacro & Classic/Ign/Gz base launchers
│   ├── mobile_robot_controller/       # Unchanged Workshop 3 ros2_control diff_drive params & twist_mux
│   ├── mobile_robot_gazebo/           # Unchanged Workshop 3 simulation worlds
│   ├── mobile_robot_mapping/          # Unchanged Workshop 3 slam_toolbox configs & single-map fixtures
│   ├── mobile_robot_localization/     # Unchanged Workshop 3 AMCL & global_localization launcher
│   ├── mobile_robot_msgs/             # MultiMapNavigate (+force_goal), PatrolRooms, SetWormholeState, ProbeDoor, SetZone, SetBattery, RobotStatus, SetRobotMode
│   ├── mobile_robot_planning/         # Unchanged Workshop 3 Custom C++ A* & Dijkstra planners
│   ├── mobile_robot_motion/           # Unchanged Workshop 3 Custom C++ Pure Pursuit & PD controllers
│   ├── mobile_robot_navigation/       # Unchanged Workshop 3 Nav2 params & navigation.launch.py
│   ├── mobile_robot_bringup/          # Unchanged Workshop 3 simulate_robot.launch.py & autonomous_navigation.launch.py
│   ├── mobile_robot_firmware/         # Unchanged Workshop 3 ESP32/Arduino hardware serial bridge
│   └── mobile_robot_multimap/         # ★ ALL WORKSHOP 4 ASSETS & CODE LIVE HERE ★
│       ├── maps/                      # 8 tight per-room maps (hall_map, bedroom_1_map, ..., kitchen_map)
│       ├── worlds/                    # big_home.world (24.2m × 18.2m 8-room AWS-style home)
│       ├── models/                    # 68 AWS residential props + big_home_floor + charging_dock
│       ├── include/mobile_robot_multimap/
│       │   ├── wormhole_db.hpp        # [Milestone 3] C++ SQLite WormholeDatabase + resetAllDoorsOpen + Dijkstra API
│       │   ├── navigator_types.hpp    # [Milestone 5] Shared modular NavigatorContext + WormholeResult types
│       │   ├── multi_map_navigator.hpp# [Milestone 5] Core C++ Action Server header
│       │   ├── wormhole_recorder.hpp  # [Milestone 3] C++ Interactive DB Recorder header
│       │   ├── door_manager.hpp       # [Milestone 7] Dynamic doors, interactive cubes & LiDAR auto-detect header
│       │   ├── zone_manager.hpp       # [Milestone 8] Semantic NO_GO & SLOW_ZONE polygons header
│       │   ├── battery_guard.hpp      # [Milestone 9] Navigator-side round-trip battery guard header
│       │   ├── battery_dock_manager.hpp# [Milestone 9] C++ Battery & Stage-2 Precision Dock header
│       │   └── patrol_manager.hpp     # [Milestone 10] PatrolRooms action server module header
│       ├── src/
│       │   ├── wormhole_db.cpp        # [Milestone 3] C++ SQLite & Dijkstra implementation
│       │   ├── multi_map_navigator.cpp# [Milestone 5] Core MultiMapNavigate, /navigate_to_pose, preemption & max_speed
│       │   ├── door_manager.cpp       # [Milestone 7] /set_wormhole_state, /probe_door, wait-at-door & auto-reopen
│       │   ├── zone_manager.cpp       # [Milestone 8] /set_zone, /zone_obstacles_cloud & SLOW_ZONE throttle
│       │   ├── battery_guard.cpp      # [Milestone 9] Round-trip check, dock detour, Stage-2 wait & --force/swap
│       │   ├── battery_dock_manager.cpp# [Milestone 9] C++ Battery, Precision Dock, /robot_status & /set_robot_mode
│       │   ├── patrol_manager.cpp     # [Milestone 10] PatrolRooms loops, dwell & --return-dock
│       │   ├── wormhole_recorder.cpp  # [Milestone 3] C++ Interactive DB Recorder CLI/node
│       │   └── multi_map_client.cpp   # [Milestone 5] C++ CLI (--loc, --patrol, --loops, --dwell, --return-dock, --schedule, --force)
│       ├── mobile_robot_multimap/     # Clean reusable Python package modules
│       │   ├── __init__.py
│       │   ├── wormhole_db.py         # [Milestone 3] Python SQLite + Dijkstra module (mirrors wormhole_db.hpp/cpp)
│       │   ├── rviz_markers.py        # [Milestone 3] Python RViz MarkerArray & PointCloud2 helpers
│       │   ├── door_manager.py        # [Milestone 7] Python DoorManager module
│       │   ├── zone_manager.py        # [Milestone 8] Python ZoneManager module
│       │   ├── battery_guard.py       # [Milestone 9] Python BatteryGuard module
│       │   └── patrol_manager.py      # [Milestone 10] Python PatrolManager module
│       ├── scripts/
│       │   ├── multi_map_navigator.py # Python (rclpy) Action Server executable
│       │   ├── battery_dock_manager.py# Python (rclpy) Battery Watchdog executable
│       │   ├── send_multimap_goal.py  # Python CLI (--patrol, --loops, --dwell, --return-dock, --schedule, --force)
│       │   └── wormhole_recorder.py   # Python Interactive DB Recorder CLI/node
│       ├── config/
│       │   ├── multimap_nav2_params.yaml# Dedicated Workshop 4 Nav2 params (with door_barrier_layer)
│       │   └── multimap_amcl.yaml     # Dedicated Workshop 4 AMCL params for 0.025m room maps
│       ├── rviz/
│       │   └── multimap_navigation.rviz# Workshop 4 RViz HUD layout (rotates map to match Gazebo)
│       ├── database/
│       │   ├── schema.sql
│       │   ├── wormholes_seed.sql
│       │   └── wormholes.db
│       ├── launch/
│       │   ├── multimap_world.launch.py      # Standalone big_home spawner (classic/ign/gz, spawn_x/y)
│       │   ├── multi_map_navigation_bringup.launch.py# Simulated Robot Master Bringup (C++ default or Python)
│       │   └── hardware_multimap_navigation.launch.py# Real Hardware Raspberry Pi Master Bringup (use_sim_time:=false)
│       ├── CMakeLists.txt
│       └── package.xml
├── scripts/
│   ├── install_dependencies.sh        # Installs system libraries, SQLite3, OpenCV, Nav2, Gazebo plugins & rosdep
│   ├── setup_environment.sh           # Sets ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=0 & sources overlays
│   ├── build_all.sh                   # Two-stage topological colcon build (--parallel-workers 2) + DB init
│   ├── clean_build.sh                 # Purges build/, install/, log/ and triggers fresh build_all.sh
│   ├── setup_and_build.sh             # Combined convenience wrapper (build/clean + verify)
│   └── verify_workshop4.py            # Automated 55-check pre-flight health check suite
├── .gitignore                         # Ignores build/, install/, log/ & local dev helpers
└── README.md                          # Main Repository Portal & Quick Reference Guide
```

---

## <a id="big-home-floorplan"></a>🏡 Big Home Floorplan (8 Rooms, 9 Doorways & 13 Semantic Locations)

```text
  Y = +9.0 ┌──────────────────┬──────────┬──────────────────┐
           │   bedroom_1      │ bathroom │    bedroom_2     │
           │  (-7.0, +6.5)    │(0.0,+6.0)│   (+7.0, +6.5)   │
  Y = +4.0 ├──────────[door]──┴──[door]──┴──[door]──────────┤
           │  (solid) │                          │ (solid)  │
           │  study   │           hall           │          │
           │(-9.0,0.0)│[door]   Spawn:(0,0)[door]│ kitchen  │
           │          │     Dock:(5.25,-1.20)    │(+9.0,-2.5│
  Y = -4.0 │  (solid) ├──[door]──────[door]──────┤          │
           ├──────────┘                          │  [door]  │
           │   bedroom_3   [door]  dining_room   │  at y=-6.5
           │  (-7.0, -6.5)    │   (+2.0, -5.5)   │          │
  Y = -9.0 └──────────────────┴──────────────────┴──────────┘
         X=-12               X=-2       X=+6               X=+12
```

- **8 Rooms:** `hall`, `bedroom_1`, `bathroom`, `bedroom_2`, `study`, `bedroom_3`, `dining_room`, `kitchen`
- **9 Physical Doorways (18 Directed Wormholes):** `hall <-> bedroom_1`, `hall <-> bathroom`, `hall <-> bedroom_2`, `hall <-> study`, `hall <-> bedroom_3`, `hall <-> dining_room`, `hall <-> kitchen`, `bedroom_3 <-> dining_room`, `dining_room <-> kitchen` *(walls between `study <-> bedroom_1`, `study <-> bedroom_3`, and `kitchen <-> bedroom_2` are solid interior walls)*.
- **13 Semantic Locations:** `charging_dock`, `hall_center`, `sofa`, `tv_area`, `master_bed`, `guest_bed`, `kids_bed`, `bathroom`, `study_desk`, `home_gym`, `dining_table`, `kitchen_counter`, `fridge`

---

## <a id="prerequisites" name="prerequisites"></a>📋 Prerequisites

* 🤖 **Foundation Workspace (Level 3 Prerequisite)**: [ROS2-Autonomous-Navigation-Masterclass](https://github.com/rahul-r-joshua/ROS2-Autonomous-Navigation-Masterclass)
* 🐧 **OS**: Ubuntu 22.04 LTS (Jammy Jellyfish)
* 🌐 **ROS 2**: Humble Hawksbill (`ros-humble-desktop`)
* 🐍 **Python**: 3.10+ (`transforms3d`, `pyserial`, `numpy`, `pyyaml`, `opencv-python`)
* ⚙️ **Compilers**: Modern C++17 (`gcc` / `g++` 11+) & `cmake` 3.8+
* 🗄️ **Database & Vision**: SQLite3 (`sqlite3`, `libsqlite3-dev`), OpenCV / AprilTag (`ros-humble-cv-bridge`, `libopencv-dev`), `ros-humble-interactive-markers`
* 🧭 **Nav2 Packages**: `ros-humble-navigation2`, `ros-humble-nav2-bringup`, `ros-humble-nav2-costmap-2d`, `ros-humble-nav2-core`
* 🗺️ **SLAM & Localization**: `ros-humble-slam-toolbox`, `ros-humble-robot-localization`, `ros-humble-nav2-amcl`
* 🎮 **Simulators**: Gazebo Classic 11 (`ros-humble-gazebo-ros-pkgs`), Ignition Fortress (`ros-gz`), Modern Gz Sim

---

## <a id="installation-and-setup" name="installation-and-setup"></a>⚙️ Installation & Workspace Setup

### 1️⃣ Clone Workspace:
```bash
git clone https://github.com/rahul-r-joshua/ROS2-MultiMap-Navigation-Masterclass.git ~/ros2_multimap_navigation_ws
cd ~/ros2_multimap_navigation_ws
```

### 2️⃣ Make Automation Scripts Executable:
```bash
chmod +x scripts/*.sh scripts/*.py
```

### 3️⃣ Install System & ROS 2 Dependencies:
```bash
bash scripts/install_dependencies.sh
```

### 4️⃣ Compile the Workspace:
```bash
bash scripts/build_all.sh
```

### 5️⃣ Configure & Source Environment:
```bash
source scripts/setup_environment.sh
```
> [!NOTE]
> `source scripts/setup_environment.sh` automatically sources `/opt/ros/humble/setup.bash`, exports `ROS_DOMAIN_ID=42` (`ROS_LOCALHOST_ONLY=0`), and sources `~/ros2_multimap_navigation_ws/install/setup.bash` — so build the workspace in Step 4 **before** sourcing it in Step 5 (if you run `source scripts/setup_environment.sh` in every new terminal, you do not need a separate `source install/setup.bash`).

> [!TIP]
> **Safe Low-RAM Builds & Avoiding Package Overlap (`src_backup`)**
>
> - `scripts/build_all.sh` automatically checks for missing ROS 2 dependencies (`install_dependencies.sh --check`), initializes `database/wormholes.db` if absent, and caps builds at `--parallel-workers 2` (`CMAKE_BUILD_PARALLEL_LEVEL=2`) so laptops/VMs/Raspberry Pi do not freeze.
> - **Want to run everything as-is?** Keep `src/` intact and follow any Milestone below.
> - **Want to code/copy-paste `mobile_robot_multimap` from scratch without duplicate-package errors?** Back up all 12 cloned packages into `src_backup/` (with `COLCON_IGNORE`), purge `build/ install/ log/`, and keep the 11 base packages (or copy only the 10 unmodified Workshop 3 packages if also rewriting `mobile_robot_msgs` from scratch in Milestone 4) in `src/`:
>   ```bash
>   cd ~/ros2_multimap_navigation_ws && rm -rf build install log && mv src src_backup && touch src_backup/COLCON_IGNORE && mkdir -p src && cp -r src_backup/mobile_robot_{description,controller,bringup,firmware,gazebo,mapping,localization,planning,motion,navigation,msgs} src/
>   ```
>   Then open a fresh terminal tab so the old `install/setup.bash` is not still sourced before creating `mobile_robot_multimap`.
> - **Want to restore the full workspace from `src_backup/` anytime?**
>   ```bash
>   cd ~/ros2_multimap_navigation_ws && rm -rf src build install log && mv src_backup src && rm -f src/COLCON_IGNORE && bash scripts/build_all.sh
>   ```

### 6️⃣ Run Automated 55-Check Verification Suite:
```bash
python3 scripts/verify_workshop4.py
```

---

## <a id="automated-scripts-reference" name="automated-scripts-reference"></a>🛠️ Automated Scripts & Utilities Reference

The [`scripts/`](../scripts/) directory provides 6 portable automation tools (working from any username or clone path):

| Script File | Type | Command | Description |
| :--- | :---: | :--- | :--- |
| [`install_dependencies.sh`](../scripts/install_dependencies.sh) | **Shell** | `bash scripts/install_dependencies.sh` | Installs system libraries, SQLite3, OpenCV, Nav2, SLAM Toolbox, Gazebo plugins, `transforms3d`, `pyserial`, and `rosdep`. |
| [`setup_environment.sh`](../scripts/setup_environment.sh) | **Shell** | `source scripts/setup_environment.sh` | Sets `ROS_DOMAIN_ID=42`, `ROS_LOCALHOST_ONLY=0`, and dynamically sources workspace overlays. |
| [`build_all.sh`](../scripts/build_all.sh) | **Shell** | `bash scripts/build_all.sh` | Checks dependencies, builds `wormholes.db` if missing, and runs two-stage topological `colcon build --symlink-install --parallel-workers 2`. |
| [`clean_build.sh`](../scripts/clean_build.sh) | **Shell** | `bash scripts/clean_build.sh` | Purges `build/`, `install/`, and `log/` caches, then triggers a fresh `build_all.sh` (`--reset-db` also rebuilds `wormholes.db`). |
| [`setup_and_build.sh`](../scripts/setup_and_build.sh) | **Shell** | `./scripts/setup_and_build.sh --clean` | One-command wrapper combining `clean_build.sh`, `setup_environment.sh`, and `verify_workshop4.py`. |
| [`verify_workshop4.py`](../scripts/verify_workshop4.py) | **Python** | `python3 scripts/verify_workshop4.py` | Runs the automated 55-check pre-flight verification suite validating packages, IDL interfaces, maps, DB, executables, launches, scripts, and READMEs. |

---

## <a id="step-0-prerequisites-copy-workshop-3-stack--create-mobile_robot_multimap-package"></a>⚙️ Step 0: Manual Setup from Workshop 3 & Create `mobile_robot_multimap` Package

If you already followed **Installation & Workspace Setup** above on a fresh clone, **Steps 0.1–0.3 are already done for you** (`scripts/install_dependencies.sh` & `scripts/build_all.sh`). Use the manual steps below if you are copying packages cleanly from an existing **Workshop 3 ([ROS2-Autonomous-Navigation-Masterclass](https://github.com/rahul-r-joshua/ROS2-Autonomous-Navigation-Masterclass))** workspace:

> [!IMPORTANT] ⚠️ Beginner Rule — Run in EVERY New Terminal Tab (or `source scripts/setup_environment.sh`):
> ```bash
> source /opt/ros/humble/setup.bash
> source ~/ros2_multimap_navigation_ws/install/setup.bash
> ```

### Step 0.1: Install Required System & ROS 2 Humble Packages (`install_dependencies.sh`)
```bash
bash ~/ros2_multimap_navigation_ws/scripts/install_dependencies.sh
```
*(Or manually via `sudo apt` + `pip3`:)*
```bash
sudo apt update && sudo apt install -y \
  build-essential cmake curl git psmisc python3-pip \
  python3-colcon-common-extensions python3-rosdep \
  libsqlite3-dev sqlite3 libopencv-dev \
  python3-numpy python3-scipy python3-yaml python3-opencv \
  ros-humble-desktop ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-simple-commander ros-humble-nav2-rviz-plugins \
  ros-humble-slam-toolbox ros-humble-nav2-amcl ros-humble-robot-localization \
  ros-humble-gazebo-ros-pkgs ros-humble-ros-gz-sim ros-humble-ros-gz-bridge \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-gazebo-ros2-control ros-humble-ign-ros2-control ros-humble-gz-ros2-control \
  ros-humble-twist-mux ros-humble-joy ros-humble-teleop-twist-joy ros-humble-teleop-twist-keyboard \
  ros-humble-cv-bridge ros-humble-interactive-markers ros-humble-behaviortree-cpp-v3 \
  ros-humble-tf2-tools ros-humble-tf-transformations ros-humble-rmw-cyclonedds-cpp
pip3 install --no-input transforms3d pyserial
```

### Step 0.2a: Prerequisite Repo Setup (Run ONLY If You Do NOT Have `~/ros2_autonomous_navigation_ws` Yet)
```bash
git clone https://github.com/rahul-r-joshua/ROS2-Autonomous-Navigation-Masterclass.git ~/ros2_autonomous_navigation_ws
```
*(Optional sanity check: `ls ~/ros2_autonomous_navigation_ws/src` — then continue directly to **Step 0.2b** below!)*

### Step 0.2b: Create `ros2_multimap_navigation_ws` & Copy All Workshop 3 Base Packages
```bash
mkdir -p ~/ros2_multimap_navigation_ws/src
cp -rn ~/ros2_autonomous_navigation_ws/src/* ~/ros2_multimap_navigation_ws/src/
cd ~/ros2_multimap_navigation_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y || true
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

### Step 0.3: Create the New ROS 2 Package `mobile_robot_multimap` (`ros2 pkg create`)
> [!NOTE]
> `database/`, `include/`, `src/`, `scripts/`, `config/`, `rviz/`, and `launch/` are **subdirectories inside the ROS 2 package** `mobile_robot_multimap` (created cleanly first with `ros2 pkg create`).

```bash
cd ~/ros2_multimap_navigation_ws/src
source /opt/ros/humble/setup.bash
ros2 pkg create --build-type ament_cmake --license MIT mobile_robot_multimap \
  --dependencies ament_index_cpp rclcpp rclcpp_action std_msgs std_srvs geometry_msgs nav_msgs sensor_msgs visualization_msgs nav2_msgs mobile_robot_msgs tf2 tf2_ros
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/{maps,worlds,models,include/mobile_robot_multimap,src,mobile_robot_multimap,scripts,database,config,rviz,launch}
```

---

## <a id="milestone-1-aws-style-8-room-world-props-setup--new-world-launcher"></a>Milestone 1: AWS-Style 8-Room World, Props Setup & World Launcher

* **Package**: `mobile_robot_multimap` & `mobile_robot_description`
* **Features**: Custom `24.2m × 18.2m` 8-room home (`big_home.world`) with 68 AWS residential furniture props, AprilTag `36h11` ID=0 `charging_dock` model, and multi-backend launcher (`multimap_world.launch.py`) supporting `classic`, `ign`, and `gz` with custom `spawn_x`, `spawn_y`, `spawn_yaw`.

```mermaid
flowchart TD
    WorldFile["big_home.world + 68 AWS Props + charging_dock"] --> GazeboServer["Gazebo Server (Classic / Ignition / Gz Sim)"]
    GazeboServer --> PhysicsEngine["Diff-Drive Physics + AprilTag 36h11 Model"]
    GazeboServer --> SensorSim["LiDAR (/scan) + Camera (/camera/image_raw) + IMU"]
    SensorSim --> ROSBridge["ROS 2 Node Graph (/odom, /tf, /scan)"]
```

> [!IMPORTANT]
> **About `big_home.world`, `charging_dock`, and `aws_robomaker_residential_*` Props:**
> - **Already cloned the full repository?** `worlds/` and `models/` are already in `src/mobile_robot_multimap/` — skip Step 1.1 and go to Step 1.2!
> - **Building `mobile_robot_multimap` via copy-paste from scratch?** Because binary 3D meshes and textures cannot be copy-pasted as text, grab [`worlds/`](https://github.com/rahul-r-joshua/ROS2-MultiMap-Navigation-Masterclass/tree/main/src/mobile_robot_multimap/worlds) and [`models/`](https://github.com/rahul-r-joshua/ROS2-MultiMap-Navigation-Masterclass/tree/main/src/mobile_robot_multimap/models) from our GitHub repo below.

### Step 1.1: Extract ONLY `worlds/` and `models/` Directly into Your Package (No Temp Clone Needed)
```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap
curl -sL https://github.com/rahul-r-joshua/ROS2-MultiMap-Navigation-Masterclass/archive/refs/heads/main.tar.gz \
  | tar -xz --strip-components=3 -C ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap \
      ROS2-MultiMap-Navigation-Masterclass-main/src/mobile_robot_multimap/worlds \
      ROS2-MultiMap-Navigation-Masterclass-main/src/mobile_robot_multimap/models
```
```bash
ls ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/models | wc -l
```

*(If you also want to pull the upstream AWS residential furniture props directly from AWS RoboMaker, you can optionally clone `https://github.com/aws-robotics/aws-robomaker-small-house-world.git` and copy `models/aws_robomaker_residential_*`.)*

### Step 1.2: Create Standalone Workshop 4 World Launcher (`launch/multimap_world.launch.py`)

New launch file inside `mobile_robot_multimap` supporting `sim:=classic|ign|gz`, `spawn_x`, `spawn_y`, `spawn_yaw`, `gui`, `safety_zone`, and `use_rviz` — without modifying any inherited `mobile_robot_description`, `mobile_robot_gazebo`, or `mobile_robot_bringup` files!

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/launch
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/launch/multimap_world.launch.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/launch/multimap_world.launch.py
```

Paste and save:

```python
#!/usr/bin/env python3
"""
================================================================================
Workshop 4 Standalone World & Robot Spawner Launch File (mobile_robot_multimap)
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Leaves Workshop 1-3 description/bringup packages completely unmodified while supporting:
  - sim:=classic | ign | gz
  - spawn_x / spawn_y / spawn_yaw inside big_home.world
  - gui:=true|false, use_rviz:=true|false, safety_zone:=none|py|cpp
================================================================================
"""

import atexit
import os
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

_shutdown_triggered = False


def _on_shutdown(_event, _context):
    global _shutdown_triggered
    _shutdown_triggered = True


def _cleanup_sim_processes():
    if not _shutdown_triggered:
        return
    for sig in ('-TERM', '-KILL'):
        for proc in ('gzserver', 'gzclient', 'parameter_bridge'):
            subprocess.run(['pkill', sig, '-x', proc], capture_output=True)
        for pattern in ('ign gazebo', 'gz sim', 'ign_gazebo', 'ruby.*ign', 'ruby.*gz'):
            subprocess.run(['pkill', sig, '-f', pattern], capture_output=True)
        time.sleep(0.15)


def _prepend_env(var_name: str, extra_path: str):
    existing = os.environ.get(var_name, '')
    parts = [p for p in existing.split(':') if p]
    if extra_path not in parts:
        parts.insert(0, extra_path)
    return SetEnvironmentVariable(var_name, ':'.join(parts))


def launch_setup(context, *args, **kwargs):
    desc_pkg = get_package_share_directory('mobile_robot_description')
    ctrl_pkg = get_package_share_directory('mobile_robot_controller')
    bringup_pkg = get_package_share_directory('mobile_robot_bringup')
    multimap_pkg = get_package_share_directory('mobile_robot_multimap')

    sim = context.perform_substitution(LaunchConfiguration('sim')).strip().lower()
    raw_world = context.perform_substitution(LaunchConfiguration('world')).strip()
    gui = context.perform_substitution(LaunchConfiguration('gui')).strip().lower() in ('true', '1', 'yes')
    use_rviz = context.perform_substitution(LaunchConfiguration('use_rviz')).strip().lower() in ('true', '1', 'yes')
    use_sim_time = context.perform_substitution(LaunchConfiguration('use_sim_time')).strip().lower() in ('true', '1', 'yes')
    safety_zone = context.perform_substitution(LaunchConfiguration('safety_zone')).strip().lower()
    spawn_x = context.perform_substitution(LaunchConfiguration('spawn_x')).strip()
    spawn_y = context.perform_substitution(LaunchConfiguration('spawn_y')).strip()
    spawn_yaw = context.perform_substitution(LaunchConfiguration('spawn_yaw')).strip()

    if os.path.isabs(raw_world) and os.path.exists(raw_world):
        world_path = raw_world
    elif raw_world in ('big_home', 'big_home.world', ''):
        world_path = os.path.join(multimap_pkg, 'worlds', 'big_home.world')
    else:
        cand = os.path.join(multimap_pkg, 'worlds', raw_world if raw_world.endswith('.world') else f'{raw_world}.world')
        world_path = cand if os.path.exists(cand) else os.path.join(multimap_pkg, 'worlds', 'big_home.world')

    models_dir = os.path.join(multimap_pkg, 'models')
    xacro_file = os.path.join(desc_pkg, 'urdf', 'mobile_robot.urdf.xacro')
    is_ign = 'true' if sim in ('ign', 'gz') else 'false'

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, f' is_ignition:={is_ign}', ' use_ros2_control:=true']),
        value_type=str,
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
    )

    actions = [
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        _prepend_env('GAZEBO_MODEL_PATH', models_dir),
        _prepend_env('IGN_GAZEBO_RESOURCE_PATH', models_dir),
        _prepend_env('GZ_SIM_RESOURCE_PATH', models_dir),
        rsp_node,
    ]

    if sim == 'classic':
        pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')),
                launch_arguments={'world': world_path, 'gui': 'true' if gui else 'false'}.items(),
            )
        )
        actions.append(
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-topic', 'robot_description',
                    '-entity', 'four_wheel_robot',
                    '-x', spawn_x,
                    '-y', spawn_y,
                    '-z', '0.05',
                    '-Y', spawn_yaw,
                ],
                output='screen',
                sigterm_timeout='2',
                sigkill_timeout='2',
            )
        )
    else:
        ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')
        gz_args = f"-r {world_path}" if gui else f"-r -s {world_path}"
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')),
                launch_arguments={'gz_args': gz_args}.items(),
            )
        )
        actions.append(
            TimerAction(
                period=2.0,
                actions=[
                    Node(
                        package='ros_gz_sim',
                        executable='create',
                        output='screen',
                        arguments=[
                            '-topic', 'robot_description',
                            '-name', 'four_wheel_robot',
                            '-x', spawn_x,
                            '-y', spawn_y,
                            '-z', '0.05',
                            '-Y', spawn_yaw,
                        ],
                        sigterm_timeout='2',
                        sigkill_timeout='2',
                    )
                ],
            )
        )
        actions.append(
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                output='screen',
                arguments=[
                    '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                    '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                    '/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
                    '/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
                    '/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU',
                    '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                ],
                parameters=[{'use_sim_time': True}],
                sigterm_timeout='2',
                sigkill_timeout='2',
            )
        )

    actions.append(
        TimerAction(
            period=3.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(ctrl_pkg, 'launch', 'ros2_controller.launch.py')),
                    launch_arguments={'use_sim_time': 'true' if use_sim_time else 'false'}.items(),
                )
            ],
        )
    )

    actions.append(
        TimerAction(
            period=4.5,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(ctrl_pkg, 'launch', 'joystick_teleop.launch.py')),
                    launch_arguments={
                        'use_sim_time': 'true' if use_sim_time else 'false',
                        'cmd_vel_out': 'cmd_vel_raw' if safety_zone in ('py', 'cpp') else 'cmd_vel',
                    }.items(),
                )
            ],
        )
    )

    if safety_zone in ('py', 'cpp'):
        actions.append(
            TimerAction(
                period=5.5,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(os.path.join(bringup_pkg, 'launch', 'safety_zone.launch.py')),
                        launch_arguments={
                            'use_sim_time': 'true' if use_sim_time else 'false',
                            'use_cpp': 'true' if safety_zone == 'cpp' else 'false',
                        }.items(),
                    )
                ],
            )
        )

    if use_rviz:
        rviz_delay = 10.0 if sim == 'classic' else 6.0
        actions.append(
            TimerAction(
                period=rviz_delay,
                actions=[
                    Node(
                        package='rviz2',
                        executable='rviz2',
                        name='rviz2',
                        arguments=['-d', os.path.join(desc_pkg, 'rviz', 'simulation.rviz')],
                        parameters=[{'use_sim_time': use_sim_time}],
                        output='screen',
                    )
                ],
            )
        )

    atexit.register(_cleanup_sim_processes)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='classic', description='classic, ign, or gz'),
        DeclareLaunchArgument('world', default_value='big_home', description='World name or path'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('safety_zone', default_value='none'),
        RegisterEventHandler(OnShutdown(on_shutdown=_on_shutdown)),
        OpaqueFunction(function=launch_setup),
    ])
```

### Step 1.3: Register `launch/`, `worlds/` & `models/` in `CMakeLists.txt` and Build (`Copy-Paste Builders Only`)
> [!NOTE]
> If you **already cloned and built the full repository** in *Installation & Workspace Setup*, skip this step. If you created `mobile_robot_multimap` from scratch via `ros2 pkg create` (**Step 0.3**), its default `CMakeLists.txt` has no `install(DIRECTORY ...)` rules yet—add this block **above `ament_package()`** in `~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt` (the full `CMakeLists.txt` will replace it in **Step 6.2**) and build once so `ros2 launch` can find `mobile_robot_multimap`:

```cmake
install(DIRECTORY launch worlds models
  DESTINATION share/${PROJECT_NAME}
)
```
```bash
cd ~/ros2_multimap_navigation_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mobile_robot_multimap --symlink-install --parallel-workers 2
source install/setup.bash
```

### ⚡ MILESTONE 1 VERIFICATION

#### Part 0 — Validate Robot URDF XML & Kinematic Tree (`xacro` + `check_urdf`)
```bash
cd ~/ros2_multimap_navigation_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && xacro src/mobile_robot_description/urdf/mobile_robot.urdf.xacro > /tmp/robot.urdf && check_urdf /tmp/robot.urdf
```

#### Part 1 — Option A: Spawn Robot in `big_home.world` (Gazebo Classic 11 + RViz)
```bash
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=classic
```

> [!NOTE]
> **Gazebo Classic RViz Startup Timing:**
> In `sim:=classic`, Gazebo Classic takes ~8–10 s to load all `big_home.world` models and bring up `diff_drive_controller` (`/odom` TF), so `multimap_world.launch.py` delays launching RViz2 by `10 s` for `classic` (vs. `6 s` for `ign`) to prevent a `Fixed Frame [odom] does not exist` error. Pass `use_rviz:=false` if you only want the Gazebo GUI.

#### Part 1 — Option B: Spawn Robot in `big_home.world` (Ignition Gazebo Fortress + RViz)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign
```

#### Part 1 — Option C: Spawn Robot in `big_home.world` (Modern Gazebo Gz Sim + RViz)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=gz
```

#### Part 2 — Spawn Inside a Specific Room (`spawn_x` / `spawn_y` / `spawn_yaw` / `gui` / `use_rviz`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign spawn_x:=-7.0 spawn_y:=6.5 spawn_yaw:=0.0 gui:=true use_rviz:=true safety_zone:=none
```

| Launch Argument | Default | Supported Values | Effect |
| :--- | :--- | :--- | :--- |
| `sim` | `classic` | `classic`, `ign`, `gz` | Selects Gazebo 11 Classic, Ignition Fortress, or Modern Gz Sim |
| `world` | `big_home` | `big_home` or path | World SDF loaded inside Gazebo |
| `spawn_x`, `spawn_y`, `spawn_yaw` | `0.0, 0.0, 0.0` | float (`m`, `rad`) | Starting pose in any room of `big_home.world` |
| `gui` / `use_rviz` | `true` / `true` | `true`, `false` | Show/hide Gazebo GUI window or RViz2 |
| `safety_zone` | `none` | `none`, `py`, `cpp` | Optional LiDAR obstacle stop/slowdown zone |

> [!NOTE]
> **Self-Contained Models & `charging_dock` Visuals:**
> The cloned `mobile_robot_multimap/{worlds,models}/` directory ships the oak trim walls, grass lawn, wood floor, 68 AWS furniture props, and the AprilTag `36h11` ID=0 `charging_dock` without broken relative asset paths.

> [!TIP]
> **First Gazebo Launch Slowness or Grey Screen:**
> Ignition/Classic downloads or caches GPU shaders on first boot (`10–25 s`). Always verify controllers loaded cleanly (`ros2 control list_controllers` shows `diff_drive_controller[active]`) before sending goals.

---

## <a id="milestone-2-per-room-solid-obstacle-maps-0025-mpx-amcl-config--room-by-room-slam-guide"></a>Milestone 2: Per-Room Solid-Obstacle Maps (`0.025 m/px`), AMCL Config & Room-by-Room SLAM Guide

* **Package**: `mobile_robot_multimap` & `mobile_robot_mapping`
* **Features**: Step-by-step room-by-room `slam_toolbox` mapping guide + 8 high-resolution `0.025 m/px` room `.yaml`/`.pgm` maps (`hall` through `kitchen`) and dedicated `multimap_amcl.yaml` tuning.

```mermaid
flowchart TD
    GazeboWorld["Room Spawn (spawn_x, spawn_y)"] --> SlamToolbox["slam_toolbox (async_slam_toolbox_node)"]
    SlamToolbox --> SavedMaps["8 Tight Room Maps (hall_map .. kitchen_map .yaml/.pgm)"]
    SavedMaps --> MapServer["nav2_map_server + multimap_amcl.yaml"]
```

### Step 2.1: Create Dedicated Workshop 4 AMCL Config (`config/multimap_amcl.yaml`)

Dedicated AMCL localization configuration stored inside `mobile_robot_multimap/config/multimap_amcl.yaml` and tuned for Workshop 4's `0.025 m/px` per-room occupancy grids.

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config/multimap_amcl.yaml
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config/multimap_amcl.yaml
```

Paste and save:

```yaml
# ==============================================================================
# Workshop 4 AMCL Particle Filter Configuration (0.025 m/px Per-Room Maps)
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# ==============================================================================

amcl:
  ros__parameters:
    use_sim_time: True
    alpha1: 0.12
    alpha2: 0.08
    alpha3: 0.05
    alpha4: 0.05
    base_frame_id: "base_footprint"
    beam_skip_distance: 0.5
    beam_skip_error_threshold: 0.9
    beam_skip_threshold: 0.3
    do_beamskip: false
    global_frame_id: "map"
    lambda_short: 0.1
    laser_likelihood_max_dist: 2.0
    laser_max_range: 12.0
    laser_min_range: 0.15
    laser_model_type: "likelihood_field"
    max_beams: 120
    max_particles: 3000
    min_particles: 500
    odom_frame_id: "odom"
    pf_err: 0.02
    pf_z: 0.99
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    resample_interval: 1
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    save_pose_rate: 2.0
    sigma_hit: 0.10
    tf_broadcast: true
    transform_tolerance: 0.5
    update_min_a: 0.02
    update_min_d: 0.02
    z_hit: 0.90
    z_max: 0.05
    z_rand: 0.05
    z_short: 0.05
    scan_topic: /scan
    set_initial_pose: true
    always_reset_initial_pose: true
    initial_pose:
      x: 0.0
      y: 0.0
      z: 0.0
      yaw: 0.0
```

### Step 2.2: Obtain & Inspect Per-Room Occupancy Grids (`0.025 m/px`)

For the 8 room maps (`hall_map`, `bedroom_1_map`, `bathroom_map`, `bedroom_2_map`, `study_map`, `bedroom_3_map`, `dining_room_map`, `kitchen_map`), choose **either**:
- **Option A (Recommended for Learning — Manual SLAM):** Map each of the 8 rooms one-by-one using `slam_toolbox` + `map_saver_cli` by following **Step 2.3** below.
- **Option B (Quick Start for Copy-Paste Builders / Pre-Mapped Fallback):** If you already cloned the full repository in *Installation & Workspace Setup*, `maps/` is already present. Otherwise (for copy-paste builders, or if your manual SLAM maps had drift/gaps), extract ONLY [`maps/`](https://github.com/rahul-r-joshua/ROS2-MultiMap-Navigation-Masterclass/tree/main/src/mobile_robot_multimap/maps) directly from our GitHub repo (no temp clone or `.git` folder):
```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap
curl -sL https://github.com/rahul-r-joshua/ROS2-MultiMap-Navigation-Masterclass/archive/refs/heads/main.tar.gz \
  | tar -xz --strip-components=3 -C ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap \
      ROS2-MultiMap-Navigation-Masterclass-main/src/mobile_robot_multimap/maps
```

Once your maps are saved or copied into `maps/`, verify all 16 files (`8 × .pgm` + `8 × .yaml`):
```bash
ls -lh ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/maps/*_map.*
```
```bash
head -n 6 ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/maps/hall_map.yaml
```
> [!NOTE]
> **Copy-Paste Builders:** If you added `install(DIRECTORY launch worlds models ...)` in **Step 1.3**, expand that line in `src/mobile_robot_multimap/CMakeLists.txt` to include `config` and `maps` (`install(DIRECTORY launch worlds models config maps DESTINATION share/${PROJECT_NAME})`) and run `colcon build --packages-select mobile_robot_multimap --symlink-install --parallel-workers 2`.

### Step 2.3: Room-by-Room Manual SLAM Mapping Guide (`slam_toolbox`)

When mapping manually with `slam_toolbox`, you run **separate single-room SLAM sessions** (one room at a time, NOT one continuous drive through all 8 rooms). In each session:
1. Spawn the robot inside **that target room** with `use_rviz:=true` so RViz2 opens and lets you watch the live `/map`.
2. Launch `slam_toolbox` (`slam.launch.py`) and add the **`Map`** display (`/map`, `Durability Policy: Transient Local`) in RViz2.
3. Teleoperate **only inside that room** plus `~0.65 m` across its doorway threshold (the wormhole overlap zone), then save with `map_saver_cli`.
4. Rebuild with `colcon build --packages-select mobile_robot_multimap --symlink-install` after adding or updating `.yaml`/`.pgm` map files.

#### How to Find `spawn_x` and `spawn_y` for Any Room
You do **not** have to guess room coordinates—get `(spawn_x, spawn_y)` using any of these 3 methods:
1. **From the SQLite database / `wormhole_recorder` *(after Milestone 3–4 + Step 6.2, or immediately on a full-repo clone)*:** Check the `rooms` bounds (`xmin, xmax, ymin, ymax`) or run `ros2 run mobile_robot_multimap wormhole_recorder list` — each room center is `((xmin + xmax) / 2, (ymin + ymax) / 2)`.
2. **From Gazebo / Ignition GUI:** Click the floor or a prop inside that room and read its `X, Y` pose in the Entity Tree / Transform panel.
3. **From the `big_home.world` Room Reference Table:**

| Room Name | `X` Bounds | `Y` Bounds | `spawn_x` | `spawn_y` | Output Map Name |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `hall` | `-6.0 .. +6.0` | `-4.0 .. +4.0` | `0.0` | `0.0` | `hall_map` |
| `bedroom_1` | `-12.0 .. -2.0` | `+4.0 .. +9.0` | `-7.0` | `6.5` | `bedroom_1_map` |
| `bathroom` | `-2.0 .. +2.0` | `+4.0 .. +9.0` | `0.0` | `6.5` | `bathroom_map` |
| `bedroom_2` | `+2.0 .. +12.0` | `+4.0 .. +9.0` | `7.0` | `6.5` | `bedroom_2_map` |
| `study` | `-12.0 .. -6.0` | `-4.0 .. +4.0` | `-9.0` | `0.0` | `study_map` |
| `bedroom_3` | `-12.0 .. -2.0` | `-9.0 .. -4.0` | `-7.0` | `-6.5` | `bedroom_3_map` |
| `dining_room` | `-2.0 .. +6.0` | `-9.0 .. -4.0` | `2.0` | `-6.5` | `dining_room_map` |
| `kitchen` | `+6.0 .. +12.0` | `-9.0 .. +4.0` | `9.0` | `-2.5` | `kitchen_map` |

#### Terminal 1 — Spawn Inside the Room You Want to Map (`use_rviz:=true` Required to View Live Map)

Pick **one** room command below (each opens Gazebo + RViz2):

*Room 1 — `hall`:*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign spawn_x:=0.0 spawn_y:=0.0 use_rviz:=true
```
*Room 2 — `bedroom_1`:*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign spawn_x:=-7.0 spawn_y:=6.5 use_rviz:=true
```
*Room 3 — `bathroom`:*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign spawn_x:=0.0 spawn_y:=6.5 use_rviz:=true
```
*Room 4 — `bedroom_2`:*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign spawn_x:=7.0 spawn_y:=6.5 use_rviz:=true
```
*Room 5 — `study`:*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign spawn_x:=-9.0 spawn_y:=0.0 use_rviz:=true
```
*Room 6 — `bedroom_3`:*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign spawn_x:=-7.0 spawn_y:=-6.5 use_rviz:=true
```
*Room 7 — `dining_room`:*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign spawn_x:=2.0 spawn_y:=-6.5 use_rviz:=true
```
*Room 8 — `kitchen`:*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign spawn_x:=9.0 spawn_y:=-2.5 use_rviz:=true
```

#### Terminal 2 — Launch `slam_toolbox` Online Async Mapping + View `/map` in RViz
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_mapping slam.launch.py
```
> [!NOTE]
> **Manual SLAM Resolution (`0.05` vs `0.025 m/px`):** `mobile_robot_mapping`'s default `mapper_params_online_async.yaml` uses `resolution: 0.05`. If you want `0.025 m/px` during manual SLAM, copy `src/mobile_robot_mapping/config/mapper_params_online_async.yaml` to `src/mobile_robot_multimap/config/mapper_params_0025.yaml`, change `resolution: 0.025`, and launch `ros2 launch mobile_robot_mapping slam.launch.py params_file:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config/mapper_params_0025.yaml`.

In the RViz2 window opened by Terminal 1:
1. Under **Global Options**, change **Fixed Frame** from `odom` to `map`.
2. Click **Add** ➔ **By topic** ➔ `/map` ➔ **Map** ➔ expand **Topic** and set **Durability Policy** to `Transient Local`.

#### Terminal 3 — Teleoperate Slowly Inside ONLY That Room & Door Thresholds
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/key_vel
```
- Press `x` until linear speed is `~0.20–0.25 m/s`, `i` forward, `j`/`l` turn, `k` stop.
- Drive smoothly inside the room walls and just up to the doorway threshold (do NOT drive far into neighboring rooms, and NEVER bump walls/beds — collisions slip wheels and create double walls!).
- Do one slow `360°` turn in the room center so `slam_toolbox` snaps crisp single-line walls.

#### Terminal 4 — Save the Room Map into `mobile_robot_multimap/maps/` After Full Coverage
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/maps/bedroom_1_map --ros-args -p use_sim_time:=true
```
*(Replace `bedroom_1_map` with the target room's `<room>_map` name from the table above.)*

> [!IMPORTANT]
> **Manual SLAM Map Origin vs. `wormholes_seed.sql` Coordinates:**
> When you spawn inside a non-`(0, 0)` room (e.g., `bedroom_1` at `spawn_x=-7.0, spawn_y=6.5`), `slam_toolbox` starts its local map frame at `(0, 0)` instead of Gazebo world coordinates.
> - If you plan to use **Milestone 3's default `wormholes_seed.sql`** coordinates (which are world-aligned), shift the saved `<room>_map.yaml`'s `origin: [ox, oy, 0.0]` to `[ox + spawn_x, oy + spawn_y, 0.0]`.
> - Otherwise, record room-local `wormholes` (`entry_x/y` in `from_map`, `target_x/y` in `to_map`) and `locations` in `wormholes.db` for your custom maps.

#### Terminal 5 (Optional — Requires Milestone 3–4 + Step 6.2 or Full-Repo Clone) — Record Room & Doorway Wormhole into SQLite While Standing in the Doorway
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py record-wormhole hall bedroom_1 --entry-x -4.0 --entry-y 4.0 --entry-yaw 1.57 --bidirectional
```

> [!NOTE]
> **Why Does the LiDAR Scan Slightly Twist During Fast Rotation in RViz?**
> In `mobile_robot_gazebo.xacro`, the 2D LiDAR sweeps sequentially at **`10 Hz`** while odometry/TF updates at **`50 Hz`**, and `multimap_amcl.yaml` sets `update_min_a: 0.02` rad with `transform_tolerance: 0.5`. Without scan deskewing, rays taken earlier vs. later in a turn lag by a couple degrees, and 4WD skid-steer wheel scrub introduces brief angular slip until AMCL updates. **If the red/rainbow `/scan` points snap right back onto the walls when stopped, everything is working normally — do NOT over-tune `alpha1`/`alpha2`.**

> [!WARNING]
> **Common Milestone 2 Mapping Mistakes to Avoid:**
> - **Solid Furniture / Center-of-Bed Obstacles:** Pre-mapped repository maps fill 3D furniture footprints (`Bed`, `Sofa`, `DiningTable`, `Fridge`, etc.) solid so Nav2 never plans through the middle of a bed. If mapping manually with `slam_toolbox`, scan the perimeter slowly; if obstacles look hollow inside, increase obstacle inflation or paint solid interior footprints.
> - **Double Walls / Smudged Maps:** Never bump walls or beds during `slam_toolbox` mapping (wheel skid ruins `/odom` yaw).

---

## <a id="milestone-3-sqlite-wormhole-schema-semantic-locations-c-db-library--python-db-module"></a>Milestone 3: SQLite Wormhole Schema, Semantic Locations, C++ DB Library & Python DB Module

* **Package**: `mobile_robot_multimap`
* **Features**: Relational SQLite schema (`rooms`, `wormholes`, `locations`, `zones`), seeded 9 doorways / 18 directed edges + 13 semantic spots, C++ `WormholeDatabase` (`Dijkstra`), Python `wormhole_db.py`, and interactive `wormhole_recorder` CLI (`C++` & `Python`).

```mermaid
flowchart TD
    SQLFiles["schema.sql + wormholes_seed.sql"] --> SQLiteBuild["sqlite3 wormholes.db"]
    SQLiteBuild --> DBLibs["C++ wormhole_db_lib + Python wormhole_db.py"]
    DBLibs --> DijkstraGraph["8-Room Dijkstra Graph + wormhole_recorder CLI"]
```

### Step 3.1: Create SQLite Schema (`database/schema.sql`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/schema.sql
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/schema.sql
```

Paste and save:

```sql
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
```

### Step 3.2: Create Seed Data SQL (`database/wormholes_seed.sql`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes_seed.sql
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes_seed.sql
```

Paste and save:

```sql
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
```

#### Build (or Rebuild Cleanly) `database/wormholes.db` from `schema.sql` & `wormholes_seed.sql`
- **Cloned from Git or ran `./scripts/setup_and_build.sh`?** `src/mobile_robot_multimap/database/wormholes.db` is **already built** and symlinked into `install/mobile_robot_multimap/share/mobile_robot_multimap/database/wormholes.db`.
- **Creating from scratch (after saving `schema.sql` & `wormholes_seed.sql`) or resetting back to defaults?** Run `sqlite3` (or Python's built-in `sqlite3` module if the `sqlite3` CLI is not installed), then run `colcon build --symlink-install`:
```bash
cd ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database
sqlite3 wormholes.db < schema.sql
sqlite3 wormholes.db < wormholes_seed.sql
```
*(Fallback if `sqlite3: command not found` — uses Python's built-in `sqlite3` module):*
```bash
cd ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database
python3 -c "$(printf '%s' \
  'import sqlite3; c=sqlite3.connect("wormholes.db"); ' \
  'c.executescript(open("schema.sql").read()); ' \
  'c.executescript(open("wormholes_seed.sql").read()); ' \
  'c.commit(); c.close()')"
```

### Step 3.3: Create C++ `WormholeDatabase` Header (`include/mobile_robot_multimap/wormhole_db.hpp`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/wormhole_db.hpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/wormhole_db.hpp
```

Paste and save:

```cpp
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
```

### Step 3.4: Create C++ `WormholeDatabase` Implementation & Dijkstra (`src/wormhole_db.cpp`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/wormhole_db.cpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/wormhole_db.cpp
```

Paste and save:

```cpp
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
```

### Step 3.5a: Create Python Package Init (`mobile_robot_multimap/__init__.py`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/__init__.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/__init__.py
```

Paste and save:

```python
"""Workshop 4: Multi-Map Navigation Python package (SQLite DB + RViz Helpers)."""
```

### Step 3.5b: Create Modular Python `WormholeDatabase` & Dijkstra Module (`mobile_robot_multimap/wormhole_db.py`)

Clean Python counterpart of `wormhole_db.hpp`/`wormhole_db.cpp` — keeps database/Dijkstra logic completely separate from the ROS 2 node script.

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/wormhole_db.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/wormhole_db.py
```

Paste and save:

```python
"""
================================================================================
SQLite Wormhole, Semantic Location & Distance-Weighted Dijkstra Database API
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
================================================================================
"""

import collections
import heapq
import json
import math
import sqlite3
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple


@dataclass
class RoomInfo:
    name: str
    label: str
    map_yaml: str
    spawn_x: float
    spawn_y: float
    xmin: float
    xmax: float
    ymin: float
    ymax: float


@dataclass
class WormholeEdge:
    edge_id: int
    from_map: str
    to_map: str
    entry_x: float
    entry_y: float
    entry_yaw: float
    target_x: float
    target_y: float
    target_yaw: float
    overlap_radius: float
    is_open: bool = True


@dataclass
class LocationInfo:
    name: str
    room_name: str
    x: float
    y: float
    yaw: float
    description: str


@dataclass
class ZoneInfo:
    name: str
    room_name: str
    zone_type: str
    vertices: List[Tuple[float, float]]
    speed_limit: float = 0.18
    enabled: bool = True


class WormholeDatabase:
    def __init__(self, db_path: str):
        self.db_path = db_path
        self.last_error = ""
        try:
            conn = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
            conn.close()
            self.open_ok = True
        except sqlite3.Error as exc:
            self.last_error = str(exc)
            self.open_ok = False

    def _connect_ro(self) -> sqlite3.Connection:
        return sqlite3.connect(f"file:{self.db_path}?mode=ro", uri=True)

    def room_exists(self, room_name: str) -> bool:
        return self.get_room_map_yaml(room_name) is not None

    def get_room_map_yaml(self, room_name: str) -> Optional[str]:
        info = self.get_room_info(room_name)
        return info.map_yaml if info else None

    def get_room_info(self, room_name: str) -> Optional[RoomInfo]:
        with self._connect_ro() as conn:
            r = conn.execute(
                "SELECT name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax "
                "FROM rooms WHERE name = ? LIMIT 1;",
                (room_name,),
            ).fetchone()
        if not r:
            return None
        return RoomInfo(r[0], r[1], r[2], float(r[3]), float(r[4]), float(r[5]), float(r[6]), float(r[7]), float(r[8]))

    def get_all_rooms(self) -> List[RoomInfo]:
        with self._connect_ro() as conn:
            rows = conn.execute(
                "SELECT name, label, map_yaml, spawn_x, spawn_y, xmin, xmax, ymin, ymax FROM rooms;"
            ).fetchall()
        return [
            RoomInfo(r[0], r[1], r[2], float(r[3]), float(r[4]), float(r[5]), float(r[6]), float(r[7]), float(r[8]))
            for r in rows
        ]

    def find_room_at_point(self, x: float, y: float) -> Optional[str]:
        for r in self.get_all_rooms():
            if r.xmin <= x <= r.xmax and r.ymin <= y <= r.ymax:
                return r.name
        return None

    def get_location(self, name: str) -> Optional[LocationInfo]:
        with self._connect_ro() as conn:
            row = conn.execute(
                "SELECT name, room_name, x, y, yaw, description FROM locations WHERE name = ? LIMIT 1;",
                (name,),
            ).fetchone()
        return (
            LocationInfo(row[0], row[1], float(row[2]), float(row[3]), float(row[4]), row[5] or "")
            if row
            else None
        )

    def get_all_locations(self) -> List[LocationInfo]:
        with self._connect_ro() as conn:
            rows = conn.execute(
                "SELECT name, room_name, x, y, yaw, description FROM locations;"
            ).fetchall()
        return [
            LocationInfo(r[0], r[1], float(r[2]), float(r[3]), float(r[4]), r[5] or "")
            for r in rows
        ]

    def get_all_edges(self, only_open: bool = False) -> List[WormholeEdge]:
        q = (
            "SELECT id, from_map, to_map, entry_x, entry_y, entry_yaw, "
            "target_x, target_y, target_yaw, overlap_radius, is_open FROM wormholes"
        )
        if only_open:
            q += " WHERE is_open = 1"
        q += ";"
        with self._connect_ro() as conn:
            rows = conn.execute(q).fetchall()
        return [
            WormholeEdge(
                r[0], r[1], r[2],
                float(r[3]), float(r[4]), float(r[5]),
                float(r[6]), float(r[7]), float(r[8]),
                float(r[9]), bool(r[10]),
            )
            for r in rows
        ]

    def set_wormhole_open(
        self, from_map: str, to_map: str, is_open: bool, bidirectional: bool
    ) -> Tuple[bool, str]:
        try:
            with sqlite3.connect(self.db_path) as conn:
                if bidirectional:
                    cur = conn.execute(
                        "UPDATE wormholes SET is_open = ? "
                        "WHERE (from_map = ? AND to_map = ?) OR (from_map = ? AND to_map = ?);",
                        (1 if is_open else 0, from_map, to_map, to_map, from_map),
                    )
                else:
                    cur = conn.execute(
                        "UPDATE wormholes SET is_open = ? WHERE from_map = ? AND to_map = ?;",
                        (1 if is_open else 0, from_map, to_map),
                    )
                conn.commit()
                if cur.rowcount == 0:
                    return False, f"No matching wormhole between '{from_map}' and '{to_map}'"
                return True, f"Updated '{from_map} -> {to_map}' is_open={is_open}"
        except sqlite3.Error as exc:
            return False, str(exc)

    def reset_all_doors_open(self) -> bool:
        try:
            with sqlite3.connect(self.db_path) as conn:
                conn.execute("UPDATE wormholes SET is_open = 1;")
                conn.commit()
            return True
        except sqlite3.Error as exc:
            self.last_error = str(exc)
            return False

    def reset_default_zones(self) -> bool:
        try:
            with sqlite3.connect(self.db_path) as conn:
                conn.execute("DELETE FROM zones WHERE name NOT IN ('hall_wet_floor', 'hall_caution_zone');")
                conn.execute("UPDATE zones SET enabled = 0 WHERE name IN ('hall_wet_floor', 'hall_caution_zone');")
                conn.commit()
            return True
        except sqlite3.Error as exc:
            self.last_error = str(exc)
            return False

    def find_shortest_path(
        self,
        from_map: str,
        to_map: str,
        start_x: float,
        start_y: float,
        goal_x: float,
        goal_y: float,
        only_open: bool = True,
    ) -> Tuple[List[WormholeEdge], float]:
        if from_map == to_map:
            return [], math.hypot(goal_x - start_x, goal_y - start_y)

        adj: Dict[str, List[WormholeEdge]] = collections.defaultdict(list)
        for e in self.get_all_edges(only_open=only_open):
            adj[e.from_map].append(e)

        pq: List[Tuple[float, str, float, float]] = [(0.0, from_map, start_x, start_y)]
        best_cost: Dict[str, float] = {from_map: 0.0}
        parent_edge: Dict[str, WormholeEdge] = {}
        best_goal_total = float("inf")
        door_penalty = 0.5

        while pq:
            cost, room, px, py = heapq.heappop(pq)
            if cost > best_cost.get(room, float("inf")) + 1e-6:
                continue
            if room == to_map:
                best_goal_total = cost + math.hypot(goal_x - px, goal_y - py)
                break
            for e in adj.get(room, []):
                next_cost = cost + math.hypot(e.entry_x - px, e.entry_y - py) + door_penalty
                if next_cost < best_cost.get(e.to_map, float("inf")):
                    best_cost[e.to_map] = next_cost
                    parent_edge[e.to_map] = e
                    heapq.heappush(pq, (next_cost, e.to_map, e.target_x, e.target_y))

        if not math.isfinite(best_goal_total):
            return [], float("inf")

        path: List[WormholeEdge] = []
        cur = to_map
        while cur != from_map:
            edge = parent_edge[cur]
            path.append(edge)
            cur = edge.from_map
        path.reverse()
        return path, best_goal_total

    @staticmethod
    def point_in_polygon(x: float, y: float, poly: List[Tuple[float, float]]) -> bool:
        if len(poly) < 3:
            return False
        inside = False
        j = len(poly) - 1
        for i, (xi, yi) in enumerate(poly):
            xj, yj = poly[j]
            if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi):
                inside = not inside
            j = i
        return inside

    def get_all_zones(self, only_enabled: bool = False) -> List[ZoneInfo]:
        q = "SELECT name, room_name, zone_type, polygon_json, speed_limit, enabled FROM zones"
        if only_enabled:
            q += " WHERE enabled = 1"
        q += ";"
        with self._connect_ro() as conn:
            rows = conn.execute(q).fetchall()
        out: List[ZoneInfo] = []
        for r in rows:
            raw_pts = json.loads(r[3] or "[]")
            pts = [(float(p[0]), float(p[1])) for p in raw_pts if len(p) >= 2]
            out.append(ZoneInfo(r[0], r[1], r[2], pts, float(r[4]), bool(r[5])))
        return out

    def get_zone(self, name: str) -> Optional[ZoneInfo]:
        for z in self.get_all_zones(only_enabled=False):
            if z.name == name:
                return z
        return None

    def upsert_zone(self, zone: ZoneInfo) -> Tuple[bool, str]:
        try:
            poly_json = json.dumps([[round(x, 3), round(y, 3)] for x, y in zone.vertices])
            with sqlite3.connect(self.db_path) as conn:
                conn.execute(
                    "INSERT OR REPLACE INTO zones (name, room_name, zone_type, polygon_json, speed_limit, enabled) "
                    "VALUES (?, ?, ?, ?, ?, ?);",
                    (zone.name, zone.room_name, zone.zone_type, poly_json, float(zone.speed_limit), 1 if zone.enabled else 0),
                )
                conn.commit()
            return True, f"Saved zone '{zone.name}' ({zone.zone_type}) in '{zone.room_name}' enabled={zone.enabled}"
        except sqlite3.Error as exc:
            return False, str(exc)

    def set_zone_enabled(self, name: str, enabled: bool) -> Tuple[bool, str]:
        try:
            with sqlite3.connect(self.db_path) as conn:
                cur = conn.execute("UPDATE zones SET enabled = ? WHERE name = ?;", (1 if enabled else 0, name))
                conn.commit()
                if cur.rowcount == 0:
                    return False, f"No zone named '{name}' found"
            return True, f"Zone '{name}' enabled={enabled}"
        except sqlite3.Error as exc:
            return False, str(exc)

    def remove_zone(self, name: str) -> Tuple[bool, str]:
        try:
            with sqlite3.connect(self.db_path) as conn:
                cur = conn.execute("DELETE FROM zones WHERE name = ?;", (name,))
                conn.commit()
                if cur.rowcount == 0:
                    return False, f"No zone named '{name}' found"
            return True, f"Removed zone '{name}'"
        except sqlite3.Error as exc:
            return False, str(exc)
```

### Step 3.5c: Create Modular Python RViz Markers & Door Barrier Cloud Module (`mobile_robot_multimap/rviz_markers.py`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/rviz_markers.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/rviz_markers.py
```

Paste and save:

```python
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
```

### Step 3.6: Create Interactive Wormhole & Location Recorder Tool — Python (`scripts/wormhole_recorder.py`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/wormhole_recorder.py
chmod +x ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/wormhole_recorder.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/wormhole_recorder.py
```

Paste and save:

```python
#!/usr/bin/env python3
"""
================================================================================
Workshop 4: Interactive Wormhole, Location & Zone Recorder CLI Tool (Python)
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Records new rooms, doorway wormholes (from live TF or RViz /clicked_point),
named semantic locations, or toggles dynamic door/zone states in wormholes.db.
================================================================================
"""

import argparse
import math
import os
import sqlite3
import sys

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PointStamped
from mobile_robot_msgs.srv import ProbeDoor, SetWormholeState, SetZone
from mobile_robot_multimap.wormhole_db import WormholeDatabase
from tf2_ros import Buffer, TransformException, TransformListener


def default_db_path() -> str:
    try:
        return os.path.join(get_package_share_directory("mobile_robot_multimap"), "database", "wormholes.db")
    except Exception:
        for rel in ("src/mobile_robot_multimap/database/wormholes.db", "database/wormholes.db"):
            if os.path.isfile(rel):
                return os.path.abspath(rel)
        return os.path.expanduser(
            "~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db"
        )


def capture_live_pose(use_clicked_point: bool = False):
    rclpy.init()
    node = Node("wormhole_recorder")
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    if use_clicked_point:
        result = []
        node.create_subscription(PointStamped, "/clicked_point", lambda m: result.append(m), 10)
        node.get_logger().info("Waiting for RViz 'Publish Point' click on /clicked_point...")
        while rclpy.ok() and not result:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if not result:
            return None
        pt = result[0].point
        return float(pt.x), float(pt.y), 0.0

    node.get_logger().info("Reading live robot pose (map -> base_footprint)...")
    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            q = tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            x, y = float(tf.transform.translation.x), float(tf.transform.translation.y)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            return x, y, yaw
        except TransformException:
            pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return None


def main():
    parser = argparse.ArgumentParser(description="Workshop 4 SQLite Wormhole & Location Recorder")
    parser.add_argument("--db", default=default_db_path(), help="Path to wormholes.db")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="List rooms, wormholes, and semantic locations")

    p_room = sub.add_parser("add-room", help="Register a room in rooms table")
    p_room.add_argument("name")
    p_room.add_argument("map_yaml")
    p_room.add_argument("--label", default="")
    p_room.add_argument("--spawn", nargs=2, type=float, default=[0.0, 0.0])

    p_wh = sub.add_parser("record-wormhole", help="Record a doorway wormhole from live TF or RViz click")
    p_wh.add_argument("from_map")
    p_wh.add_argument("to_map")
    p_wh.add_argument("--click", action="store_true", help="Wait for RViz /clicked_point instead of live TF")
    p_wh.add_argument("--coords", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="Explicit coordinates")
    p_wh.add_argument("--entry-x", type=float, default=None, help="Explicit entry X coordinate")
    p_wh.add_argument("--entry-y", type=float, default=None, help="Explicit entry Y coordinate")
    p_wh.add_argument("--entry-yaw", type=float, default=None, help="Explicit entry yaw (rad)")
    p_wh.add_argument("--bidirectional", action="store_true", default=True)
    p_wh.add_argument("--one-way", action="store_true", default=False)

    p_loc = sub.add_parser("record-location", help="Record a named semantic waypoint")
    p_loc.add_argument("name")
    p_loc.add_argument("room_name")
    p_loc.add_argument("--desc", default="")
    p_loc.add_argument("--click", action="store_true")
    p_loc.add_argument("--coords", nargs=3, type=float, metavar=("X", "Y", "YAW"))

    p_door = sub.add_parser("set-door", help="Open or close a doorway dynamically via /set_wormhole_state")
    p_door.add_argument("from_map")
    p_door.add_argument("to_map")
    p_door.add_argument("state", choices=["open", "closed"])

    p_probe = sub.add_parser("probe-door", help="Probe a doorway on LiDAR via /probe_door and auto-update DB")
    p_probe.add_argument("from_map")
    p_probe.add_argument("to_map")

    p_add_z = sub.add_parser("add-zone", help="Add or update a NO_GO or SLOW_ZONE polygon")
    p_add_z.add_argument("name")
    p_add_z.add_argument("room_name")
    p_add_z.add_argument("zone_type", choices=["NO_GO", "SLOW_ZONE"])
    p_add_z.add_argument("--poly", nargs="+", type=float, default=None, help="Flat list X1 Y1 X2 Y2 X3 Y3 ...")
    p_add_z.add_argument("--click", action="store_true", help="Trace polygon corners via RViz Publish Point (/clicked_point)")
    p_add_z.add_argument("--points", type=int, default=4, help="Number of corner clicks when --click is set (default: 4)")
    p_add_z.add_argument("--speed", type=float, default=0.18)
    p_add_z.add_argument("--disabled", action="store_true", default=False)

    p_set_z = sub.add_parser("set-zone", help="Enable or disable an existing semantic zone")
    p_set_z.add_argument("name")
    p_set_z.add_argument("state", choices=["enabled", "disabled"])

    p_rm_z = sub.add_parser("remove-zone", help="Remove a semantic zone")
    p_rm_z.add_argument("name")

    p_rm_room = sub.add_parser("remove-room", help="Remove a room from rooms table")
    p_rm_room.add_argument("name")

    p_rm_loc = sub.add_parser("remove-location", help="Remove a semantic location from locations table")
    p_rm_loc.add_argument("name")

    p_rm_wh = sub.add_parser("remove-wormhole", help="Remove doorway wormhole(s) between two rooms")
    p_rm_wh.add_argument("from_map")
    p_rm_wh.add_argument("to_map")

    args = parser.parse_args()

    if args.cmd == "list":
        with sqlite3.connect(args.db) as conn:
            print("=== ROOMS ===")
            for r in conn.execute("SELECT name, label, map_yaml FROM rooms;"):
                print(f"  {r[0]:15s} | {r[1]:22s} | {r[2]}")
            print("\n=== WORMHOLES ===")
            for w in conn.execute("SELECT id, from_map, to_map, entry_x, entry_y, is_open FROM wormholes;"):
                st = "OPEN" if w[5] else "CLOSED"
                print(f"  #{w[0]:2d} {w[1]:12s} -> {w[2]:12s} @ ({w[3]:6.2f}, {w[4]:6.2f}) [{st}]")
            print("\n=== SEMANTIC LOCATIONS ===")
            for l in conn.execute("SELECT name, room_name, x, y, description FROM locations;"):
                print(f"  {l[0]:16s} | {l[1]:12s} @ ({l[2]:6.2f}, {l[3]:6.2f}) | {l[4]}")
            print("\n=== SEMANTIC ZONES ===")
            for z in conn.execute("SELECT name, room_name, zone_type, speed_limit, enabled FROM zones;"):
                st = "ENABLED" if z[4] else "DISABLED"
                print(f"  {z[0]:18s} | {z[1]:12s} | {z[2]:9s} | limit={z[3]:.2f}m/s | [{st}]")
        return

    if args.cmd == "add-room":
        label = args.label or args.name.replace("_", " ").title()
        with sqlite3.connect(args.db) as conn:
            conn.execute(
                "INSERT OR REPLACE INTO rooms (name, label, map_yaml, spawn_x, spawn_y) VALUES (?, ?, ?, ?, ?);",
                (args.name, label, args.map_yaml, args.spawn[0], args.spawn[1]),
            )
            conn.commit()
        print(f"Saved room '{args.name}' ({args.map_yaml}) to {args.db}")
        return

    if args.cmd == "record-wormhole":
        if args.coords:
            pose = tuple(args.coords)
        elif args.entry_x is not None or args.entry_y is not None or args.entry_yaw is not None:
            pose = (
                float(args.entry_x if args.entry_x is not None else 0.0),
                float(args.entry_y if args.entry_y is not None else 0.0),
                float(args.entry_yaw if args.entry_yaw is not None else 0.0),
            )
        else:
            pose = capture_live_pose(args.click)
        if not pose:
            print("Failed to capture pose.", file=sys.stderr)
            sys.exit(1)
        x, y, yaw = pose
        bidir = args.bidirectional and (not args.one_way)
        with sqlite3.connect(args.db) as conn:
            conn.execute(
                "INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) "
                "VALUES (?, ?, ?, ?, ?, ?, ?, ?, 0.65, 1);",
                (args.from_map, args.to_map, x, y, yaw, x, y, yaw),
            )
            if bidir:
                rev_yaw = math.atan2(math.sin(yaw + math.pi), math.cos(yaw + math.pi))
                conn.execute(
                    "INSERT INTO wormholes (from_map, to_map, entry_x, entry_y, entry_yaw, target_x, target_y, target_yaw, overlap_radius, is_open) "
                    "VALUES (?, ?, ?, ?, ?, ?, ?, ?, 0.65, 1);",
                    (args.to_map, args.from_map, x, y, rev_yaw, x, y, rev_yaw),
                )
            conn.commit()
        print(f"Recorded wormhole {args.from_map} <-> {args.to_map} at ({x:.2f}, {y:.2f}, yaw={yaw:.2f})")
        return

    if args.cmd == "record-location":
        pose = tuple(args.coords) if args.coords else capture_live_pose(args.click)
        if not pose:
            print("Failed to capture pose.", file=sys.stderr)
            sys.exit(1)
        x, y, yaw = pose
        with sqlite3.connect(args.db) as conn:
            conn.execute(
                "INSERT OR REPLACE INTO locations (name, room_name, x, y, yaw, description) VALUES (?, ?, ?, ?, ?, ?);",
                (args.name, args.room_name, x, y, yaw, args.desc),
            )
            conn.commit()
        print(f"Recorded semantic location '{args.name}' in '{args.room_name}' at ({x:.2f}, {y:.2f})")
        return

    if args.cmd == "set-door":
        rclpy.init()
        node = Node("wormhole_door_client")
        cli = node.create_client(SetWormholeState, "/set_wormhole_state")
        if not cli.wait_for_service(timeout_sec=5.0):
            print("Error: /set_wormhole_state service unavailable.", file=sys.stderr)
            sys.exit(1)
        req = SetWormholeState.Request()
        req.from_map = args.from_map
        req.to_map = args.to_map
        req.is_open = (args.state == "open")
        req.bidirectional = True
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut)
        res = fut.result()
        print(f"Result: success={res.success} | {res.message}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if not res.success:
            sys.exit(1)
        return

    if args.cmd == "remove-room":
        with sqlite3.connect(args.db) as conn:
            cur = conn.execute("DELETE FROM rooms WHERE name = ?;", (args.name,))
            conn.commit()
        print(f"Removed room '{args.name}' (rows={cur.rowcount}) from {args.db}")
        return

    if args.cmd == "remove-location":
        with sqlite3.connect(args.db) as conn:
            cur = conn.execute("DELETE FROM locations WHERE name = ?;", (args.name,))
            conn.commit()
        print(f"Removed location '{args.name}' (rows={cur.rowcount}) from {args.db}")
        return

    if args.cmd == "remove-wormhole":
        with sqlite3.connect(args.db) as conn:
            cur = conn.execute(
                "DELETE FROM wormholes WHERE (from_map = ? AND to_map = ?) OR (from_map = ? AND to_map = ?);",
                (args.from_map, args.to_map, args.to_map, args.from_map),
            )
            conn.commit()
        print(f"Removed wormhole '{args.from_map} <-> {args.to_map}' (rows={cur.rowcount}) from {args.db}")
        return

    if args.cmd == "probe-door":
        rclpy.init()
        node = Node("wormhole_probe_client")
        cli = node.create_client(ProbeDoor, "/probe_door")
        if not cli.wait_for_service(timeout_sec=5.0):
            print("Error: /probe_door service unavailable.", file=sys.stderr)
            sys.exit(1)
        req = ProbeDoor.Request(from_map=args.from_map, to_map=args.to_map)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut)
        res = fut.result()
        print(f"Result: success={res.success} is_open={res.is_open} clearance={res.min_clearance:.2f}m | {res.message}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if not res.success:
            sys.exit(1)
        return

    if args.cmd in ("add-zone", "set-zone", "remove-zone"):
        import json as _json
        rclpy.init()
        node = Node("wormhole_zone_client")
        cli = node.create_client(SetZone, "/set_zone")
        if args.cmd == "add-zone":
            if args.click:
                target = max(3, int(args.points))
                pts = []
                def _on_pt(msg):
                    if len(pts) < target:
                        pts.append((float(msg.point.x), float(msg.point.y)))
                        print(f"  [{len(pts)}/{target}] Captured corner ({msg.point.x:.3f}, {msg.point.y:.3f})")
                node.create_subscription(PointStamped, "/clicked_point", _on_pt, 10)
                print(f"Click {target} polygon corners in RViz using 'Publish Point'...")
                while rclpy.ok() and len(pts) < target:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if len(pts) < 3:
                    node.destroy_node()
                    if rclpy.ok():
                        rclpy.shutdown()
                    sys.exit(1)
            else:
                if not args.poly or len(args.poly) < 6 or len(args.poly) % 2 != 0:
                    print("Error: --poly requires even number of floats (>= 6) or pass --click.", file=sys.stderr)
                    node.destroy_node()
                    if rclpy.ok():
                        rclpy.shutdown()
                    sys.exit(1)
                pts = [(args.poly[i], args.poly[i + 1]) for i in range(0, len(args.poly), 2)]
            live = cli.wait_for_service(timeout_sec=1.0)
            cx = sum(p[0] for p in pts) / len(pts)
            cy = sum(p[1] for p in pts) / len(pts)
            resolved_room = args.room_name
            db_obj = WormholeDatabase(args.db)
            detected = db_obj.find_room_at_point(cx, cy) if db_obj.open_ok else None
            if resolved_room.lower() in ("auto", "current"):
                resolved_room = detected or ""
                if resolved_room:
                    print(f"Auto-detected room '{resolved_room}' from polygon center ({cx:.2f}, {cy:.2f}).")
            elif args.click and detected and detected != resolved_room:
                print(
                    f"Note: Clicked points center ({cx:.2f}, {cy:.2f}) is inside '{detected}' "
                    f"(not '{resolved_room}') -> assigning zone to '{detected}'."
                )
                resolved_room = detected
            if live:
                req = SetZone.Request(
                    name=args.name, room_name=resolved_room, zone_type=args.zone_type,
                    vertices=[Point(x=float(px), y=float(py), z=0.0) for px, py in pts],
                    speed_limit=float(args.speed), enabled=(not args.disabled), remove=False,
                )
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(node, fut)
                res = fut.result()
                print(res.message)
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                sys.exit(0 if res.success else 1)
            with sqlite3.connect(args.db) as conn:
                conn.execute(
                    "INSERT OR REPLACE INTO zones (name, room_name, zone_type, polygon_json, speed_limit, enabled) "
                    "VALUES (?, ?, ?, ?, ?, ?);",
                    (args.name, resolved_room, args.zone_type, _json.dumps(pts), float(args.speed), 0 if args.disabled else 1),
                )
                conn.commit()
            print(f"Saved zone '{args.name}' ({args.zone_type}) to {args.db}")
        elif args.cmd == "set-zone":
            live = cli.wait_for_service(timeout_sec=1.0)
            en = (args.state == "enabled")
            if live:
                req = SetZone.Request(name=args.name, enabled=en, remove=False)
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(node, fut)
                res = fut.result()
                print(res.message)
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                sys.exit(0 if res.success else 1)
            with sqlite3.connect(args.db) as conn:
                cur = conn.execute("UPDATE zones SET enabled = ? WHERE name = ?;", (1 if en else 0, args.name))
                conn.commit()
                if cur.rowcount == 0:
                    print(f"No zone named '{args.name}' found", file=sys.stderr)
                    sys.exit(1)
            print(f"Updated zone '{args.name}' enabled={en} in {args.db}")
        else:
            live = cli.wait_for_service(timeout_sec=1.0)
            if live:
                req = SetZone.Request(name=args.name, remove=True)
                fut = cli.call_async(req)
                rclpy.spin_until_future_complete(node, fut)
                res = fut.result()
                print(res.message)
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
                sys.exit(0 if res.success else 1)
            with sqlite3.connect(args.db) as conn:
                cur = conn.execute("DELETE FROM zones WHERE name = ?;", (args.name,))
                conn.commit()
                if cur.rowcount == 0:
                    print(f"No zone named '{args.name}' found", file=sys.stderr)
                    sys.exit(1)
            print(f"Removed zone '{args.name}' from {args.db}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
```

### Step 3.6b: Create Interactive Wormhole & Location Recorder Header — C++ (`include/mobile_robot_multimap/wormhole_recorder.hpp`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/wormhole_recorder.hpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/wormhole_recorder.hpp
```

Paste and save:

```cpp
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
```

### Step 3.6c: Create Interactive Wormhole & Location Recorder Node — C++ (`src/wormhole_recorder.cpp`)

Zero-Python C++ companion to `wormhole_recorder.py` supporting `list`, `add-room`, `record-wormhole` (`--click` / live TF), `record-location`, and `set-door`.

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/wormhole_recorder.cpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/wormhole_recorder.cpp
```

Paste and save:

```cpp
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
```

### ⚡ MILESTONE 3 VERIFICATION

> [!NOTE]
> **Why `ros2 run mobile_robot_multimap wormhole_recorder` Runs After Milestone 6 (Step C):**
> `wormhole_recorder` (both C++ and Python) imports `SetWormholeState`, `ProbeDoor`, and `SetZone` from `mobile_robot_msgs` (created in **Milestone 4**) and is compiled/installed by the full `CMakeLists.txt` & `package.xml` in **Step 6.2–6.3**.
> - Verify your newly built **`wormholes.db`** and **Dijkstra graph router** directly right here (works immediately for both scratch builders and full-repo clones, without needing `sqlite3` CLI or `colcon build` yet).
> - Run the full `ros2 run mobile_robot_multimap wormhole_recorder` CLI tests in **Milestone 6 Verification → Step C** right after building `mobile_robot_msgs` + `mobile_robot_multimap`.

#### 1. Verify Seeded `wormholes.db` Counts (`rooms=8`, `wormholes=18`, `locations=13`, `zones=2`)
```bash
DB=~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db
python3 -c "$(printf '%s' \
  'import sqlite3,sys; c=sqlite3.connect(sys.argv[1]); ' \
  'print({t:c.execute(f"SELECT COUNT(*) FROM {t}").fetchone()[0] ' \
  'for t in ("rooms","wormholes","locations","zones")})')" "$DB"
```

#### 2. Verify Python `WormholeDatabase` & Dijkstra Shortest Path (`bedroom_1 -> kitchen`)
```bash
DB=~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db
PKG=~/ros2_multimap_navigation_ws/src/mobile_robot_multimap
PYTHONPATH="$PKG" python3 -c "$(printf '%s' \
  'import sys; from mobile_robot_multimap.wormhole_db import WormholeDatabase; ' \
  'db=WormholeDatabase(sys.argv[1]); ' \
  'p,d=db.find_shortest_path("bedroom_1","kitchen",-7.0,6.5,9.0,-2.5); ' \
  'print("Route:",[(e.from_map,e.to_map) for e in p],round(d,2))')" "$DB"
```

> [!TIP]
> **How Distance-Weighted Dijkstra Routing Works in `WormholeDatabase`:**
> Even if two doorways connect the same pair of rooms (or alternate cycles exist like `hall -> bedroom_3 -> dining_room -> kitchen`), `findShortestPath()` computes the exact Euclidean cost from the robot's current `(x, y)` through open doorways `entry -> target` to the goal pose—picking the shorter open route every time.

---

## <a id="milestone-4-custom-multi-map-patrol-door--battery-interfaces-mobile_robot_msgs"></a>Milestone 4: Custom Multi-Map, Patrol, Door & Battery Interfaces (`mobile_robot_msgs`)

* **Package**: `mobile_robot_msgs`
* **Features**: Custom ROS 2 IDL definitions: `MultiMapNavigate.action` (`force_goal`), `PatrolRooms.action`, `SetWormholeState.srv`, `ProbeDoor.srv`, `SetZone.srv`, `SetBattery.srv`, `SetRobotMode.srv`, and `RobotStatus.msg`.

```mermaid
flowchart TD
    Actions["MultiMapNavigate.action + PatrolRooms.action"] --> MsgPkg["mobile_robot_msgs ROSIDL Build"]
    Services["SetWormholeState + ProbeDoor + SetZone + SetBattery + SetRobotMode"] --> MsgPkg
    Telemetry["RobotStatus.msg"] --> MsgPkg
```

### Step 4.1: Create `MultiMapNavigate.action`

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/action
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/action/MultiMapNavigate.action
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/action/MultiMapNavigate.action
```

Paste and save:

```text
# Goal: Target either by semantic location name OR by target_map + target_pose
geometry_msgs/PoseStamped target_pose
string target_map
string target_location
bool force_goal
---
# Result: Final completion status and diagnostic summary
bool success
string message
string final_map
---
# Feedback: Active room map, navigation phase, remaining distance, and battery level
string current_map
string status
float32 distance_remaining
float32 battery_percentage
```

### Step 4.2: Create `PatrolRooms.action`

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/action
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/action/PatrolRooms.action
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/action/PatrolRooms.action
```

Paste and save:

```text
# Multi-Waypoint / Room Patrol Tour Goal
string[] targets
int32 loops
bool return_to_dock
float32 dwell_seconds
bool force_goal
---
# Result
bool success
int32 stops_completed
string final_map
string message
---
# Live Feedback
int32 current_index
int32 total_stops
int32 current_loop
string current_target
string current_map
string status
float32 battery_percentage
```

### Step 4.3a: Create `SetWormholeState.srv`

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv/SetWormholeState.srv
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv/SetWormholeState.srv
```

Paste and save:

```text
string from_map
string to_map
bool is_open
bool bidirectional
---
bool success
string message
```

### Step 4.3b: Create `SetBattery.srv`

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv/SetBattery.srv
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv/SetBattery.srv
```

Paste and save:

```text
float32 percentage
---
bool success
string message
```

### Step 4.3c: Create `RobotStatus.msg` (Telemetry & Safety State)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/msg
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/msg/RobotStatus.msg
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/msg/RobotStatus.msg
```

Paste and save:

```text
# ROS 2 Workshop 4 Unified Telemetry Status Message (adapted from ros2_basics_ws)
string robot_name
string current_map
float32 battery_percentage
float32 max_speed
string mode
bool emergency_stop
bool charging
int32 open_doors
int32 total_doors
```

### Step 4.3d: Create `SetRobotMode.srv` (Mode & Emergency Stop Control)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv/SetRobotMode.srv
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv/SetRobotMode.srv
```

Paste and save:

```text
# Set Robot Operating Mode: IDLE, AUTONOMOUS, DOCKING, CHARGING, EMERGENCY_STOP, CLEAR_ESTOP
string mode
---
bool success
string message
```

### Step 4.3e: Create `ProbeDoor.srv` (LiDAR Doorway Clearance Check)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv/ProbeDoor.srv
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv/ProbeDoor.srv
```

Paste and save:

```srv
string from_map
string to_map
---
bool success
bool is_open
float32 min_clearance
string message
```

### Step 4.3f: Create `SetZone.srv` (Per-Room `NO_GO` & `SLOW_ZONE` Polygons)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv/SetZone.srv
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/srv/SetZone.srv
```

Paste and save:

```srv
string name
string room_name
string zone_type
geometry_msgs/Point[] vertices
float32 speed_limit
bool enabled
bool remove
---
bool success
string message
```

### Step 4.4: Update `mobile_robot_msgs/CMakeLists.txt`

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/CMakeLists.txt
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/CMakeLists.txt
```

Paste and save:

```cmake
cmake_minimum_required(VERSION 3.8)
project(mobile_robot_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotStatus.msg"
  "action/NavigateWaypoint.action"
  "action/MultiMapNavigate.action"
  "action/PatrolRooms.action"
  "srv/SetSafetyZone.srv"
  "srv/GetRobotPose.srv"
  "srv/SetWormholeState.srv"
  "srv/SetBattery.srv"
  "srv/SetRobotMode.srv"
  "srv/ProbeDoor.srv"
  "srv/SetZone.srv"
  DEPENDENCIES geometry_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
```

### Step 4.5: Update `mobile_robot_msgs/package.xml`

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/package.xml
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_msgs/package.xml
```

Paste and save:

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>mobile_robot_msgs</name>
  <version>1.0.0</version>
  <description>Custom ROS 2 message, service, and action specifications for autonomous robotics workflows</description>
  <maintainer email="rahul.r.joshua123@gmail.com">Rahul Ramasamy</maintainer>
  <author email="rahul.r.joshua123@gmail.com">Rahul Ramasamy</author>
  <license>Apache-2.0</license>

  <url type="website">https://rahul-r-joshua.github.io/portfolio/</url>
  <url type="repository">https://github.com/rahul-r-joshua</url>


  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>

  <depend>std_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>action_msgs</depend>

  <exec_depend>rosidl_default_runtime</exec_depend>

  <test_depend>ament_lint_auto</test_depend>
  <test_depend>ament_lint_common</test_depend>

  <member_of_group>rosidl_interface_packages</member_of_group>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

### ⚡ MILESTONE 4 VERIFICATION

#### Terminal 1 — Build `mobile_robot_msgs`
```bash
cd ~/ros2_multimap_navigation_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mobile_robot_msgs --symlink-install
source install/setup.bash
```

#### Inspect `MultiMapNavigate.action`
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 interface show mobile_robot_msgs/action/MultiMapNavigate
```

#### Inspect `PatrolRooms.action`
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 interface show mobile_robot_msgs/action/PatrolRooms
```

#### Inspect `SetWormholeState.srv`
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 interface show mobile_robot_msgs/srv/SetWormholeState
```

#### Inspect `SetBattery.srv`, `SetRobotMode.srv` & `RobotStatus.msg`
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 interface show mobile_robot_msgs/srv/SetBattery
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 interface show mobile_robot_msgs/srv/SetRobotMode
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 interface show mobile_robot_msgs/msg/RobotStatus
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 interface show mobile_robot_msgs/srv/ProbeDoor
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 interface show mobile_robot_msgs/srv/SetZone
```

> [!NOTE]
> **Custom Interfaces Summary (`mobile_robot_msgs`):**
> - `MultiMapNavigate.action`: Supports `target_location`, `target_map` + `target_pose`, and `force_goal` (override low-battery auto-docking).
> - `PatrolRooms.action`: Accepts `targets[]`, `loops`, `dwell_seconds`, `return_to_dock`, and `force_goal`.
> - `SetWormholeState.srv` / `ProbeDoor.srv` / `SetZone.srv` / `SetBattery.srv` / `SetRobotMode.srv` / `RobotStatus.msg`: Provide manual & LiDAR door probing, per-room `NO_GO`/`SLOW_ZONE` polygon control, battery injection, emergency-stop state control, and unified telemetry.

---

## <a id="milestone-5-dual-stack-c-and-python-action-servers-preemption-live-max_speed--cli-clients"></a>Milestone 5: Dual-Stack C++ & Python Action Servers, Preemption, Live `max_speed` & CLI Clients

* **Package**: `mobile_robot_multimap`
* **Features**: Full parity C++ (`multi_map_navigator`) and Python (`multi_map_navigator.py`) action servers, on-the-fly AMCL map switching, `/navigate_to_pose` + `/goal_pose` RViz bridge, live `max_speed`, goal preemption, and `multi_map_client` / `send_multimap_goal.py`.

```mermaid
flowchart TD
    ClientGoal["CLI Client / RViz Nav2 Goal"] --> Navigator["multi_map_navigator (C++ or Python)"]
    Navigator --> Dijkstra["Wormhole Graph Route"]
    Dijkstra --> Wormhole["Drive Threshold -> map_server/load_map + /initialpose"]
    Wormhole --> TargetGoal["Nav2 Goal in Target Room"]
```

### Step 5.0: Create Shared Modular Host Types (`include/mobile_robot_multimap/navigator_types.hpp`)

> [!NOTE]
> **Milestone 5 Core Architecture:**
> `MultiMapNavigator` handles Dijkstra room routing across open SQLite wormholes, semantic location lookup, `/multi_map_navigate`, `/navigate_to_pose` + `/goal_pose` RViz bridging, goal preemption, live `max_speed`, and continuous doorway map switching.

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/navigator_types.hpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/navigator_types.hpp
```

Paste and save:

```cpp
/*
 * ================================================================================
 * Milestone 5 — Multi-Map Navigator Shared Host Context Types
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Shared ROS 2 interfaces, route state enums, and extension host callbacks
 * for multi_map_navigator core and modular runtime plugins.
 * ================================================================================
 */

#pragma once

#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"

#include "mobile_robot_multimap/wormhole_db.hpp"

namespace mobile_robot_multimap
{

using NavStatusCb = std::function<void(const std::string &, float, float)>;
using NavCancelCheck = std::function<bool()>;

enum class WormholeResult
{
  SWITCHED,
  DOOR_CLOSED_REPLAN,
  CANCELED,
  FAILED
};

/**
 * @brief Shared host callback context connecting MultiMapNavigator core
 *        with modular extensions without circular header dependencies.
 */
struct NavigatorContext
{
  rclcpp::Node * node{nullptr};
  WormholeDatabase * db{nullptr};
  std::mutex * db_mtx{nullptr};
  std::vector<WormholeEdge> * cached_edges{nullptr};
  std::vector<ZoneInfo> * cached_zones{nullptr};
  tf2_ros::Buffer * tf_buffer{nullptr};

  std::function<std::string()> get_current_map;
  std::function<bool(double &, double &, double &)> get_robot_pose;
  std::function<sensor_msgs::msg::LaserScan::SharedPtr()> get_latest_scan;
  std::function<geometry_msgs::msg::PoseStamped(double, double, double, const rclcpp::Time &)>
    make_pose_stamped;
  std::function<double(const geometry_msgs::msg::Quaternion &)> quat_to_yaw;
  std::function<void()> clear_costmaps_async;
  std::function<void()> publish_markers;

  std::function<void(double, bool)> apply_max_speed;
  std::function<double()> get_user_max_speed;
  std::function<double()> get_max_speed;

  std::function<bool()> is_goal_active;
  std::function<void(bool)> set_goal_active;
  std::function<bool()> is_preempt_requested;
  std::function<void(bool)> set_preempt_requested;
  std::function<std::mutex &()> worker_mutex;

  std::function<rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr()>
    get_nav2_client;
  std::function<bool(
      const std::string &, const std::string &, const geometry_msgs::msg::PoseStamped &,
      std::string &, geometry_msgs::msg::PoseStamped &, std::string &, std::string &)>
    resolve_target;
  std::function<bool(
      const std::string &, const geometry_msgs::msg::PoseStamped &, const std::string &,
      bool, bool, const NavStatusCb &, const NavCancelCheck &, bool &, std::string &)>
    execute_navigation_task;
  std::function<bool(
      const std::string &, const geometry_msgs::msg::PoseStamped &,
      const NavStatusCb &, const NavCancelCheck &, bool &, std::string &)>
    route_and_navigate;

  // Optional power/battery monitoring hooks
  std::function<float()> get_battery_pct;
  std::function<bool()> is_battery_depleted;
  std::function<bool(const NavStatusCb &, const NavCancelCheck &, bool &)> wait_for_battery_swap;
  std::function<bool()> is_low_battery_detour_active;
  std::function<bool(const NavStatusCb &, const NavCancelCheck &, bool &, std::string &)>
    detour_and_charge;
  std::function<bool()> should_auto_resume_after_charge;
};

}  // namespace mobile_robot_multimap
```

### Step 5.1: Create C++ `MultiMapNavigator` Modular Core Header (`include/mobile_robot_multimap/multi_map_navigator.hpp`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/multi_map_navigator.hpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/multi_map_navigator.hpp
```

Paste and save:

```cpp
/*
 * ================================================================================
 * Milestone 5 — C++ MultiMapNavigator Action Server Header
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Multi-map Dijkstra routing across SQLite wormholes, semantic targets,
 * /multi_map_navigate, /navigate_to_pose proxy, preemption, and live max_speed.
 * ================================================================================
 */

#ifndef MOBILE_ROBOT_MULTIMAP__MULTI_MAP_NAVIGATOR_HPP_
#define MOBILE_ROBOT_MULTIMAP__MULTI_MAP_NAVIGATOR_HPP_

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "mobile_robot_msgs/action/multi_map_navigate.hpp"
#include "mobile_robot_multimap/navigator_types.hpp"
#include "mobile_robot_multimap/wormhole_db.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav2_msgs/srv/load_map.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

#ifdef HAS_DOOR_MANAGER
#include "mobile_robot_multimap/door_manager.hpp"
#endif
#ifdef HAS_ZONE_MANAGER
#include "mobile_robot_multimap/zone_manager.hpp"
#endif
#ifdef HAS_BATTERY_GUARD
#include "mobile_robot_multimap/battery_guard.hpp"
#endif
#ifdef HAS_PATROL_MANAGER
#include "mobile_robot_multimap/patrol_manager.hpp"
#endif

namespace mobile_robot_multimap
{

class MultiMapNavigator : public rclcpp::Node
{
public:
  using MultiMapNavigate = mobile_robot_msgs::action::MultiMapNavigate;
  using GoalHandleMultiMap = rclcpp_action::ServerGoalHandle<MultiMapNavigate>;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav2Server = rclcpp_action::ServerGoalHandle<NavigateToPose>;
  using GoalHandleNav2 = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit MultiMapNavigator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  NavigatorContext buildContext();

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const MultiMapNavigate::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleMultiMap> goal_handle);
  void handleAccepted(const std::shared_ptr<GoalHandleMultiMap> goal_handle);
  void executeGoal(const std::shared_ptr<GoalHandleMultiMap> goal_handle);

  rclcpp_action::GoalResponse handleNav2ProxyGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const NavigateToPose::Goal> goal);
  rclcpp_action::CancelResponse handleNav2ProxyCancel(
    const std::shared_ptr<GoalHandleNav2Server> goal_handle);
  void handleNav2ProxyAccepted(const std::shared_ptr<GoalHandleNav2Server> goal_handle);
  void executeNav2ProxyGoal(const std::shared_ptr<GoalHandleNav2Server> goal_handle);

  bool resolveTarget(
    const std::string & target_location,
    const std::string & requested_map,
    const geometry_msgs::msg::PoseStamped & requested_pose,
    std::string & out_map,
    geometry_msgs::msg::PoseStamped & out_pose,
    std::string & out_label,
    std::string & error_msg);

  bool executeNavigationTask(
    const std::string & resolved_map,
    const geometry_msgs::msg::PoseStamped & resolved_pose,
    const std::string & target_label,
    bool skip_battery_check,
    bool force_goal,
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    std::string & error_msg);

  bool routeAndNavigate(
    const std::string & target_map,
    const geometry_msgs::msg::PoseStamped & target_pose,
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    std::string & error_msg);

  WormholeResult driveThroughWormhole(
    const WormholeEdge & edge,
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    std::string & error_msg);

  bool navigateToPose(
    const geometry_msgs::msg::PoseStamped & pose,
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    const std::string & phase_status,
    std::string & error_msg);

  bool switchMapOnTheFly(
    const WormholeEdge & edge,
    double current_yaw,
    std::string & error_msg);

  bool callLoadMap(const std::string & map_yaml_path, std::string & error_msg);
  void publishInitialPose(double x, double y, double yaw);
  void clearCostmaps();
  void applyMaxSpeed(double speed_mps, bool update_user_speed = true);
  bool isEdgeStillOpen(const std::string & from_map, const std::string & to_map);

  void publishCurrentMapAndMarkers();
  void autoWormholeMonitor();
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void onGoalPoseBridge(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

  rcl_interfaces::msg::SetParametersResult onParameterChange(
    const std::vector<rclcpp::Parameter> & params);

  bool getRobotPoseInMap(double & x, double & y, double & yaw) const;
  float currentBatteryPct() const;

  static geometry_msgs::msg::PoseStamped makePoseStamped(
    double x, double y, double yaw, const rclcpp::Time & stamp);
  static double quatToYaw(const geometry_msgs::msg::Quaternion & q);

  std::unique_ptr<WormholeDatabase> db_;
  std::mutex db_mtx_;
  std::vector<WormholeEdge> cached_edges_;
  std::vector<ZoneInfo> cached_zones_;
  std::mutex marker_mtx_;
  bool cleared_legacy_markers_{false};
  int cloud_tick_div_{0};
  int marker_tick_div_{10};
  std::string last_marker_sig_;

  std::string bt_nav_action_name_{"/bt_navigator/navigate_to_pose"};
  std::string maps_dir_;
  std::string current_map_;
  bool auto_wormhole_switch_{true};
  double max_speed_{0.35};
  double user_max_speed_{0.35};
  bool reset_doors_on_startup_{true};
  bool reset_zones_on_startup_{true};
  bool force_goal_param_{false};

  mutable std::mutex scan_mtx_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;

  std::mutex worker_mtx_;
  std::atomic<bool> goal_active_{false};
  std::atomic<bool> preempt_requested_{false};
  std::atomic<bool> switching_map_{false};

  rclcpp_action::Server<MultiMapNavigate>::SharedPtr action_server_;
  rclcpp_action::Server<NavigateToPose>::SharedPtr nav2_proxy_server_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav2_client_;
  rclcpp_action::Client<MultiMapNavigate>::SharedPtr self_client_;
  rclcpp::Client<nav2_msgs::srv::LoadMap>::SharedPtr load_map_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_global_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_local_client_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr controller_param_client_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr diff_drive_param_client_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr current_map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr monitor_timer_;
  rclcpp::TimerBase::SharedPtr speed_init_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

#ifdef HAS_DOOR_MANAGER
  std::unique_ptr<DoorManager> door_mgr_;
#endif
#ifdef HAS_ZONE_MANAGER
  std::unique_ptr<ZoneManager> zone_mgr_;
#endif
#ifdef HAS_BATTERY_GUARD
  std::unique_ptr<BatteryGuard> battery_guard_;
#endif
#ifdef HAS_PATROL_MANAGER
  std::unique_ptr<PatrolManager> patrol_mgr_;
#endif
};

}  // namespace mobile_robot_multimap

#endif  // MOBILE_ROBOT_MULTIMAP__MULTI_MAP_NAVIGATOR_HPP_
```

### Step 5.2: Create C++ `MultiMapNavigator` Modular Core Implementation (`src/multi_map_navigator.cpp`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/multi_map_navigator.cpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/multi_map_navigator.cpp
```

Paste and save:

```cpp
/*
 * ================================================================================
 * Milestone 5 — C++ MultiMapNavigator Action Server Implementation
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Executes Dijkstra shortest-path routing across room maps, on-the-fly
 * map switching (/map_server/load_map), preemption, and dynamic max_speed.
 * ================================================================================
 */

#include "mobile_robot_multimap/multi_map_navigator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <future>
#include <thread>

#include "tf2/exceptions.h"

namespace mobile_robot_multimap
{

using namespace std::chrono_literals;
namespace fs = std::filesystem;

MultiMapNavigator::MultiMapNavigator(const rclcpp::NodeOptions & options)
: Node("multi_map_navigator", options)
{
  const std::string db_path = this->declare_parameter<std::string>("database_path", "");
  maps_dir_ = this->declare_parameter<std::string>("maps_directory", "");
  current_map_ = this->declare_parameter<std::string>("initial_map", "hall");
  bt_nav_action_name_ = this->declare_parameter<std::string>(
    "bt_nav_action_name", "/bt_navigator/navigate_to_pose");
  auto_wormhole_switch_ = this->declare_parameter<bool>("auto_wormhole_switch", true);
  const bool auto_door_detect = this->declare_parameter<bool>("auto_door_detect", true);
  const double full_runtime_minutes = this->declare_parameter<double>("full_runtime_minutes", 7.0);
  const double charge_time_seconds = this->declare_parameter<double>("charge_time_seconds", 30.0);
  const double low_battery_threshold = this->declare_parameter<double>("low_battery_threshold", 15.0);
  const double dock_resume_threshold = this->declare_parameter<double>("dock_resume_threshold", 95.0);
  const double safety_margin_pct = this->declare_parameter<double>("safety_margin_pct", 5.0);
  max_speed_ = std::clamp(this->declare_parameter<double>("max_speed", 0.35), 0.05, 1.0);
  user_max_speed_ = max_speed_;
  const double robot_nominal_speed = this->declare_parameter<double>(
    "robot_nominal_speed", max_speed_);
  reset_doors_on_startup_ = this->declare_parameter<bool>("reset_doors_on_startup", true);
  reset_zones_on_startup_ = this->declare_parameter<bool>("reset_zones_on_startup", true);
  force_goal_param_ = this->declare_parameter<bool>("force_goal", false);
  const bool auto_resume_after_charge = this->declare_parameter<bool>(
    "auto_resume_after_charge", true);

  if (db_path.empty() || maps_dir_.empty()) {
    RCLCPP_FATAL(this->get_logger(), "Parameters 'database_path' and 'maps_directory' must be set.");
    throw std::runtime_error("Missing required parameters");
  }

  db_ = std::make_unique<WormholeDatabase>(db_path);
  if (!db_->isOpen()) {
    RCLCPP_FATAL(this->get_logger(), "Failed to open wormhole DB '%s': %s",
      db_path.c_str(), db_->lastError().c_str());
    throw std::runtime_error("SQLite database open failed");
  }

  if (reset_doors_on_startup_) {
    if (db_->resetAllDoorsOpen()) {
      RCLCPP_INFO(this->get_logger(), "[Startup] Reset all wormhole doors to OPEN.");
    } else {
      RCLCPP_WARN(this->get_logger(), "[Startup] Failed resetting doors: %s", db_->lastError().c_str());
    }
  }
  if (reset_zones_on_startup_) {
    if (db_->resetDefaultZones()) {
      RCLCPP_INFO(this->get_logger(),
        "[Startup] Cleared session zones & disabled default zones (set reset_zones_on_startup:=false to persist).");
    } else {
      RCLCPP_WARN(this->get_logger(), "[Startup] Failed resetting zones: %s", db_->lastError().c_str());
    }
  }

  if (!db_->roomExists(current_map_)) {
    RCLCPP_WARN(this->get_logger(),
      "Initial map '%s' not found in rooms table.", current_map_.c_str());
  }
  cached_edges_ = db_->getAllEdges(false);
  cached_zones_ = db_->getAllZones(false);

  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&MultiMapNavigator::onParameterChange, this, std::placeholders::_1));

  nav2_client_ = rclcpp_action::create_client<NavigateToPose>(this, bt_nav_action_name_);
  self_client_ = rclcpp_action::create_client<MultiMapNavigate>(this, "multi_map_navigate");
  load_map_client_ = this->create_client<nav2_msgs::srv::LoadMap>("/map_server/load_map");
  clear_global_client_ = this->create_client<nav2_msgs::srv::ClearEntireCostmap>(
    "/global_costmap/clear_entirely_global_costmap");
  clear_local_client_ = this->create_client<nav2_msgs::srv::ClearEntireCostmap>(
    "/local_costmap/clear_entirely_local_costmap");
  controller_param_client_ = this->create_client<rcl_interfaces::srv::SetParameters>(
    "/controller_server/set_parameters");
  diff_drive_param_client_ = this->create_client<rcl_interfaces::srv::SetParameters>(
    "/diff_drive_controller/set_parameters");

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    std::bind(&MultiMapNavigator::onScan, this, std::placeholders::_1));
  goal_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/goal_pose", 10,
    std::bind(&MultiMapNavigator::onGoalPoseBridge, this, std::placeholders::_1));

  initial_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/initialpose", 10);
  current_map_pub_ = this->create_publisher<std_msgs::msg::String>("/current_map", 10);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/wormhole_markers", 10);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Attach optional extension modules if compiled into the workspace
  NavigatorContext ctx = buildContext();
#ifdef HAS_BATTERY_GUARD
  BatteryConfig bcfg;
  bcfg.full_runtime_minutes = full_runtime_minutes;
  bcfg.charge_time_seconds = charge_time_seconds;
  bcfg.low_battery_threshold = low_battery_threshold;
  bcfg.dock_resume_threshold = dock_resume_threshold;
  bcfg.safety_margin_pct = safety_margin_pct;
  bcfg.robot_nominal_speed = robot_nominal_speed;
  bcfg.force_goal = force_goal_param_;
  bcfg.auto_resume_after_charge = auto_resume_after_charge;
  battery_guard_ = std::make_unique<BatteryGuard>(ctx, bcfg);
#else
  (void)full_runtime_minutes;
  (void)charge_time_seconds;
  (void)low_battery_threshold;
  (void)dock_resume_threshold;
  (void)safety_margin_pct;
  (void)robot_nominal_speed;
  (void)auto_resume_after_charge;
#endif
#ifdef HAS_DOOR_MANAGER
  door_mgr_ = std::make_unique<DoorManager>(ctx, auto_door_detect);
#else
  (void)auto_door_detect;
#endif
#ifdef HAS_ZONE_MANAGER
  zone_mgr_ = std::make_unique<ZoneManager>(ctx);
#endif
#ifdef HAS_PATROL_MANAGER
  patrol_mgr_ = std::make_unique<PatrolManager>(ctx);
#endif

  action_server_ = rclcpp_action::create_server<MultiMapNavigate>(
    this,
    "multi_map_navigate",
    std::bind(&MultiMapNavigator::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&MultiMapNavigator::handleCancel, this, std::placeholders::_1),
    std::bind(&MultiMapNavigator::handleAccepted, this, std::placeholders::_1));

  nav2_proxy_server_ = rclcpp_action::create_server<NavigateToPose>(
    this,
    "navigate_to_pose",
    std::bind(&MultiMapNavigator::handleNav2ProxyGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&MultiMapNavigator::handleNav2ProxyCancel, this, std::placeholders::_1),
    std::bind(&MultiMapNavigator::handleNav2ProxyAccepted, this, std::placeholders::_1));

  status_timer_ = this->create_wall_timer(
    100ms, std::bind(&MultiMapNavigator::publishCurrentMapAndMarkers, this));
  monitor_timer_ = this->create_wall_timer(
    200ms, std::bind(&MultiMapNavigator::autoWormholeMonitor, this));
  speed_init_timer_ = this->create_wall_timer(
    2s, [this]() {
      if (controller_param_client_->service_is_ready()) {
        applyMaxSpeed(max_speed_);
        speed_init_timer_->cancel();
      }
    });

  RCLCPP_INFO(this->get_logger(),
    "MultiMapNavigator (C++ Modular Dijkstra + max_speed=%.2f m/s) ready | map='%s' | edges=%zu",
    max_speed_, current_map_.c_str(), cached_edges_.size());
}

NavigatorContext MultiMapNavigator::buildContext()
{
  NavigatorContext ctx;
  ctx.node = this;
  ctx.db = db_.get();
  ctx.db_mtx = &db_mtx_;
  ctx.cached_edges = &cached_edges_;
  ctx.cached_zones = &cached_zones_;
  ctx.tf_buffer = tf_buffer_.get();

  ctx.get_current_map = [this]() { return current_map_; };
  ctx.get_robot_pose = [this](double & x, double & y, double & yaw) {
    return getRobotPoseInMap(x, y, yaw);
  };
  ctx.get_latest_scan = [this]() {
    std::lock_guard<std::mutex> lk(scan_mtx_);
    return latest_scan_;
  };
  ctx.make_pose_stamped = [](double x, double y, double yaw, const rclcpp::Time & stamp) {
    return makePoseStamped(x, y, yaw, stamp);
  };
  ctx.quat_to_yaw = [](const geometry_msgs::msg::Quaternion & q) { return quatToYaw(q); };
  ctx.clear_costmaps_async = [this]() {
    std::thread([this]() { clearCostmaps(); }).detach();
  };
  ctx.publish_markers = [this]() { publishCurrentMapAndMarkers(); };
  ctx.apply_max_speed = [this](double spd, bool upd) { applyMaxSpeed(spd, upd); };
  ctx.get_user_max_speed = [this]() { return user_max_speed_; };
  ctx.get_max_speed = [this]() { return max_speed_; };

  ctx.is_goal_active = [this]() { return goal_active_.load(); };
  ctx.set_goal_active = [this](bool v) { goal_active_.store(v); };
  ctx.is_preempt_requested = [this]() { return preempt_requested_.load(); };
  ctx.set_preempt_requested = [this](bool v) { preempt_requested_.store(v); };
  ctx.worker_mutex = [this]() -> std::mutex & { return worker_mtx_; };

  ctx.get_nav2_client = [this]() { return nav2_client_; };
  ctx.resolve_target = [this](
    const std::string & tl, const std::string & rm, const geometry_msgs::msg::PoseStamped & rp,
    std::string & om, geometry_msgs::msg::PoseStamped & op, std::string & ol, std::string & err) {
    return resolveTarget(tl, rm, rp, om, op, ol, err);
  };
  ctx.execute_navigation_task = [this](
    const std::string & rm, const geometry_msgs::msg::PoseStamped & rp, const std::string & lbl,
    bool skip_bat, bool force_g, const NavStatusCb & scb, const NavCancelCheck & icb,
    bool & wc, std::string & err) {
    return executeNavigationTask(rm, rp, lbl, skip_bat, force_g, scb, icb, wc, err);
  };
  ctx.route_and_navigate = [this](
    const std::string & tm, const geometry_msgs::msg::PoseStamped & tp,
    const NavStatusCb & scb, const NavCancelCheck & icb, bool & wc, std::string & err) {
    return routeAndNavigate(tm, tp, scb, icb, wc, err);
  };

  ctx.get_battery_pct = [this]() { return currentBatteryPct(); };
  ctx.is_battery_depleted = [this]() {
#ifdef HAS_BATTERY_GUARD
    return battery_guard_ && battery_guard_->isDepleted();
#else
    return false;
#endif
  };
  ctx.wait_for_battery_swap = [this](const NavStatusCb & scb, const NavCancelCheck & icb, bool & wc) {
#ifdef HAS_BATTERY_GUARD
    return battery_guard_ ? battery_guard_->waitForBatterySwapIfDepleted(scb, icb, wc) : true;
#else
    (void)scb; (void)icb; (void)wc;
    return true;
#endif
  };
  ctx.is_low_battery_detour_active = [this]() {
#ifdef HAS_BATTERY_GUARD
    return battery_guard_ && battery_guard_->isLowBatteryDetourActive();
#else
    return false;
#endif
  };
  ctx.detour_and_charge = [this](
    const NavStatusCb & scb, const NavCancelCheck & icb, bool & wc, std::string & err) {
#ifdef HAS_BATTERY_GUARD
    return battery_guard_ ? battery_guard_->detourAndCharge(scb, icb, wc, err) : true;
#else
    (void)scb; (void)icb; (void)wc; (void)err;
    return true;
#endif
  };
  ctx.should_auto_resume_after_charge = [this]() {
#ifdef HAS_BATTERY_GUARD
    return battery_guard_ ? battery_guard_->shouldAutoResumeAfterCharge() : true;
#else
    return true;
#endif
  };
  return ctx;
}

void MultiMapNavigator::applyMaxSpeed(double speed_mps, bool update_user_speed)
{
  const double clamped = std::clamp(speed_mps, 0.05, 1.0);
  max_speed_ = clamped;
  if (update_user_speed) {
    user_max_speed_ = clamped;
  }
#ifdef HAS_BATTERY_GUARD
  if (battery_guard_) {
    battery_guard_->setNominalSpeed(clamped);
  }
#endif

  if (diff_drive_param_client_->wait_for_service(300ms)) {
    auto dd_req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    rcl_interfaces::msg::Parameter p_max;
    p_max.name = "linear.x.max_velocity";
    p_max.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
    p_max.value.double_value = std::max(1.0, clamped);
    rcl_interfaces::msg::Parameter p_min;
    p_min.name = "linear.x.min_velocity";
    p_min.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
    p_min.value.double_value = -std::max(1.0, clamped);
    dd_req->parameters.push_back(p_max);
    dd_req->parameters.push_back(p_min);
    diff_drive_param_client_->async_send_request(dd_req);
  }

  if (!controller_param_client_->wait_for_service(300ms)) {
    return;
  }
  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  rcl_interfaces::msg::Parameter p;
  p.name = "FollowPath.desired_linear_vel";
  p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  p.value.double_value = clamped;
  req->parameters.push_back(p);
  controller_param_client_->async_send_request(req);
  RCLCPP_INFO(this->get_logger(),
    "[Dynamic Speed] FollowPath.desired_linear_vel = %.2f m/s (diff_drive limit unlocked)", clamped);
}

rcl_interfaces::msg::SetParametersResult MultiMapNavigator::onParameterChange(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  for (const auto & p : params) {
    if (p.get_name() == "max_speed") {
      if (p.as_double() < 0.05 || p.as_double() > 1.0) {
        res.successful = false;
        res.reason = "max_speed must be in [0.05, 1.0] m/s";
        return res;
      }
      applyMaxSpeed(p.as_double());
    } else if (p.get_name() == "force_goal") {
      force_goal_param_ = p.as_bool();
    } else if (p.get_name() == "auto_wormhole_switch") {
      auto_wormhole_switch_ = p.as_bool();
    } else if (p.get_name() == "auto_door_detect") {
#ifdef HAS_DOOR_MANAGER
      if (door_mgr_) {
        door_mgr_->setAutoDoorDetect(p.as_bool());
      }
#endif
    }
  }
#ifdef HAS_BATTERY_GUARD
  if (battery_guard_) {
    battery_guard_->updateParams(params);
  }
#endif
  return res;
}

void MultiMapNavigator::onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(scan_mtx_);
  latest_scan_ = msg;
}

float MultiMapNavigator::currentBatteryPct() const
{
#ifdef HAS_BATTERY_GUARD
  return battery_guard_ ? battery_guard_->currentBatteryPct() : 100.0f;
#else
  return 100.0f;
#endif
}

void MultiMapNavigator::onGoalPoseBridge(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::optional<std::string> target_room;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    target_room = db_->findRoomAtPoint(msg->pose.position.x, msg->pose.position.y);
  }
  if (!target_room.has_value()) {
    RCLCPP_WARN(this->get_logger(),
      "[RViz /goal_pose Bridge] Point (%.2f, %.2f) is outside all mapped rooms.",
      msg->pose.position.x, msg->pose.position.y);
    return;
  }

  RCLCPP_INFO(this->get_logger(),
    "[RViz /goal_pose Bridge] Clicked (%.2f, %.2f) -> resolved room '%s'; dispatching MultiMapNavigate!",
    msg->pose.position.x, msg->pose.position.y, target_room->c_str());

  if (!self_client_->wait_for_action_server(1s)) {
    RCLCPP_WARN(this->get_logger(), "Self multi_map_navigate client not ready.");
    return;
  }
  MultiMapNavigate::Goal g;
  g.target_map = *target_room;
  g.target_pose = *msg;
  if (g.target_pose.header.frame_id.empty()) {
    g.target_pose.header.frame_id = "map";
  }
  self_client_->async_send_goal(g);
}

rclcpp_action::GoalResponse MultiMapNavigator::handleGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const MultiMapNavigate::Goal> goal)
{
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    if (!goal->target_location.empty()) {
      if (!db_->getLocation(goal->target_location).has_value() &&
        !db_->getRoomInfo(goal->target_location).has_value())
      {
        RCLCPP_WARN(this->get_logger(),
          "Rejecting goal: unknown semantic location or room '%s'.",
          goal->target_location.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
    } else if (goal->target_map.empty() || !db_->roomExists(goal->target_map)) {
      RCLCPP_WARN(this->get_logger(),
        "Rejecting goal: unknown target_map '%s'.", goal->target_map.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
  }

  if (goal_active_.load()) {
    RCLCPP_INFO(this->get_logger(),
      "[Preempt] New MultiMapNavigate goal received -> preempting active mission.");
    preempt_requested_.store(true);
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MultiMapNavigator::handleCancel(
  const std::shared_ptr<GoalHandleMultiMap>)
{
  RCLCPP_INFO(this->get_logger(), "Cancellation requested for MultiMapNavigate goal.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MultiMapNavigator::handleAccepted(const std::shared_ptr<GoalHandleMultiMap> goal_handle)
{
  std::thread{std::bind(&MultiMapNavigator::executeGoal, this, goal_handle)}.detach();
}

rclcpp_action::GoalResponse MultiMapNavigator::handleNav2ProxyGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const NavigateToPose::Goal> goal)
{
  std::optional<std::string> target_room;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    target_room = db_->findRoomAtPoint(
      goal->pose.pose.position.x, goal->pose.pose.position.y);
  }
  if (!target_room.has_value()) {
    RCLCPP_WARN(this->get_logger(),
      "[RViz Nav2 Goal] Rejecting point (%.2f, %.2f): outside mapped rooms.",
      goal->pose.pose.position.x, goal->pose.pose.position.y);
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (goal_active_.load()) {
    RCLCPP_INFO(this->get_logger(),
      "[Preempt] New /navigate_to_pose goal received -> preempting active mission.");
    preempt_requested_.store(true);
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MultiMapNavigator::handleNav2ProxyCancel(
  const std::shared_ptr<GoalHandleNav2Server>)
{
  RCLCPP_INFO(this->get_logger(), "Cancellation requested for /navigate_to_pose goal.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void MultiMapNavigator::handleNav2ProxyAccepted(
  const std::shared_ptr<GoalHandleNav2Server> goal_handle)
{
  std::thread{std::bind(&MultiMapNavigator::executeNav2ProxyGoal, this, goal_handle)}.detach();
}

void MultiMapNavigator::executeNav2ProxyGoal(
  const std::shared_ptr<GoalHandleNav2Server> goal_handle)
{
  std::lock_guard<std::mutex> worker_lk(worker_mtx_);
  preempt_requested_.store(false);

  struct ActiveGuard
  {
    std::atomic<bool> & flag;
    explicit ActiveGuard(std::atomic<bool> & f) : flag(f) { flag.store(true); }
    ~ActiveGuard() { flag.store(false); }
  } guard{goal_active_};

  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<NavigateToPose::Result>();

  const double gx = goal->pose.pose.position.x;
  const double gy = goal->pose.pose.position.y;
  std::optional<std::string> resolved_room;
  std::optional<LocationInfo> dock_loc;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    resolved_room = db_->findRoomAtPoint(gx, gy);
    dock_loc = db_->getLocation("charging_dock");
  }
  if (!resolved_room.has_value()) {
    goal_handle->abort(result);
    return;
  }

  std::string target_map = *resolved_room;
  geometry_msgs::msg::PoseStamped target_pose = goal->pose;
  if (target_pose.header.frame_id.empty()) {
    target_pose.header.frame_id = "map";
  }
  std::string target_label = "Nav2 Goal (" + target_map + ")";
  bool is_dock_goal = false;

  if (dock_loc.has_value() && target_map == dock_loc->room_name &&
    std::hypot(gx - (dock_loc->x + 0.15), gy - dock_loc->y) <= 0.85)
  {
    target_pose = makePoseStamped(dock_loc->x, dock_loc->y, dock_loc->yaw, this->now());
    target_label = "charging_dock";
    is_dock_goal = true;
    RCLCPP_INFO(this->get_logger(),
      "[RViz Nav2 Goal] Clicked (%.2f, %.2f) near charging_dock -> routing to dock (%.2f, %.2f)!",
      gx, gy, dock_loc->x, dock_loc->y);
  } else {
    RCLCPP_INFO(this->get_logger(),
      "[RViz Nav2 Goal] Routing across maps to (%.2f, %.2f) inside room '%s'.",
      gx, gy, target_map.c_str());
  }

#ifdef HAS_BATTERY_GUARD
  if (battery_guard_) {
    battery_guard_->publishDockApproach(is_dock_goal);
  }
#endif

  NavStatusCb status_cb = [this, goal_handle](const std::string &, float dist, float) {
    auto fb = std::make_shared<NavigateToPose::Feedback>();
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    if (getRobotPoseInMap(rx, ry, ryaw)) {
      fb->current_pose = makePoseStamped(rx, ry, ryaw, this->now());
    }
    fb->distance_remaining = dist;
    goal_handle->publish_feedback(fb);
  };
  NavCancelCheck is_canceled = [this, goal_handle]() {
    return goal_handle->is_canceling() || preempt_requested_.load();
  };

  bool was_canceled = false;
  std::string err;
  if (!executeNavigationTask(
      target_map, target_pose, target_label, is_dock_goal, force_goal_param_,
      status_cb, is_canceled, was_canceled, err))
  {
    if (goal_handle->is_canceling()) {
      goal_handle->canceled(result);
    } else {
      RCLCPP_ERROR(this->get_logger(), "[RViz Nav2 Goal] Failed: %s", err.c_str());
      goal_handle->abort(result);
    }
    return;
  }

  RCLCPP_INFO(this->get_logger(),
    "[RViz Nav2 Goal] Goal succeeded -> reached '%s' in '%s'.",
    target_label.c_str(), current_map_.c_str());
  goal_handle->succeed(result);
}

bool MultiMapNavigator::isEdgeStillOpen(
  const std::string & from_map,
  const std::string & to_map)
{
#ifdef HAS_DOOR_MANAGER
  if (door_mgr_) {
    return door_mgr_->isEdgeStillOpen(from_map, to_map);
  }
#endif
  std::lock_guard<std::mutex> lk(db_mtx_);
  for (const auto & e : cached_edges_) {
    if (e.from_map == from_map && e.to_map == to_map) {
      return e.is_open;
    }
  }
  return false;
}

bool MultiMapNavigator::resolveTarget(
  const std::string & target_location,
  const std::string & requested_map,
  const geometry_msgs::msg::PoseStamped & requested_pose,
  std::string & out_map,
  geometry_msgs::msg::PoseStamped & out_pose,
  std::string & out_label,
  std::string & error_msg)
{
  out_map = requested_map;
  out_pose = requested_pose;
  out_label = requested_map;

  if (!target_location.empty()) {
    std::optional<LocationInfo> loc;
    std::optional<RoomInfo> room;
    {
      std::lock_guard<std::mutex> lk(db_mtx_);
      loc = db_->getLocation(target_location);
      if (!loc.has_value()) {
        room = db_->getRoomInfo(target_location);
      }
    }
    if (loc.has_value()) {
      out_map = loc->room_name;
      out_pose = makePoseStamped(loc->x, loc->y, loc->yaw, this->now());
      out_label = loc->name + " (" + loc->room_name + ")";
      return true;
    }
    if (room.has_value()) {
      out_map = room->name;
      out_pose = makePoseStamped(room->spawn_x, room->spawn_y, 0.0, this->now());
      out_label = room->label + " (" + room->name + ")";
      return true;
    }
    error_msg = "Unknown target_location or room '" + target_location + "'";
    return false;
  }

  std::optional<RoomInfo> room;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    room = db_->getRoomInfo(out_map);
  }
  if (!room.has_value()) {
    error_msg = "Unknown target_map '" + out_map + "'";
    return false;
  }
  if (std::hypot(out_pose.pose.position.x, out_pose.pose.position.y) < 1e-4 &&
    std::abs(out_pose.pose.orientation.w) < 1e-4)
  {
    out_pose = makePoseStamped(room->spawn_x, room->spawn_y, 0.0, this->now());
    out_label = room->label + " (" + room->name + ")";
  }
  if (out_pose.header.frame_id.empty()) {
    out_pose.header.frame_id = "map";
  }
  return true;
}

void MultiMapNavigator::executeGoal(const std::shared_ptr<GoalHandleMultiMap> goal_handle)
{
  std::lock_guard<std::mutex> worker_lk(worker_mtx_);
  preempt_requested_.store(false);

  struct ActiveGuard
  {
    std::atomic<bool> & flag;
    explicit ActiveGuard(std::atomic<bool> & f) : flag(f) { flag.store(true); }
    ~ActiveGuard() { flag.store(false); }
  } guard{goal_active_};

  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<MultiMapNavigate::Result>();

  std::string resolved_map, target_label, err;
  geometry_msgs::msg::PoseStamped resolved_pose;
  if (!resolveTarget(
      goal->target_location, goal->target_map, goal->target_pose,
      resolved_map, resolved_pose, target_label, err))
  {
    result->success = false;
    result->final_map = current_map_;
    result->message = err;
    goal_handle->abort(result);
    return;
  }

  const bool force_mode = goal->force_goal || force_goal_param_;
  const bool skip_battery_check = (goal->target_location == "charging_dock") ||
    (resolved_map == "hall" &&
    std::hypot(resolved_pose.pose.position.x - 5.40, resolved_pose.pose.position.y - (-1.20)) <= 0.85);

#ifdef HAS_BATTERY_GUARD
  if (battery_guard_) {
    battery_guard_->publishDockApproach(skip_battery_check);
  }
#endif

  NavStatusCb status_cb = [this, goal_handle](const std::string & st, float dist, float bat) {
    auto fb = std::make_shared<MultiMapNavigate::Feedback>();
    fb->current_map = current_map_;
    fb->status = st;
    fb->distance_remaining = dist;
    fb->battery_percentage = bat;
    goal_handle->publish_feedback(fb);
  };
  NavCancelCheck is_canceled = [this, goal_handle]() {
    return goal_handle->is_canceling() || preempt_requested_.load();
  };

  bool was_canceled = false;
  if (!executeNavigationTask(
      resolved_map, resolved_pose, target_label, skip_battery_check, force_mode,
      status_cb, is_canceled, was_canceled, err))
  {
    result->success = false;
    result->final_map = current_map_;
    if (goal_handle->is_canceling()) {
      result->message = "Goal canceled.";
      goal_handle->canceled(result);
    } else if (was_canceled) {
      result->message = "Preempted by new goal.";
      goal_handle->abort(result);
    } else {
      result->message = err;
      RCLCPP_ERROR(this->get_logger(), "%s", err.c_str());
      goal_handle->abort(result);
    }
    return;
  }

  result->success = true;
  result->final_map = current_map_;
  result->message = "Reached '" + target_label + "' in '" + current_map_ + "'.";
  RCLCPP_INFO(this->get_logger(), "%s", result->message.c_str());
  goal_handle->succeed(result);
}

bool MultiMapNavigator::executeNavigationTask(
  const std::string & resolved_map,
  const geometry_msgs::msg::PoseStamped & resolved_pose,
  const std::string & target_label,
  bool skip_battery_check,
  bool force_goal,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
#ifdef HAS_BATTERY_GUARD
  if (battery_guard_) {
    return battery_guard_->executeNavigationTask(
      resolved_map, resolved_pose, target_label, skip_battery_check, force_goal,
      status_cb, is_canceled, was_canceled, error_msg);
  }
#endif
  (void)target_label;
  (void)skip_battery_check;
  (void)force_goal;
  return routeAndNavigate(
    resolved_map, resolved_pose, status_cb, is_canceled, was_canceled, error_msg);
}

bool MultiMapNavigator::routeAndNavigate(
  const std::string & target_map,
  const geometry_msgs::msg::PoseStamped & target_pose,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
  was_canceled = false;
  int replan_guard = 0;

  while (current_map_ != target_map && replan_guard++ < 16) {
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    getRobotPoseInMap(rx, ry, ryaw);

    std::pair<std::vector<WormholeEdge>, double> dijkstra_res;
    {
      std::lock_guard<std::mutex> lk(db_mtx_);
      dijkstra_res = db_->findShortestPath(
        current_map_, target_map, rx, ry,
        target_pose.pose.position.x, target_pose.pose.position.y);
    }
    WormholeEdge next_edge;
    double est_dist = dijkstra_res.second;
    std::size_t hop_count = dijkstra_res.first.size();
    if (!dijkstra_res.first.empty()) {
      next_edge = dijkstra_res.first.front();
    } else {
#ifdef HAS_DOOR_MANAGER
      std::pair<std::vector<WormholeEdge>, double> any_res;
      {
        std::lock_guard<std::mutex> lk(db_mtx_);
        any_res = db_->findShortestPath(
          current_map_, target_map, rx, ry,
          target_pose.pose.position.x, target_pose.pose.position.y, false);
      }
      if (!any_res.first.empty() && any_res.first.front().is_open) {
        next_edge = any_res.first.front();
        est_dist = any_res.second;
        hop_count = any_res.first.size();
        RCLCPP_INFO(this->get_logger(),
          "[WAIT-AT-DOOR] Traversing open corridor '%s -> %s' toward closed doorway on route to '%s'.",
          next_edge.from_map.c_str(), next_edge.to_map.c_str(), target_map.c_str());
      } else if (door_mgr_) {
        if (door_mgr_->waitAtClosedDoorUntilOpenOrPreempted(
            target_map, target_pose, status_cb, is_canceled, was_canceled, error_msg))
        {
          replan_guard = 0;
          continue;
        }
        return false;
      } else {
        error_msg = "No open wormhole path found from '" + current_map_ + "' to '" + target_map + "'.";
        return false;
      }
#else
      error_msg = "No open wormhole path found from '" + current_map_ + "' to '" + target_map + "'.";
      return false;
#endif
    }

    RCLCPP_INFO(this->get_logger(),
      "Dijkstra planned %zu-hop route (%s -> %s, est_dist=%.2fm)",
      hop_count, current_map_.c_str(), target_map.c_str(), est_dist);

    const WormholeResult wr = driveThroughWormhole(next_edge, status_cb, is_canceled, error_msg);
    if (wr == WormholeResult::DOOR_CLOSED_REPLAN) {
      RCLCPP_WARN(this->get_logger(),
        "[MID-RUN REPLAN] Recomputing shortest open route from '%s' -> '%s'...",
        current_map_.c_str(), target_map.c_str());
      continue;
    }
    if (wr == WormholeResult::CANCELED) {
      was_canceled = true;
      return false;
    }
    if (wr != WormholeResult::SWITCHED) {
      return false;
    }
  }

  if (current_map_ != target_map) {
    error_msg = "Exceeded maximum mid-run replanning attempts reaching '" + target_map + "'.";
    return false;
  }

  auto final_pose = target_pose;
  if (final_pose.header.frame_id.empty()) {
    final_pose.header.frame_id = "map";
  }
  final_pose.header.stamp = this->now();
  const std::string status = "Navigating to goal in '" + current_map_ + "'";
  return navigateToPose(final_pose, status_cb, is_canceled, was_canceled, status, error_msg);
}

WormholeResult MultiMapNavigator::driveThroughWormhole(
  const WormholeEdge & edge,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  std::string & error_msg)
{
  if (!nav2_client_->wait_for_action_server(5s)) {
    error_msg = "/navigate_to_pose action server unavailable";
    return WormholeResult::FAILED;
  }

  const double lookahead_x = edge.entry_x + 0.45 * std::cos(edge.entry_yaw);
  const double lookahead_y = edge.entry_y + 0.45 * std::sin(edge.entry_yaw);

  NavigateToPose::Goal nav_goal;
  nav_goal.pose = makePoseStamped(lookahead_x, lookahead_y, edge.entry_yaw, this->now());

  const std::string status_str =
    "Driving continuously through wormhole (" + edge.from_map + " -> " + edge.to_map + ")";

  auto send_opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  send_opts.feedback_callback =
    [this, status_cb, &status_str](
    GoalHandleNav2::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> fb)
    {
      if (status_cb) {
        status_cb(status_str, fb->distance_remaining, currentBatteryPct());
      }
    };

  auto goal_future = nav2_client_->async_send_goal(nav_goal, send_opts);
  while (rclcpp::ok()) {
    if (is_canceled && is_canceled()) {
      return WormholeResult::CANCELED;
    }
    if (goal_future.wait_for(50ms) == std::future_status::ready) {
      break;
    }
  }
  if (!rclcpp::ok()) {
    error_msg = "ROS shutting down";
    return WormholeResult::FAILED;
  }

  auto nav_handle = goal_future.get();
  if (!nav_handle) {
    error_msg = "Nav2 rejected NavigateToPose wormhole approach goal";
    return WormholeResult::FAILED;
  }

  auto result_future = nav2_client_->async_get_result(nav_handle);
  const double trigger_radius = std::max(0.45, edge.overlap_radius);
#ifdef HAS_DOOR_MANAGER
  DoorApproachWatch door_watch;
#endif

  while (rclcpp::ok()) {
    if (is_canceled && is_canceled()) {
      nav2_client_->async_cancel_goal(nav_handle);
      result_future.wait_for(600ms);
      std::this_thread::sleep_for(150ms);
      return WormholeResult::CANCELED;
    }

#ifdef HAS_BATTERY_GUARD
    if (battery_guard_ && battery_guard_->isDepleted()) {
      nav2_client_->async_cancel_goal(nav_handle);
      result_future.wait_for(600ms);
      std::this_thread::sleep_for(150ms);
      bool dummy_cancel = false;
      if (!battery_guard_->waitForBatterySwapIfDepleted(status_cb, is_canceled, dummy_cancel)) {
        return WormholeResult::CANCELED;
      }
      return WormholeResult::DOOR_CLOSED_REPLAN;
    }
#endif

    if (!isEdgeStillOpen(edge.from_map, edge.to_map)) {
      RCLCPP_WARN(this->get_logger(),
        "[MID-RUN REPLAN] Door '%s <-> %s' closed mid-navigation! Cancelling approach and detouring!",
        edge.from_map.c_str(), edge.to_map.c_str());
      if (status_cb) {
        status_cb("MID-RUN REPLAN: Door closed -> re-routing!", 0.0f, currentBatteryPct());
      }
      nav2_client_->async_cancel_goal(nav_handle);
      std::this_thread::sleep_for(300ms);
      return WormholeResult::DOOR_CLOSED_REPLAN;
    }

    double rx = 0.0, ry = 0.0, ryaw = edge.entry_yaw;
    double dist_to_entry = 99.0;
    if (getRobotPoseInMap(rx, ry, ryaw)) {
      dist_to_entry = std::hypot(rx - edge.entry_x, ry - edge.entry_y);
      if (dist_to_entry <= trigger_radius) {
        RCLCPP_INFO(this->get_logger(),
          "Wormhole overlap entered (dist=%.2fm <= %.2fm): switching '%s' -> '%s' on the fly!",
          dist_to_entry, trigger_radius, edge.from_map.c_str(), edge.to_map.c_str());
        return switchMapOnTheFly(edge, ryaw, error_msg)
          ? WormholeResult::SWITCHED
          : WormholeResult::FAILED;
      }
    }

#ifdef HAS_DOOR_MANAGER
    if (door_mgr_ &&
      door_mgr_->checkBlockedDuringApproach(edge, trigger_radius, dist_to_entry, door_watch, status_cb))
    {
      nav2_client_->async_cancel_goal(nav_handle);
      result_future.wait_for(400ms);
      return WormholeResult::DOOR_CLOSED_REPLAN;
    }
#endif

    if (result_future.wait_for(50ms) == std::future_status::ready) {
      const auto wrapped = result_future.get();
      if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
        return switchMapOnTheFly(edge, edge.entry_yaw, error_msg)
          ? WormholeResult::SWITCHED
          : WormholeResult::FAILED;
      }
#ifdef HAS_BATTERY_GUARD
      if (battery_guard_ && battery_guard_->isDepleted()) {
        nav2_client_->async_cancel_goal(nav_handle);
        std::this_thread::sleep_for(300ms);
        bool dummy_cancel = false;
        if (!battery_guard_->waitForBatterySwapIfDepleted(status_cb, is_canceled, dummy_cancel)) {
          return WormholeResult::CANCELED;
        }
        return WormholeResult::DOOR_CLOSED_REPLAN;
      }
#endif
      if (!isEdgeStillOpen(edge.from_map, edge.to_map)) {
        return WormholeResult::DOOR_CLOSED_REPLAN;
      }
#ifdef HAS_DOOR_MANAGER
      if (door_mgr_ && door_mgr_->checkBlockedAfterFailure(edge, dist_to_entry)) {
        return WormholeResult::DOOR_CLOSED_REPLAN;
      }
#endif
      error_msg = "Nav2 wormhole approach ended with code " +
        std::to_string(static_cast<int>(wrapped.code));
      return WormholeResult::FAILED;
    }
  }

  error_msg = "ROS shutting down";
  return WormholeResult::FAILED;
}

bool MultiMapNavigator::navigateToPose(
  const geometry_msgs::msg::PoseStamped & pose,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  const std::string & phase_status,
  std::string & error_msg)
{
  was_canceled = false;
  if (!nav2_client_->wait_for_action_server(5s)) {
    error_msg = "/navigate_to_pose action server unavailable";
    return false;
  }

  NavigateToPose::Goal nav_goal;
  nav_goal.pose = pose;

  auto send_opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
  send_opts.feedback_callback =
    [this, status_cb, &phase_status](
    GoalHandleNav2::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> fb)
    {
      if (status_cb) {
        status_cb(phase_status, fb->distance_remaining, currentBatteryPct());
      }
    };

  while (rclcpp::ok()) {
    auto goal_future = nav2_client_->async_send_goal(nav_goal, send_opts);
    while (rclcpp::ok()) {
      if (is_canceled && is_canceled()) {
        was_canceled = true;
        return false;
      }
      if (goal_future.wait_for(100ms) == std::future_status::ready) {
        break;
      }
    }
    if (!rclcpp::ok()) {
      error_msg = "ROS shutting down";
      return false;
    }

    auto nav_handle = goal_future.get();
    if (!nav_handle) {
      error_msg = "Nav2 rejected NavigateToPose goal";
      return false;
    }

    bool swapped_and_retry = false;
    auto result_future = nav2_client_->async_get_result(nav_handle);
    while (rclcpp::ok()) {
      if (is_canceled && is_canceled()) {
        nav2_client_->async_cancel_goal(nav_handle);
        result_future.wait_for(600ms);
        std::this_thread::sleep_for(150ms);
        was_canceled = true;
        return false;
      }
#ifdef HAS_BATTERY_GUARD
      if (battery_guard_ && battery_guard_->isDepleted()) {
        nav2_client_->async_cancel_goal(nav_handle);
        result_future.wait_for(600ms);
        std::this_thread::sleep_for(150ms);
        if (!battery_guard_->waitForBatterySwapIfDepleted(status_cb, is_canceled, was_canceled)) {
          return false;
        }
        swapped_and_retry = true;
        break;
      }
#endif
      if (result_future.wait_for(100ms) == std::future_status::ready) {
        const auto wrapped = result_future.get();
        if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
          return true;
        }
        error_msg = "Nav2 NavigateToPose ended with code " +
          std::to_string(static_cast<int>(wrapped.code));
        return false;
      }
    }
    if (swapped_and_retry) {
      nav_goal.pose.header.stamp = this->now();
      continue;
    }
    break;
  }
  error_msg = "ROS shutting down";
  return false;
}

bool MultiMapNavigator::switchMapOnTheFly(
  const WormholeEdge & edge,
  double current_yaw,
  std::string & error_msg)
{
  std::optional<std::string> yaml_name;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    yaml_name = db_->getRoomMapYaml(edge.to_map);
  }
  if (!yaml_name.has_value()) {
    error_msg = "Missing map_yaml entry in rooms table for '" + edge.to_map + "'";
    return false;
  }

  const fs::path full_yaml = fs::path(maps_dir_) / yaml_name.value();
  if (!fs::exists(full_yaml)) {
    error_msg = "Map YAML does not exist on disk: " + full_yaml.string();
    return false;
  }

  if (!callLoadMap(full_yaml.string(), error_msg)) {
    return false;
  }

  const double origin_shift = std::hypot(
    edge.target_x - edge.entry_x,
    edge.target_y - edge.entry_y);

  if (origin_shift > 0.05) {
    std::this_thread::sleep_for(250ms);
    publishInitialPose(edge.target_x, edge.target_y, current_yaw);
    std::this_thread::sleep_for(650ms);
    clearCostmaps();
    std::this_thread::sleep_for(500ms);
  } else {
    std::this_thread::sleep_for(350ms);
    clearCostmaps();
    std::this_thread::sleep_for(400ms);
  }

  current_map_ = edge.to_map;
  publishCurrentMapAndMarkers();
  RCLCPP_INFO(this->get_logger(),
    "On-the-fly map switch '%s' -> '%s' completed (origin_shift=%.3fm)",
    edge.from_map.c_str(), edge.to_map.c_str(), origin_shift);
  return true;
}

bool MultiMapNavigator::callLoadMap(const std::string & map_yaml_path, std::string & error_msg)
{
  if (!load_map_client_->wait_for_service(5s)) {
    error_msg = "/map_server/load_map service unavailable";
    return false;
  }

  auto req = std::make_shared<nav2_msgs::srv::LoadMap::Request>();
  req->map_url = map_yaml_path;

  auto future = load_map_client_->async_send_request(req);
  if (future.wait_for(10s) != std::future_status::ready) {
    error_msg = "Timed out waiting for /map_server/load_map";
    return false;
  }

  const auto resp = future.get();
  if (resp->result != nav2_msgs::srv::LoadMap::Response::RESULT_SUCCESS) {
    error_msg = "map_server returned LoadMap error code " + std::to_string(resp->result);
    return false;
  }
  return true;
}

void MultiMapNavigator::publishInitialPose(double x, double y, double yaw)
{
  geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.frame_id = "map";
  msg.header.stamp = this->now();
  msg.pose.pose.position.x = x;
  msg.pose.pose.position.y = y;
  msg.pose.pose.orientation.z = std::sin(yaw * 0.5);
  msg.pose.pose.orientation.w = std::cos(yaw * 0.5);
  msg.pose.covariance[0] = 0.08;
  msg.pose.covariance[7] = 0.08;
  msg.pose.covariance[35] = 0.05;
  initial_pose_pub_->publish(msg);
}

void MultiMapNavigator::clearCostmaps()
{
  auto clear_one = [this](
    const rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr & client,
    const char * name)
  {
    if (!client->wait_for_service(2s)) {
      RCLCPP_WARN(this->get_logger(), "Costmap clear service '%s' unavailable.", name);
      return;
    }
    auto req = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
    auto fut = client->async_send_request(req);
    if (fut.wait_for(3s) != std::future_status::ready) {
      RCLCPP_WARN(this->get_logger(), "Costmap clear '%s' timed out.", name);
    }
  };
  clear_one(clear_global_client_, "/global_costmap/clear_entirely_global_costmap");
  clear_one(clear_local_client_, "/local_costmap/clear_entirely_local_costmap");
}

void MultiMapNavigator::publishCurrentMapAndMarkers()
{
  std::lock_guard<std::mutex> m_lk(marker_mtx_);
  std_msgs::msg::String msg;
  msg.data = current_map_;
  current_map_pub_->publish(msg);

  if (++cloud_tick_div_ >= 2) {
    cloud_tick_div_ = 0;
#ifdef HAS_DOOR_MANAGER
    if (door_mgr_) {
      door_mgr_->publishClosedDoorsCloud();
    }
#endif
#ifdef HAS_ZONE_MANAGER
    if (zone_mgr_) {
      zone_mgr_->publishZonesCloud();
    }
#endif
  }

  visualization_msgs::msg::MarkerArray arr;
  std::vector<WormholeEdge> edges;
  std::vector<RoomInfo> rooms;
  std::vector<ZoneInfo> zones;
  std::optional<LocationInfo> dock_loc;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    edges = cached_edges_;
    rooms = db_->getAllRooms();
    zones = cached_zones_;
    dock_loc = db_->getLocation("charging_dock");
  }

  const auto stamp = this->now();
  if (!cleared_legacy_markers_) {
    visualization_msgs::msg::Marker del;
    del.header.frame_id = "map";
    del.header.stamp = stamp;
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(del);
    cleared_legacy_markers_ = true;
  }

  int mid = 0;
  for (const auto & r : rooms) {
    if (r.name == current_map_) {
      visualization_msgs::msg::Marker room_lbl;
      room_lbl.header.frame_id = "map";
      room_lbl.header.stamp = stamp;
      room_lbl.ns = "room_name";
      room_lbl.id = mid++;
      room_lbl.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      room_lbl.action = visualization_msgs::msg::Marker::ADD;
      room_lbl.pose.position.x = r.spawn_x;
      room_lbl.pose.position.y = r.spawn_y;
      room_lbl.pose.position.z = 1.40;
      room_lbl.scale.z = 0.55;
      room_lbl.color.r = 0.05f;
      room_lbl.color.g = 0.25f;
      room_lbl.color.b = 0.88f;
      room_lbl.color.a = 1.0f;
      room_lbl.text = r.label;
      arr.markers.push_back(room_lbl);
      break;
    }
  }

  if (dock_loc.has_value()) {
    const double dx = dock_loc->x;
    const double dy = dock_loc->y;
    auto add_dock_box = [&](double px, double py, double pz, double sx, double sy, double sz,
        float r, float g, float b, float a) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "map";
        m.header.stamp = stamp;
        m.ns = "charging_dock";
        m.id = mid++;
        m.type = visualization_msgs::msg::Marker::CUBE;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = px;
        m.pose.position.y = py;
        m.pose.position.z = pz;
        m.pose.orientation.w = 1.0;
        m.scale.x = sx;
        m.scale.y = sy;
        m.scale.z = sz;
        m.color.r = r;
        m.color.g = g;
        m.color.b = b;
        m.color.a = a;
        arr.markers.push_back(m);
      };

    add_dock_box(dx + 0.06, dy, 0.008, 1.04, 0.76, 0.016, 0.11f, 0.13f, 0.16f, 0.92f);
    add_dock_box(dx - 0.44, dy, 0.020, 0.035, 0.76, 0.010, 0.06f, 0.94f, 0.44f, 0.98f);
    add_dock_box(dx + 0.06, dy + 0.365, 0.020, 1.04, 0.035, 0.010, 0.06f, 0.94f, 0.44f, 0.98f);
    add_dock_box(dx + 0.06, dy - 0.365, 0.020, 1.04, 0.035, 0.010, 0.06f, 0.94f, 0.44f, 0.98f);
    add_dock_box(dx + 0.02, dy, 0.022, 0.70, 0.09, 0.008, 0.16f, 1.00f, 0.52f, 0.98f);
    add_dock_box(dx + 0.58, dy, 0.18, 0.16, 0.58, 0.36, 0.15f, 0.17f, 0.22f, 0.95f);
    add_dock_box(dx + 0.49, dy, 0.33, 0.03, 0.46, 0.055, 0.12f, 1.00f, 0.48f, 1.0f);

    visualization_msgs::msg::Marker dock_lbl;
    dock_lbl.header.frame_id = "map";
    dock_lbl.header.stamp = stamp;
    dock_lbl.ns = "charging_dock";
    dock_lbl.id = mid++;
    dock_lbl.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    dock_lbl.action = visualization_msgs::msg::Marker::ADD;
    dock_lbl.pose.position.x = dx + 0.20;
    dock_lbl.pose.position.y = dy;
    dock_lbl.pose.position.z = 0.62;
    dock_lbl.scale.z = 0.24;
    dock_lbl.color.r = 0.10f;
    dock_lbl.color.g = 0.98f;
    dock_lbl.color.b = 0.48f;
    dock_lbl.color.a = 1.0f;
    dock_lbl.text = "CHARGING DOCK";
    arr.markers.push_back(dock_lbl);
  }

  bool door_animating = false;
  std::string marker_sig = current_map_ + "|";
#ifdef HAS_DOOR_MANAGER
  if (door_mgr_) {
    door_mgr_->appendDoorMarkers(arr, edges, stamp, mid, marker_sig, door_animating);
  }
#else
  (void)edges;
#endif
#ifdef HAS_ZONE_MANAGER
  if (zone_mgr_) {
    zone_mgr_->appendZoneMarkers(arr, zones, current_map_, stamp, marker_sig);
  }
#else
  (void)zones;
#endif

  if (door_animating || marker_sig != last_marker_sig_ || ++marker_tick_div_ >= 10) {
    last_marker_sig_ = marker_sig;
    marker_tick_div_ = 0;
    marker_pub_->publish(arr);
  }
}

void MultiMapNavigator::autoWormholeMonitor()
{
  double rx = 0.0, ry = 0.0, ryaw = 0.0;
  if (!getRobotPoseInMap(rx, ry, ryaw)) {
    return;
  }

#ifdef HAS_ZONE_MANAGER
  if (zone_mgr_) {
    zone_mgr_->updateZoneSpeedThrottle(rx, ry);
  }
#endif
#ifdef HAS_DOOR_MANAGER
  if (door_mgr_) {
    door_mgr_->checkAutoReopen(rx, ry);
  }
#endif

  if (!auto_wormhole_switch_ || goal_active_.load() || switching_map_.load()) {
    return;
  }

  std::vector<WormholeEdge> edges;
  {
    std::lock_guard<std::mutex> lk(db_mtx_);
    edges = cached_edges_;
  }
  for (const auto & edge : edges) {
    if (!edge.is_open || edge.from_map != current_map_) {
      continue;
    }
    const double dx = rx - edge.entry_x;
    const double dy = ry - edge.entry_y;
    const double ux = std::cos(edge.entry_yaw);
    const double uy = std::sin(edge.entry_yaw);
    const double forward_dist = dx * ux + dy * uy;
    const double lateral_dist = std::abs(-dx * uy + dy * ux);

    if (forward_dist >= 0.15 && forward_dist <= 0.85 && lateral_dist <= 0.85) {
      if (switching_map_.exchange(true)) {
        return;
      }
      RCLCPP_INFO(this->get_logger(),
        "[Auto-Wormhole] Detected doorway crossing '%s' -> '%s' (forward=%.2fm); loading next map...",
        edge.from_map.c_str(), edge.to_map.c_str(), forward_dist);
      std::thread([this, edge, ryaw]() {
        struct SwitchGuard
        {
          std::atomic<bool> & flag;
          ~SwitchGuard() { flag.store(false); }
        } sguard{switching_map_};
        std::string err;
        if (!switchMapOnTheFly(edge, ryaw, err)) {
          RCLCPP_WARN(this->get_logger(), "[Auto-Wormhole] Map switch failed: %s", err.c_str());
        }
      }).detach();
      return;
    }
  }
}

bool MultiMapNavigator::getRobotPoseInMap(double & x, double & y, double & yaw) const
{
  try {
    const auto tf = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
    x = tf.transform.translation.x;
    y = tf.transform.translation.y;
    yaw = quatToYaw(tf.transform.rotation);
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

geometry_msgs::msg::PoseStamped MultiMapNavigator::makePoseStamped(
  double x, double y, double yaw, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.header.stamp = stamp;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.z = std::sin(yaw * 0.5);
  pose.pose.orientation.w = std::cos(yaw * 0.5);
  return pose;
}

double MultiMapNavigator::quatToYaw(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace mobile_robot_multimap

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mobile_robot_multimap::MultiMapNavigator>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

### Step 5.3: Create Slim Modular Python `MultiMapNavigator` Node (`scripts/multi_map_navigator.py`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/multi_map_navigator.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/multi_map_navigator.py
```

Paste and save:

```python
#!/usr/bin/env python3
"""
================================================================================
Milestone 5 — Python MultiMapNavigator Action Server
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Distance-weighted Dijkstra routing across open SQLite wormholes,
semantic location lookup, /navigate_to_pose + /goal_pose RViz bridge,
live max_speed dynamic reconfigure, and 5 Hz Auto-Wormhole map switching.
================================================================================
"""

import math
import os
import threading
import time
from typing import Optional, Tuple

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import SetParameters

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Quaternion
from mobile_robot_msgs.action import MultiMapNavigate
from mobile_robot_multimap.rviz_markers import build_wormhole_markers
from mobile_robot_multimap.wormhole_db import WormholeDatabase, WormholeEdge
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap, LoadMap
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

try:
    from mobile_robot_multimap.door_manager import DoorManager
except ImportError:
    DoorManager = None

try:
    from mobile_robot_multimap.zone_manager import ZoneManager
except ImportError:
    ZoneManager = None

try:
    from mobile_robot_multimap.battery_guard import BatteryGuard
except ImportError:
    BatteryGuard = None

try:
    from mobile_robot_multimap.patrol_manager import PatrolManager
except ImportError:
    PatrolManager = None


def quat_to_yaw(q: Quaternion) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MultiMapNavigatorPy(Node):
    def __init__(self):
        super().__init__("multi_map_navigator")
        self.cb_group = ReentrantCallbackGroup()

        db_path = self.declare_parameter("database_path", "").value
        self.maps_dir = self.declare_parameter("maps_directory", "").value
        self.current_map = self.declare_parameter("initial_map", "hall").value
        self.bt_nav_action_name = self.declare_parameter(
            "bt_nav_action_name", "/bt_navigator/navigate_to_pose"
        ).value
        self.auto_wormhole_switch = bool(self.declare_parameter("auto_wormhole_switch", True).value)
        self.auto_door_detect = bool(self.declare_parameter("auto_door_detect", True).value)
        self.full_runtime_minutes = float(self.declare_parameter("full_runtime_minutes", 7.0).value)
        self.charge_time_seconds = float(self.declare_parameter("charge_time_seconds", 30.0).value)
        self.low_battery_threshold = float(self.declare_parameter("low_battery_threshold", 15.0).value)
        self.dock_resume_threshold = float(self.declare_parameter("dock_resume_threshold", 95.0).value)
        self.safety_margin_pct = float(self.declare_parameter("safety_margin_pct", 5.0).value)
        self.max_speed = max(0.05, min(1.0, float(self.declare_parameter("max_speed", 0.35).value)))
        self.user_max_speed = self.max_speed
        self.robot_nominal_speed = float(self.declare_parameter("robot_nominal_speed", self.max_speed).value)
        self.auto_resume_after_charge = bool(self.declare_parameter("auto_resume_after_charge", True).value)
        self.reset_doors_on_startup = bool(self.declare_parameter("reset_doors_on_startup", True).value)
        self.reset_zones_on_startup = bool(self.declare_parameter("reset_zones_on_startup", True).value)
        self.force_goal_param = bool(self.declare_parameter("force_goal", False).value)

        if not db_path or not self.maps_dir:
            raise RuntimeError("Both 'database_path' and 'maps_directory' parameters must be set.")

        self.db = WormholeDatabase(db_path)
        if not self.db.open_ok:
            raise RuntimeError(f"Failed to open SQLite DB '{db_path}': {self.db.last_error}")

        if self.reset_doors_on_startup:
            if self.db.reset_all_doors_open():
                self.get_logger().info("Reset all wormhole doors to OPEN on startup.")
            else:
                self.get_logger().warn(f"Failed resetting doors on startup: {self.db.last_error}")
        if self.reset_zones_on_startup:
            if self.db.reset_default_zones():
                self.get_logger().info(
                    "[Startup] Cleared session zones & disabled default zones (set reset_zones_on_startup:=false to persist)."
                )
            else:
                self.get_logger().warn(f"Failed resetting zones on startup: {self.db.last_error}")

        self._db_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._worker_lock = threading.Lock()
        self._scan_lock = threading.Lock()
        self._marker_lock = threading.Lock()
        self._latest_scan = None
        self._preempt_requested = False
        self.cached_edges = self.db.get_all_edges(only_open=False)
        self.cached_zones = self.db.get_all_zones(only_enabled=False)
        self._cleared_legacy_markers = False
        self._marker_tick_div = 10
        self._last_marker_sig = ""
        self._cloud_tick_div = 0
        self._goal_active = False
        self._switching_map = False

        self.add_on_set_parameters_callback(self._on_param_change)

        self.nav2_client = ActionClient(self, NavigateToPose, self.bt_nav_action_name, callback_group=self.cb_group)
        self.self_client = ActionClient(self, MultiMapNavigate, "multi_map_navigate", callback_group=self.cb_group)
        self.load_map_client = self.create_client(LoadMap, "/map_server/load_map", callback_group=self.cb_group)
        self.clear_global_client = self.create_client(
            ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap", callback_group=self.cb_group
        )
        self.clear_local_client = self.create_client(
            ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap", callback_group=self.cb_group
        )
        self.controller_param_client = self.create_client(
            SetParameters, "/controller_server/set_parameters", callback_group=self.cb_group
        )
        self.diff_drive_param_client = self.create_client(
            SetParameters, "/diff_drive_controller/set_parameters", callback_group=self.cb_group
        )

        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data, callback_group=self.cb_group)
        self.create_subscription(PoseStamped, "/goal_pose", self._on_goal_pose_bridge, 10, callback_group=self.cb_group)

        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.current_map_pub = self.create_publisher(String, "/current_map", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/wormhole_markers", 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.battery_guard = BatteryGuard(self) if BatteryGuard is not None else None
        self.door_mgr = DoorManager(self, auto_door_detect=self.auto_door_detect) if DoorManager is not None else None
        self.zone_mgr = ZoneManager(self) if ZoneManager is not None else None
        self.patrol_mgr = PatrolManager(self) if PatrolManager is not None else None

        self.action_server = ActionServer(
            self,
            MultiMapNavigate,
            "multi_map_navigate",
            execute_callback=self.execute_goal,
            goal_callback=self.handle_goal,
            cancel_callback=self.handle_cancel,
            callback_group=self.cb_group,
        )
        self.nav2_proxy_server = ActionServer(
            self,
            NavigateToPose,
            "navigate_to_pose",
            execute_callback=self.execute_nav2_proxy_goal,
            goal_callback=self.handle_nav2_proxy_goal,
            cancel_callback=self.handle_nav2_proxy_cancel,
            callback_group=self.cb_group,
        )

        self.create_timer(0.1, self._publish_current_map_and_markers, callback_group=self.cb_group)
        self.create_timer(0.2, self._auto_wormhole_monitor, callback_group=self.cb_group)
        threading.Thread(target=self._apply_max_speed, args=(self.max_speed, True), daemon=True).start()

        self.get_logger().info(
            f"MultiMapNavigator (Python Modular Dijkstra) ready | map='{self.current_map}', "
            f"max_speed={self.max_speed:.2f}m/s | modules="
            f"[doors={'on' if self.door_mgr else 'off'}, zones={'on' if self.zone_mgr else 'off'}, "
            f"battery={'on' if self.battery_guard else 'off'}, patrol={'on' if self.patrol_mgr else 'off'}]"
        )

    def _apply_max_speed(self, speed: float, wait_long: bool = False, update_user_speed: bool = True) -> None:
        clamped = max(0.05, min(1.0, float(speed)))
        self.max_speed = clamped
        if update_user_speed:
            self.user_max_speed = clamped
        self.robot_nominal_speed = clamped

        timeout = 2.0 if wait_long else 0.3
        if self.diff_drive_param_client.wait_for_service(timeout_sec=timeout):
            dd_req = SetParameters.Request()
            for name, val in (
                ("linear.x.max_velocity", max(1.0, clamped)),
                ("linear.x.min_velocity", -max(1.0, clamped)),
            ):
                p = Parameter()
                p.name = name
                p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=val)
                dd_req.parameters.append(p)
            self.diff_drive_param_client.call_async(dd_req)

        if not self.controller_param_client.wait_for_service(timeout_sec=timeout):
            return
        req = SetParameters.Request()
        p = Parameter()
        p.name = "FollowPath.desired_linear_vel"
        p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=clamped)
        req.parameters.append(p)
        self.controller_param_client.call_async(req)
        self.get_logger().info(
            f"[Dynamic Speed] FollowPath.desired_linear_vel = {clamped:.2f} m/s (diff_drive limit unlocked)"
        )

    def _on_param_change(self, params) -> SetParametersResult:
        for p in params:
            if p.name == "full_runtime_minutes" and p.value > 0.0:
                self.full_runtime_minutes = float(p.value)
            elif p.name == "charge_time_seconds" and p.value > 0.0:
                self.charge_time_seconds = float(p.value)
            elif p.name == "low_battery_threshold":
                self.low_battery_threshold = float(p.value)
            elif p.name == "dock_resume_threshold":
                self.dock_resume_threshold = float(p.value)
            elif p.name == "safety_margin_pct":
                self.safety_margin_pct = float(p.value)
            elif p.name == "max_speed":
                if float(p.value) < 0.05 or float(p.value) > 1.0:
                    return SetParametersResult(successful=False, reason="max_speed must be in [0.05, 1.0] m/s")
                self.max_speed = float(p.value)
                self.user_max_speed = self.max_speed
                self.robot_nominal_speed = self.max_speed
                threading.Thread(
                    target=self._apply_max_speed, args=(self.max_speed, False, True), daemon=True
                ).start()
            elif p.name == "robot_nominal_speed" and p.value > 0.0:
                self.robot_nominal_speed = float(p.value)
            elif p.name == "auto_resume_after_charge":
                self.auto_resume_after_charge = bool(p.value)
            elif p.name == "auto_wormhole_switch":
                self.auto_wormhole_switch = bool(p.value)
            elif p.name == "auto_door_detect":
                self.auto_door_detect = bool(p.value)
                if self.door_mgr is not None:
                    self.door_mgr.auto_door_detect = self.auto_door_detect
            elif p.name == "reset_doors_on_startup":
                self.reset_doors_on_startup = bool(p.value)
            elif p.name == "reset_zones_on_startup":
                self.reset_zones_on_startup = bool(p.value)
            elif p.name == "force_goal":
                self.force_goal_param = bool(p.value)
        return SetParametersResult(successful=True)

    def _on_scan(self, msg: LaserScan) -> None:
        with self._scan_lock:
            self._latest_scan = msg

    def _get_latest_scan(self) -> Optional[LaserScan]:
        with self._scan_lock:
            return self._latest_scan

    def _current_battery_pct(self) -> float:
        return self.battery_guard.current_battery_pct() if self.battery_guard is not None else 100.0

    def _is_battery_depleted(self) -> bool:
        return self.battery_guard.is_depleted() if self.battery_guard is not None else False

    def _is_low_battery_detour_active(self) -> bool:
        return self.battery_guard.is_low_battery_detour_active() if self.battery_guard is not None else False

    def _wait_for_battery_swap_if_depleted(self, status_cb, is_canceled, phase_label: str) -> str:
        if self.battery_guard is None:
            return "resumed"
        return self.battery_guard.wait_for_battery_swap_if_depleted(status_cb, is_canceled, phase_label)

    def _detour_and_charge(self, status_cb, is_canceled) -> Tuple[bool, bool, str]:
        if self.battery_guard is None:
            return True, False, ""
        return self.battery_guard.detour_and_charge(status_cb, is_canceled)

    def _should_auto_resume_after_charge(self) -> bool:
        return self.auto_resume_after_charge

    def _on_goal_pose_bridge(self, msg: PoseStamped) -> None:
        with self._db_lock:
            target_room = self.db.find_room_at_point(msg.pose.position.x, msg.pose.position.y)
        if not target_room:
            self.get_logger().warn(
                f"[RViz /goal_pose Bridge] Point ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) outside rooms."
            )
            return
        self.get_logger().info(
            f"[RViz /goal_pose Bridge] Clicked ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) "
            f"-> room '{target_room}'; dispatching MultiMapNavigate!"
        )
        if not self.self_client.wait_for_server(timeout_sec=1.0):
            return
        g = MultiMapNavigate.Goal()
        g.target_map = target_room
        g.target_pose = msg
        if not g.target_pose.header.frame_id:
            g.target_pose.header.frame_id = "map"
        self.self_client.send_goal_async(g)

    def handle_goal(self, goal_request: MultiMapNavigate.Goal) -> GoalResponse:
        with self._db_lock:
            if goal_request.target_location:
                if (
                    not self.db.get_location(goal_request.target_location)
                    and not self.db.get_room_info(goal_request.target_location)
                ):
                    self.get_logger().warn(
                        f"Rejecting goal: unknown semantic location or room '{goal_request.target_location}'."
                    )
                    return GoalResponse.REJECT
            elif not goal_request.target_map or not self.db.room_exists(goal_request.target_map):
                self.get_logger().warn(f"Rejecting goal: unknown target_map '{goal_request.target_map}'.")
                return GoalResponse.REJECT
        with self._state_lock:
            if self._goal_active:
                self._preempt_requested = True
                self.get_logger().warn("Preempting active navigation task for incoming MultiMapNavigate goal.")
        return GoalResponse.ACCEPT

    def handle_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def execute_goal(self, goal_handle) -> MultiMapNavigate.Result:
        with self._worker_lock:
            with self._state_lock:
                self._goal_active = True
                self._preempt_requested = False
            try:
                return self._execute_goal_impl(goal_handle)
            finally:
                if self.battery_guard is not None:
                    self.battery_guard.publish_force_override(False)
                with self._state_lock:
                    self._goal_active = False

    def _is_edge_still_open(self, from_map: str, to_map: str) -> bool:
        if self.door_mgr is not None:
            return self.door_mgr.is_edge_still_open(from_map, to_map)
        with self._db_lock:
            for e in self.cached_edges:
                if e.from_map == from_map and e.to_map == to_map:
                    return e.is_open
        return False

    def _resolve_target(
        self, target_location: str, requested_map: str, requested_pose: PoseStamped
    ) -> Tuple[bool, str, PoseStamped, str, str]:
        if target_location:
            with self._db_lock:
                loc = self.db.get_location(target_location)
                room = None if loc else self.db.get_room_info(target_location)
            if loc:
                return True, loc.room_name, self._make_pose_stamped(loc.x, loc.y, loc.yaw), f"{loc.name} ({loc.room_name})", ""
            if room:
                return True, room.name, self._make_pose_stamped(room.spawn_x, room.spawn_y, 0.0), f"{room.label} ({room.name})", ""
            return False, "", PoseStamped(), "", f"Unknown target_location or room '{target_location}'"

        with self._db_lock:
            room = self.db.get_room_info(requested_map)
        if not room:
            return False, "", PoseStamped(), "", f"Unknown target_map '{requested_map}'"
        pose = requested_pose
        label = requested_map
        if (
            math.hypot(pose.pose.position.x, pose.pose.position.y) < 1e-4
            and abs(pose.pose.orientation.w) < 1e-4
        ):
            pose = self._make_pose_stamped(room.spawn_x, room.spawn_y, 0.0)
            label = f"{room.label} ({room.name})"
        if not pose.header.frame_id:
            pose.header.frame_id = "map"
        return True, requested_map, pose, label, ""

    def _execute_goal_impl(self, goal_handle) -> MultiMapNavigate.Result:
        goal = goal_handle.request
        result = MultiMapNavigate.Result()

        ok, resolved_map, resolved_pose, target_label, err = self._resolve_target(
            goal.target_location, goal.target_map, goal.target_pose
        )
        if not ok:
            result.success = False
            result.final_map = self.current_map
            result.message = err
            goal_handle.abort()
            return result

        skip_battery = (goal.target_location == "charging_dock") or (
            resolved_map == "hall"
            and math.hypot(resolved_pose.pose.position.x - 5.40, resolved_pose.pose.position.y + 1.20) <= 0.85
        )
        force_goal = bool(getattr(goal, "force_goal", False) or self.force_goal_param)
        if self.battery_guard is not None:
            self.battery_guard.publish_force_override(force_goal)
            self.battery_guard.publish_dock_approach(skip_battery)

        def status_cb(status_str: str, dist_rem: float, bat_pct: float):
            fb = MultiMapNavigate.Feedback()
            fb.current_map = self.current_map
            fb.status = status_str
            fb.distance_remaining = float(dist_rem)
            fb.battery_percentage = float(bat_pct)
            goal_handle.publish_feedback(fb)

        ok, canceled, err = self._execute_navigation_task(
            resolved_map, resolved_pose, target_label, skip_battery, force_goal,
            status_cb, lambda: goal_handle.is_cancel_requested or self._preempt_requested
        )
        if not ok:
            if canceled:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.message = "Goal canceled."
                else:
                    goal_handle.abort()
                    result.message = "Preempted by new goal."
            else:
                goal_handle.abort()
                result.message = err
                self.get_logger().error(err)
            result.success = False
            result.final_map = self.current_map
            return result

        result.success = True
        result.final_map = self.current_map
        result.message = f"Reached '{target_label}' in '{self.current_map}'."
        self.get_logger().info(result.message)
        goal_handle.succeed()
        return result

    def _execute_navigation_task(
        self,
        resolved_map: str,
        resolved_pose: PoseStamped,
        target_label: str,
        skip_battery: bool,
        force_goal: bool,
        status_cb,
        is_canceled,
    ) -> Tuple[bool, bool, str]:
        if self.battery_guard is not None:
            return self.battery_guard.execute_navigation_task(
                resolved_map, resolved_pose, target_label, skip_battery, force_goal, status_cb, is_canceled
            )
        return self._route_and_navigate(resolved_map, resolved_pose, status_cb, is_canceled)

    def _route_and_navigate(
        self, target_map: str, target_pose: PoseStamped, status_cb, is_canceled
    ) -> Tuple[bool, bool, str]:
        replan_guard = 0
        while self.current_map != target_map and replan_guard < 16:
            replan_guard += 1
            pose = self._get_robot_pose()
            rx, ry = (pose[0], pose[1]) if pose else (0.0, 0.0)
            with self._db_lock:
                path, est_dist = self.db.find_shortest_path(
                    self.current_map, target_map, rx, ry,
                    target_pose.pose.position.x, target_pose.pose.position.y,
                )
            if path:
                next_edge = path[0]
                hop_count = len(path)
            else:
                if self.door_mgr is not None:
                    with self._db_lock:
                        any_path, est_dist = self.db.find_shortest_path(
                            self.current_map, target_map, rx, ry,
                            target_pose.pose.position.x, target_pose.pose.position.y, only_open=False
                        )
                    if any_path and any_path[0].is_open:
                        next_edge = any_path[0]
                        hop_count = len(any_path)
                        self.get_logger().info(
                            f"[WAIT-AT-DOOR] Traversing open corridor '{next_edge.from_map} -> {next_edge.to_map}' "
                            f"toward closed doorway on route to '{target_map}'."
                        )
                    else:
                        ok_wait, canceled_wait, err_wait = self.door_mgr.wait_at_closed_door(
                            target_map, target_pose, status_cb, is_canceled
                        )
                        if ok_wait:
                            replan_guard = 0
                            continue
                        return False, canceled_wait, err_wait
                else:
                    return False, False, f"No open wormhole path found from '{self.current_map}' to '{target_map}'."

            self.get_logger().info(
                f"Dijkstra planned {hop_count}-hop route ({self.current_map} -> {target_map}, est_dist={est_dist:.2f}m)"
            )
            status, err = self._drive_through_wormhole(next_edge, status_cb, is_canceled)
            if status == "replan":
                self.get_logger().warn(
                    f"[MID-RUN REPLAN] Recomputing shortest open route '{self.current_map}' -> '{target_map}'..."
                )
                continue
            if status == "canceled":
                return False, True, "Canceled"
            if status != "switched":
                return False, False, err

        if self.current_map != target_map:
            return False, False, f"Exceeded maximum replanning attempts for '{target_map}'."

        final_pose = PoseStamped()
        final_pose.header = target_pose.header
        if not final_pose.header.frame_id:
            final_pose.header.frame_id = "map"
        final_pose.header.stamp = self.get_clock().now().to_msg()
        final_pose.pose = target_pose.pose
        return self._navigate_to_pose(
            final_pose, status_cb, is_canceled, f"Navigating to goal in '{self.current_map}'"
        )

    def _drive_through_wormhole(self, edge: WormholeEdge, status_cb, is_canceled) -> Tuple[str, str]:
        if not self.nav2_client.wait_for_server(timeout_sec=5.0):
            return "failed", "/navigate_to_pose action server unavailable"

        lookahead_x = edge.entry_x + 0.45 * math.cos(edge.entry_yaw)
        lookahead_y = edge.entry_y + 0.45 * math.sin(edge.entry_yaw)

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = self._make_pose_stamped(lookahead_x, lookahead_y, edge.entry_yaw)
        status_str = f"Driving continuously through wormhole ({edge.from_map} -> {edge.to_map})"

        def on_fb(fb_msg):
            if status_cb:
                status_cb(status_str, fb_msg.feedback.distance_remaining, self._current_battery_pct())

        send_fut = self.nav2_client.send_goal_async(nav_goal, feedback_callback=on_fb)
        while rclpy.ok() and not send_fut.done():
            if is_canceled():
                return "canceled", "Canceled"
            time.sleep(0.05)
        if not rclpy.ok():
            return "failed", "ROS shutting down"

        nav_handle = send_fut.result()
        if not nav_handle or not nav_handle.accepted:
            return "failed", "Nav2 rejected NavigateToPose wormhole approach goal"

        res_fut = nav_handle.get_result_async()
        trigger_radius = max(0.45, edge.overlap_radius)
        blocked_since = None

        while rclpy.ok():
            if is_canceled():
                self._cancel_nav2_and_wait(nav_handle, res_fut)
                return "canceled", "Canceled"

            if self._is_battery_depleted():
                self._cancel_nav2_and_wait(nav_handle, res_fut)
                wait_res = self._wait_for_battery_swap_if_depleted(status_cb, is_canceled, status_str)
                if wait_res == "canceled":
                    return "canceled", "Canceled"
                if wait_res == "resumed":
                    return "replan", ""
                return "failed", "Battery depleted wait aborted"

            if not self._is_edge_still_open(edge.from_map, edge.to_map):
                self.get_logger().warn(
                    f"[MID-RUN REPLAN] Door '{edge.from_map} <-> {edge.to_map}' closed mid-navigation! "
                    f"Cancelling approach and detouring!"
                )
                if status_cb:
                    status_cb("MID-RUN REPLAN: Door closed -> re-routing!", 0.0, self._current_battery_pct())
                self._cancel_nav2_and_wait(nav_handle, res_fut)
                return "replan", ""

            pose = self._get_robot_pose()
            dist_to_entry = 99.0
            if pose:
                rx, ry, ryaw = pose
                dist_to_entry = math.hypot(rx - edge.entry_x, ry - edge.entry_y)
                if dist_to_entry <= trigger_radius:
                    self.get_logger().info(
                        f"Wormhole overlap entered (dist={dist_to_entry:.2f}m <= {trigger_radius:.2f}m): "
                        f"switching '{edge.from_map}' -> '{edge.to_map}' on the fly!"
                    )
                    ok, err = self._switch_map_on_the_fly(edge, ryaw)
                    return ("switched" if ok else "failed"), err

            if self.door_mgr is not None:
                auto_replan, blocked_since = self.door_mgr.check_blocked_during_approach(
                    edge, trigger_radius, dist_to_entry, blocked_since, status_cb
                )
                if auto_replan:
                    self._cancel_nav2_and_wait(nav_handle, res_fut)
                    return "replan", ""

            if res_fut.done():
                wrapped = res_fut.result()
                if wrapped and wrapped.status == 4:
                    ok, err = self._switch_map_on_the_fly(edge, edge.entry_yaw)
                    return ("switched" if ok else "failed"), err
                if not self._is_edge_still_open(edge.from_map, edge.to_map):
                    return "replan", ""
                if self.door_mgr is not None and self.door_mgr.check_blocked_after_failure(edge, dist_to_entry):
                    return "replan", ""
                return "failed", f"Nav2 wormhole approach ended with status {wrapped.status if wrapped else -1}"

            time.sleep(0.05)

        return "failed", "ROS shutting down"

    def _cancel_nav2_and_wait(self, nav_handle, res_fut) -> None:
        cancel_fut = nav_handle.cancel_goal_async()
        deadline = time.monotonic() + 0.6
        while rclpy.ok() and (not res_fut.done() or not cancel_fut.done()) and time.monotonic() < deadline:
            time.sleep(0.03)
        time.sleep(0.15)

    def _navigate_to_pose(
        self, pose: PoseStamped, status_cb, is_canceled, phase_status: str
    ) -> Tuple[bool, bool, str]:
        if not self.nav2_client.wait_for_server(timeout_sec=5.0):
            return False, False, "/navigate_to_pose action server unavailable"

        while rclpy.ok():
            if self._is_battery_depleted():
                wait_res = self._wait_for_battery_swap_if_depleted(status_cb, is_canceled, phase_status)
                if wait_res == "canceled":
                    return False, True, "Canceled"
                if wait_res != "resumed":
                    return False, False, "Battery depleted wait aborted"

            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = PoseStamped()
            nav_goal.pose.header = pose.header
            nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
            nav_goal.pose.pose = pose.pose

            def on_fb(fb_msg):
                if status_cb:
                    status_cb(phase_status, fb_msg.feedback.distance_remaining, self._current_battery_pct())

            send_fut = self.nav2_client.send_goal_async(nav_goal, feedback_callback=on_fb)
            while rclpy.ok() and not send_fut.done():
                if is_canceled():
                    return False, True, "Canceled"
                time.sleep(0.05)
            if not rclpy.ok():
                return False, False, "ROS shutting down"

            nav_handle = send_fut.result()
            if not nav_handle or not nav_handle.accepted:
                return False, False, "Nav2 rejected NavigateToPose goal"

            res_fut = nav_handle.get_result_async()
            resumed_from_swap = False
            while rclpy.ok() and not res_fut.done():
                if is_canceled():
                    self._cancel_nav2_and_wait(nav_handle, res_fut)
                    return False, True, "Canceled"
                if self._is_battery_depleted():
                    self._cancel_nav2_and_wait(nav_handle, res_fut)
                    wait_res = self._wait_for_battery_swap_if_depleted(status_cb, is_canceled, phase_status)
                    if wait_res == "canceled":
                        return False, True, "Canceled"
                    if wait_res == "resumed":
                        resumed_from_swap = True
                        break
                    return False, False, "Battery depleted wait aborted"
                time.sleep(0.05)
            if resumed_from_swap:
                continue
            if not rclpy.ok():
                return False, False, "ROS shutting down"

            wrapped = res_fut.result()
            if wrapped and wrapped.status == 4:
                return True, False, ""
            return False, False, f"Nav2 NavigateToPose ended with status {wrapped.status if wrapped else -1}"

        return False, False, "ROS shutting down"

    def _switch_map_on_the_fly(self, edge: WormholeEdge, current_yaw: float) -> Tuple[bool, str]:
        with self._db_lock:
            yaml_name = self.db.get_room_map_yaml(edge.to_map)
        if not yaml_name:
            return False, f"Missing map_yaml entry for '{edge.to_map}'"

        full_yaml = os.path.join(self.maps_dir, yaml_name)
        if not os.path.exists(full_yaml):
            return False, f"Map YAML does not exist on disk: {full_yaml}"

        if not self.load_map_client.wait_for_service(timeout_sec=5.0):
            return False, "/map_server/load_map service unavailable"

        req = LoadMap.Request()
        req.map_url = full_yaml
        fut = self.load_map_client.call_async(req)
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not fut.done():
            return False, "Timed out waiting for /map_server/load_map"

        resp = fut.result()
        if not resp or resp.result != LoadMap.Response.RESULT_SUCCESS:
            return False, f"map_server returned LoadMap error {resp.result if resp else -1}"

        origin_shift = math.hypot(edge.target_x - edge.entry_x, edge.target_y - edge.entry_y)
        if origin_shift > 0.05:
            time.sleep(0.25)
            self._publish_initial_pose(edge.target_x, edge.target_y, current_yaw)
            time.sleep(0.65)
            self._clear_costmaps()
            time.sleep(0.50)
        else:
            time.sleep(0.35)
            self._clear_costmaps()
            time.sleep(0.40)

        self.current_map = edge.to_map
        self._publish_current_map_and_markers()
        self.get_logger().info(
            f"On-the-fly map switch '{edge.from_map}' -> '{edge.to_map}' completed (origin_shift={origin_shift:.3f}m)"
        )
        return True, ""

    def _publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
        msg.pose.covariance[0] = 0.08
        msg.pose.covariance[7] = 0.08
        msg.pose.covariance[35] = 0.05
        self.initial_pose_pub.publish(msg)

    def _clear_costmaps(self) -> None:
        for client in (self.clear_global_client, self.clear_local_client):
            if client.wait_for_service(timeout_sec=2.0):
                fut = client.call_async(ClearEntireCostmap.Request())
                deadline = time.monotonic() + 3.0
                while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
                    time.sleep(0.02)

    def _publish_current_map_and_markers(self) -> None:
        with self._marker_lock:
            msg = String()
            msg.data = self.current_map
            self.current_map_pub.publish(msg)

            self._cloud_tick_div += 1
            if self._cloud_tick_div >= 2:
                self._cloud_tick_div = 0
                if self.door_mgr is not None:
                    self.door_mgr.publish_closed_doors_cloud()
                if self.zone_mgr is not None:
                    self.zone_mgr.publish_zones_cloud()

            with self._db_lock:
                edges = list(self.cached_edges) if self.door_mgr is not None else []
                rooms = self.db.get_all_rooms()
                zones = list(self.cached_zones) if self.zone_mgr is not None else []
                dock_loc = self.db.get_location("charging_dock")

            clear_legacy = not self._cleared_legacy_markers
            self._cleared_legacy_markers = True
            door_angles = self.door_mgr.door_angles if self.door_mgr is not None else {}
            prev_angles = dict(door_angles)
            sig = f"{self.current_map}|" + "".join("1" if e.is_open else "0" for e in edges if e.from_map <= e.to_map)
            sig += "".join(
                f";{z.name}:{z.zone_type}:{len(z.vertices)}"
                for z in zones
                if z.enabled and z.room_name == self.current_map and len(z.vertices) >= 3
            )
            arr = build_wormhole_markers(
                self.current_map, rooms, edges, dock_loc,
                door_angles, self.get_clock().now().to_msg(), clear_legacy, zones=zones
            )
            animating = any(abs(door_angles.get(k, 0.0) - prev_angles.get(k, 0.0)) > 1e-6 for k in door_angles)
            self._marker_tick_div += 1
            if clear_legacy or animating or sig != self._last_marker_sig or self._marker_tick_div >= 10:
                self._last_marker_sig = sig
                self._marker_tick_div = 0
                self.marker_pub.publish(arr)

    def _auto_wormhole_monitor(self) -> None:
        pose = self._get_robot_pose()
        if not pose:
            return
        rx, ry, ryaw = pose
        if self.zone_mgr is not None:
            self.zone_mgr.update_zone_speed_throttle(rx, ry)

        with self._db_lock:
            edges = list(self.cached_edges)

        if self.door_mgr is not None:
            self.door_mgr.check_auto_reopen(rx, ry, edges)

        if not self.auto_wormhole_switch:
            return
        with self._state_lock:
            if self._goal_active or self._switching_map:
                return

        for edge in edges:
            if not edge.is_open or edge.from_map != self.current_map:
                continue
            dx = rx - edge.entry_x
            dy = ry - edge.entry_y
            ux = math.cos(edge.entry_yaw)
            uy = math.sin(edge.entry_yaw)
            forward_dist = dx * ux + dy * uy
            lateral_dist = abs(-dx * uy + dy * ux)
            if 0.15 <= forward_dist <= 0.85 and lateral_dist <= 0.85:
                with self._state_lock:
                    if self._goal_active or self._switching_map:
                        return
                    self._switching_map = True

                self.get_logger().info(
                    f"[Auto-Wormhole] Detected doorway crossing '{edge.from_map}' -> '{edge.to_map}' "
                    f"(forward={forward_dist:.2f}m); loading next map..."
                )

                def worker(e=edge, yaw=ryaw):
                    try:
                        ok, err = self._switch_map_on_the_fly(e, yaw)
                        if not ok:
                            self.get_logger().warn(f"[Auto-Wormhole] Map switch failed: {err}")
                    finally:
                        with self._state_lock:
                            self._switching_map = False

                threading.Thread(target=worker, daemon=True).start()
                return

    def handle_nav2_proxy_goal(self, goal_request: NavigateToPose.Goal) -> GoalResponse:
        gx = float(goal_request.pose.pose.position.x)
        gy = float(goal_request.pose.pose.position.y)
        with self._db_lock:
            target_room = self.db.find_room_at_point(gx, gy)
        if not target_room:
            self.get_logger().warn(f"[RViz Nav2 Goal] Rejecting ({gx:.2f}, {gy:.2f}): outside mapped rooms.")
            return GoalResponse.REJECT
        with self._state_lock:
            if self._goal_active:
                self._preempt_requested = True
                self.get_logger().info("[Preempt] New /navigate_to_pose goal -> preempting active mission.")
        return GoalResponse.ACCEPT

    def handle_nav2_proxy_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def execute_nav2_proxy_goal(self, goal_handle) -> NavigateToPose.Result:
        with self._worker_lock:
            with self._state_lock:
                self._goal_active = True
                self._preempt_requested = False
            try:
                return self._execute_nav2_proxy_impl(goal_handle)
            finally:
                with self._state_lock:
                    self._goal_active = False

    def _execute_nav2_proxy_impl(self, goal_handle) -> NavigateToPose.Result:
        goal = goal_handle.request
        result = NavigateToPose.Result()
        gx = float(goal.pose.pose.position.x)
        gy = float(goal.pose.pose.position.y)
        with self._db_lock:
            target_room = self.db.find_room_at_point(gx, gy)
            dock_loc = self.db.get_location("charging_dock")
        if not target_room:
            goal_handle.abort()
            return result

        target_pose = goal.pose
        if not target_pose.header.frame_id:
            target_pose.header.frame_id = "map"
        target_label = f"Nav2 Goal ({target_room})"
        is_dock_goal = False
        if (
            dock_loc is not None
            and target_room == dock_loc.room_name
            and math.hypot(gx - (dock_loc.x + 0.15), gy - dock_loc.y) <= 0.85
        ):
            target_pose = self._make_pose_stamped(dock_loc.x, dock_loc.y, dock_loc.yaw)
            target_label = "charging_dock"
            is_dock_goal = True
            self.get_logger().info(
                f"[RViz Nav2 Goal] Clicked ({gx:.2f}, {gy:.2f}) near charging_dock -> routing to dock ({dock_loc.x:.2f}, {dock_loc.y:.2f})!"
            )
        else:
            self.get_logger().info(
                f"[RViz Nav2 Goal] Routing across maps to ({gx:.2f}, {gy:.2f}) inside '{target_room}'."
            )

        if self.battery_guard is not None:
            self.battery_guard.publish_dock_approach(is_dock_goal)

        def status_cb(_st: str, dist_rem: float, _bat: float):
            fb = NavigateToPose.Feedback()
            rpose = self._get_robot_pose()
            if rpose is not None:
                fb.current_pose = self._make_pose_stamped(rpose[0], rpose[1], rpose[2])
            fb.distance_remaining = float(dist_rem)
            goal_handle.publish_feedback(fb)

        ok, canceled, err = self._execute_navigation_task(
            target_room,
            target_pose,
            target_label,
            is_dock_goal,
            self.force_goal_param,
            status_cb,
            lambda: goal_handle.is_cancel_requested or self._preempt_requested,
        )
        if not ok:
            if canceled and goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                self.get_logger().error(f"[RViz Nav2 Goal] Failed: {err}")
                goal_handle.abort()
            return result

        self.get_logger().info(f"[RViz Nav2 Goal] Goal succeeded -> reached '{target_label}' in '{self.current_map}'.")
        goal_handle.succeed()
        return result

    def _get_robot_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            return (
                tf.transform.translation.x,
                tf.transform.translation.y,
                quat_to_yaw(tf.transform.rotation),
            )
        except TransformException:
            return None

    def _make_pose_stamped(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        return pose


def main():
    rclpy.init()
    node = MultiMapNavigatorPy()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
```

```bash
chmod +x ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/multi_map_navigator.py
```

### Step 5.4: Create C++ CLI Client (`src/multi_map_client.cpp`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/multi_map_client.cpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/multi_map_client.cpp
```

Paste and save:

```cpp
/*
 * =============================================================================
 * Workshop 4 C++ Multi-Map Navigation & Patrol CLI Client (multi_map_client)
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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "mobile_robot_msgs/action/multi_map_navigate.hpp"
#include "mobile_robot_msgs/action/patrol_rooms.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using MultiMapNavigate = mobile_robot_msgs::action::MultiMapNavigate;
using PatrolRooms = mobile_robot_msgs::action::PatrolRooms;
using namespace std::chrono_literals;

static void printUsage()
{
  std::cerr
    << "Usage:\n"
    << "  1) By room or semantic location (optional --force overrides low battery):\n"
    << "     ros2 run mobile_robot_multimap multi_map_client <room_or_location> [--force]\n"
    << "     Example: ros2 run mobile_robot_multimap multi_map_client bedroom_2 --force\n"
    << "  2) By room + pose:\n"
    << "     ros2 run mobile_robot_multimap multi_map_client <target_map> <x> <y> [yaw_rad] [--force]\n"
    << "  3) Multi-waypoint patrol & schedule:\n"
    << "     ros2 run mobile_robot_multimap multi_map_client --patrol <t1> <t2> ... [--loops N] [--dwell S] [--return-dock] [--schedule S] [--force]\n"
    << "     Example: ros2 run mobile_robot_multimap multi_map_client --patrol hall kitchen bedroom_1 bedroom_2 charging_dock\n";
}

static int runPatrol(const rclcpp::Node::SharedPtr & node, const std::vector<std::string> & args)
{
  PatrolRooms::Goal patrol_goal;
  patrol_goal.loops = 1;
  patrol_goal.dwell_seconds = 1.0f;
  patrol_goal.return_to_dock = false;
  patrol_goal.force_goal = false;
  double schedule_sec = 0.0;

  for (size_t i = 0; i < args.size(); ++i) {
    if (args[i] == "--loops" && i + 1 < args.size()) {
      patrol_goal.loops = std::max(1, std::stoi(args[++i]));
    } else if (args[i] == "--dwell" && i + 1 < args.size()) {
      patrol_goal.dwell_seconds = std::max(0.0f, std::stof(args[++i]));
    } else if (args[i] == "--return-dock") {
      patrol_goal.return_to_dock = true;
    } else if (args[i] == "--force") {
      patrol_goal.force_goal = true;
    } else if (args[i] == "--schedule" && i + 1 < args.size()) {
      schedule_sec = std::max(0.0, std::stod(args[++i]));
    } else if (args[i].rfind("--", 0) != 0) {
      patrol_goal.targets.push_back(args[i]);
    }
  }

  if (patrol_goal.targets.empty()) {
    printUsage();
    return 1;
  }

  auto client = rclcpp_action::create_client<PatrolRooms>(node, "patrol_rooms");
  if (!client->wait_for_action_server(10s)) {
    RCLCPP_ERROR(node->get_logger(), "patrol_rooms action server not available.");
    return 1;
  }

  while (rclcpp::ok()) {
    auto opts = rclcpp_action::Client<PatrolRooms>::SendGoalOptions();
    opts.feedback_callback = [node](
      rclcpp_action::ClientGoalHandle<PatrolRooms>::SharedPtr,
      const std::shared_ptr<const PatrolRooms::Feedback> fb)
      {
        RCLCPP_INFO(node->get_logger(),
          "[Patrol Loop %d | Stop %d/%d '%s'] map='%s' | bat=%.0f%% | %s",
          fb->current_loop, fb->current_index + 1, fb->total_stops,
          fb->current_target.c_str(), fb->current_map.c_str(),
          fb->battery_percentage, fb->status.c_str());
      };

    auto gf = client->async_send_goal(patrol_goal, opts);
    if (rclcpp::spin_until_future_complete(node, gf) != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(node->get_logger(), "Failed to send PatrolRooms goal.");
      return 1;
    }
    auto handle = gf.get();
    if (!handle) {
      RCLCPP_ERROR(node->get_logger(), "PatrolRooms goal rejected by multi_map_navigator.");
      return 1;
    }

    auto rf = client->async_get_result(handle);
    if (rclcpp::spin_until_future_complete(node, rf) != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_ERROR(node->get_logger(), "Failed to retrieve PatrolRooms result.");
      return 1;
    }

    const auto wrapped = rf.get();
    RCLCPP_INFO(node->get_logger(),
      "[Patrol Result] success=%s | stops=%d | final_map='%s' | %s",
      wrapped.result->success ? "true" : "false",
      wrapped.result->stops_completed,
      wrapped.result->final_map.c_str(),
      wrapped.result->message.c_str());

    if (!wrapped.result->success || schedule_sec <= 0.0) {
      return wrapped.result->success ? 0 : 1;
    }
    RCLCPP_INFO(node->get_logger(),
      "[Patrol Schedule] Waiting %.1fs before next scheduled tour...", schedule_sec);
    std::this_thread::sleep_for(std::chrono::duration<double>(schedule_sec));
  }
  return 0;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("multi_map_client");

  if (argc >= 2 && std::string(argv[1]) == "--patrol") {
    std::vector<std::string> rest;
    for (int i = 2; i < argc; ++i) {
      rest.emplace_back(argv[i]);
    }
    const int rc = runPatrol(node, rest);
    rclcpp::shutdown();
    return rc;
  }

  std::vector<std::string> pos;
  bool force_goal = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--force") {
      force_goal = true;
    } else {
      pos.emplace_back(argv[i]);
    }
  }

  if (pos.empty() || pos.size() > 4) {
    printUsage();
    rclcpp::shutdown();
    return 1;
  }

  auto client = rclcpp_action::create_client<MultiMapNavigate>(node, "multi_map_navigate");
  if (!client->wait_for_action_server(10s)) {
    RCLCPP_ERROR(node->get_logger(), "multi_map_navigate action server not available.");
    rclcpp::shutdown();
    return 1;
  }

  MultiMapNavigate::Goal goal;
  goal.force_goal = force_goal;
  if (pos.size() == 1 || (pos.size() == 2 && pos[0] == "--loc")) {
    goal.target_location = (pos.size() == 1) ? pos[0] : pos[1];
  } else if (pos.size() >= 3) {
    goal.target_map = pos[0];
    const double x = std::stod(pos[1]);
    const double y = std::stod(pos[2]);
    const double yaw = (pos.size() >= 4) ? std::stod(pos[3]) : 0.0;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = node->now();
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation.z = std::sin(yaw * 0.5);
    goal.target_pose.pose.orientation.w = std::cos(yaw * 0.5);
  } else {
    printUsage();
    rclcpp::shutdown();
    return 1;
  }

  auto opts = rclcpp_action::Client<MultiMapNavigate>::SendGoalOptions();
  opts.feedback_callback = [node](
    rclcpp_action::ClientGoalHandle<MultiMapNavigate>::SharedPtr,
    const std::shared_ptr<const MultiMapNavigate::Feedback> fb)
    {
      RCLCPP_INFO(node->get_logger(),
        "[Feedback] map='%s' | bat=%.0f%% | %s | dist=%.2fm",
        fb->current_map.c_str(), fb->battery_percentage, fb->status.c_str(), fb->distance_remaining);
    };

  auto goal_fut = client->async_send_goal(goal, opts);
  if (rclcpp::spin_until_future_complete(node, goal_fut) != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "Failed to send goal.");
    rclcpp::shutdown();
    return 1;
  }

  auto handle = goal_fut.get();
  if (!handle) {
    RCLCPP_ERROR(node->get_logger(), "Goal rejected by multi_map_navigator.");
    rclcpp::shutdown();
    return 1;
  }

  auto res_fut = client->async_get_result(handle);
  if (rclcpp::spin_until_future_complete(node, res_fut) != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "Failed to retrieve goal result.");
    rclcpp::shutdown();
    return 1;
  }

  const auto wrapped = res_fut.get();
  RCLCPP_INFO(node->get_logger(),
    "Result: success=%s | final_map='%s' | %s",
    wrapped.result->success ? "true" : "false",
    wrapped.result->final_map.c_str(),
    wrapped.result->message.c_str());

  rclcpp::shutdown();
  return wrapped.result->success ? 0 : 1;
}
```

### Step 5.5: Create Python CLI Client (`scripts/send_multimap_goal.py`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/send_multimap_goal.py
chmod +x ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/send_multimap_goal.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/send_multimap_goal.py
```

Paste and save:

```python
#!/usr/bin/env python3
"""
================================================================================
Workshop 4 Python Multi-Map Navigation & Patrol CLI Client (send_multimap_goal.py)
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Helper CLI for MultiMapNavigate goals and multi-waypoint PatrolRooms tours.
================================================================================
"""

import math
import sys
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from mobile_robot_msgs.action import MultiMapNavigate, PatrolRooms


class MultiMapGoalSender(Node):
    def __init__(self):
        super().__init__('send_multimap_goal')
        self._client = ActionClient(self, MultiMapNavigate, 'multi_map_navigate')
        self._patrol_client = ActionClient(self, PatrolRooms, 'patrol_rooms')

    def send_goal(self, goal: MultiMapNavigate.Goal) -> bool:
        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('multi_map_navigate action server unavailable.')
            return False

        send_fut = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, send_fut)
        handle = send_fut.result()
        if not handle or not handle.accepted:
            self.get_logger().error('Goal rejected.')
            return False

        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        wrapped = res_fut.result()
        if wrapped is None or wrapped.result is None:
            self.get_logger().warn('Goal interrupted before result arrived.')
            return False
        result = wrapped.result
        self.get_logger().info(
            f"Completed: success={result.success}, final_map='{result.final_map}', msg='{result.message}'"
        )
        return result.success

    def send_patrol(self, goal: PatrolRooms.Goal, schedule_sec: float = 0.0) -> bool:
        if not self._patrol_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('patrol_rooms action server unavailable.')
            return False

        while rclpy.ok():
            send_fut = self._patrol_client.send_goal_async(goal, feedback_callback=self._on_patrol_feedback)
            rclpy.spin_until_future_complete(self, send_fut)
            handle = send_fut.result()
            if not handle or not handle.accepted:
                self.get_logger().error('PatrolRooms goal rejected.')
                return False

            res_fut = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_fut)
            wrapped = res_fut.result()
            if wrapped is None or wrapped.result is None:
                self.get_logger().warn('Patrol interrupted before result arrived.')
                return False
            res = wrapped.result
            self.get_logger().info(
                f"[Patrol Result] success={res.success}, stops={res.stops_completed}, "
                f"final_map='{res.final_map}', msg='{res.message}'"
            )
            if not res.success or schedule_sec <= 0.0:
                return res.success
            self.get_logger().info(f"[Patrol Schedule] Sleeping {schedule_sec:.1f}s before next tour...")
            time.sleep(schedule_sec)
        return True

    def _on_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f"[Feedback] map='{fb.current_map}' | bat={fb.battery_percentage:.0f}% | {fb.status} | dist={fb.distance_remaining:.2f}m"
        )

    def _on_patrol_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().info(
            f"[Patrol Loop {fb.current_loop} | Stop {fb.current_index + 1}/{fb.total_stops} '{fb.current_target}'] "
            f"map='{fb.current_map}' | bat={fb.battery_percentage:.0f}% | {fb.status}"
        )


def main():
    if len(sys.argv) >= 2 and sys.argv[1] == '--patrol':
        goal = PatrolRooms.Goal()
        goal.loops = 1
        goal.dwell_seconds = 1.0
        goal.return_to_dock = False
        goal.force_goal = False
        schedule_sec = 0.0
        args = sys.argv[2:]
        i = 0
        while i < len(args):
            a = args[i]
            if a == '--loops' and i + 1 < len(args):
                goal.loops = max(1, int(args[i + 1])); i += 2
            elif a == '--dwell' and i + 1 < len(args):
                goal.dwell_seconds = max(0.0, float(args[i + 1])); i += 2
            elif a == '--return-dock':
                goal.return_to_dock = True; i += 1
            elif a == '--force':
                goal.force_goal = True; i += 1
            elif a == '--schedule' and i + 1 < len(args):
                schedule_sec = max(0.0, float(args[i + 1])); i += 2
            elif not a.startswith('--'):
                goal.targets.append(a); i += 1
            else:
                i += 1
        if not goal.targets:
            print('Usage: send_multimap_goal.py --patrol <t1> <t2> ... [--loops N] [--dwell S] [--return-dock] [--schedule S] [--force]')
            sys.exit(1)
        rclpy.init()
        node = MultiMapGoalSender()
        ok = node.send_patrol(goal, schedule_sec)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0 if ok else 1)

    force_goal = '--force' in sys.argv[1:]
    pos = [a for a in sys.argv[1:] if a != '--force']

    if len(pos) not in (1, 2) and len(pos) < 3:
        print('Usage:\n'
              '  send_multimap_goal.py <room_or_location> [--force]\n'
              '  send_multimap_goal.py <target_map> <x> <y> [yaw_rad] [--force]\n'
              '  send_multimap_goal.py --patrol <t1> <t2> ... [--loops N] [--dwell S] [--return-dock] [--schedule S] [--force]')
        sys.exit(1)

    rclpy.init()
    node = MultiMapGoalSender()
    goal = MultiMapNavigate.Goal()
    goal.force_goal = force_goal

    if len(pos) == 1 or (len(pos) == 2 and pos[0] == '--loc'):
        goal.target_location = pos[0] if len(pos) == 1 else pos[1]
    else:
        goal.target_map = pos[0]
        x = float(pos[1])
        y = float(pos[2])
        yaw = float(pos[3]) if len(pos) >= 4 else 0.0
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = node.get_clock().now().to_msg()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal.target_pose.pose.orientation.w = math.cos(yaw * 0.5)

    ok = node.send_goal(goal)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
```

### ⚡ MILESTONE 5 VERIFICATION

> [!NOTE]
> **Run Checks 1–4 Below Right Here in Milestone 5:**
> Because `mobile_robot_msgs` was built in **Milestone 4**, you can syntax-check and smoke-test the Milestone 5 Python navigator and client directly via `python3` right now.

#### 1. Verify Python Navigator & Client Syntax
```bash
python3 -m py_compile \
  ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/multi_map_navigator.py \
  ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/send_multimap_goal.py && echo "Milestone 5 Python syntax OK"
```

#### 2. Standalone Navigator Smoke Test (Terminal 1 — Keep Running for Checks 3 & 4)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
export PYTHONPATH="$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap:$PYTHONPATH"
python3 ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/multi_map_navigator.py --ros-args \
  -p database_path:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db \
  -p maps_directory:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/maps
```
*(Expect `MultiMapNavigator (Python Modular Dijkstra) ready | map='hall' ...`)*

#### 3. Confirm Core Action Servers Are Advertised (Terminal 2)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 action list -t | grep -E "multi_map_navigate|navigate_to_pose"
```

#### 4. Verify Topics, Live `max_speed`, & Invalid-Goal Rejection (Terminal 2)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /current_map
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /wormhole_markers | grep -c "ns:"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param get /multi_map_navigator max_speed
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param set /multi_map_navigator max_speed 0.50
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
export PYTHONPATH="$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap:$PYTHONPATH"
python3 ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/send_multimap_goal.py unknown_room
```
*(Expect `[ERROR] ... [send_multimap_goal]: Goal rejected.` for `unknown_room` — confirming goal validation works even before launching Gazebo/Nav2. Press `Ctrl+C` in Terminal 1 when finished.)*

---

## <a id="milestone-6-simulated-robot-master-bringup-multi_map_navigation_bringup-launch-py-build--cross-room-navigation"></a>Milestone 6: Simulated Robot Master Bringup (`multi_map_navigation_bringup.launch.py`), Build & Cross-Room Navigation

* **Package**: `mobile_robot_multimap`
* **Features**: Unified `multi_map_navigation_bringup.launch.py` bringing up Gazebo (`classic`/`ign`/`gz`), AMCL, Nav2 (`multimap_nav2_params.yaml`), dual-stack navigator (`use_cpp:=true` / `use_py:=true`), battery watchdog, and respawn-enabled RViz2 HUD (`QT_QPA_PLATFORM=xcb`).

```mermaid
flowchart TD
    Bringup["multi_map_navigation_bringup.launch.py"] --> SimAndAMCL["multimap_world + map_server + amcl"]
    Bringup --> Nav2Stack["controller_server + planner_server + bt_navigator"]
    Bringup --> MultiMapNodes["multi_map_navigator + battery_dock_manager + rviz2"]
```

### Step 6.0: Create RViz2 Layout (`rviz/multimap_navigation.rviz`)

Dedicated RViz2 configuration (`Interact` doorway toggle, `/wormhole_markers`, `/battery_marker`, rotated map HUD, and Navigation 2 panel):

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/rviz
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/rviz/multimap_navigation.rviz
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/rviz/multimap_navigation.rviz
```

Paste and save:

```yaml
Panels:
  - Class: rviz_common/Displays
    Help Height: 0
    Name: Displays
    Property Tree Widget:
      Expanded:
        - /Global Options1
        - /TF1/Frames1
        - /TF1/Tree1
      Splitter Ratio: 0.5833333134651184
    Tree Height: 260
  - Class: rviz_common/Selection
    Name: Selection
  - Class: rviz_common/Tool Properties
    Expanded:
      - /Publish Point1
    Name: Tool Properties
    Splitter Ratio: 0.5886790156364441
  - Class: rviz_common/Views
    Expanded:
      - /Current View1
    Name: Views
    Splitter Ratio: 0.5
  - Class: nav2_rviz_plugins/Navigation 2
    Name: Navigation 2
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Image
      Enabled: true
      Max Value: 1
      Median window: 5
      Min Value: 0
      Name: Camera Image
      Normalize Range: true
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /camera/image_raw
      Value: true
    - Alpha: 0.5
      Cell Size: 1
      Class: rviz_default_plugins/Grid
      Color: 160; 160; 164
      Enabled: true
      Line Style:
        Line Width: 0.029999999329447746
        Value: Lines
      Name: Grid
      Normal Cell Count: 0
      Offset:
        X: 0
        Y: 0
        Z: 0
      Plane: XY
      Plane Cell Count: 10
      Reference Frame: <Fixed Frame>
      Value: true
    - Alpha: 1
      Class: rviz_default_plugins/RobotModel
      Collision Enabled: false
      Description File: ""
      Description Source: Topic
      Description Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /robot_description
      Enabled: true
      Links:
        All Links Enabled: true
        Expand Joint Details: false
        Expand Link Details: false
        Expand Tree: false
        Link Tree Style: Links in Alphabetic Order
        base_footprint:
          Alpha: 1
          Show Axes: false
          Show Trail: false
        base_link:
          Alpha: 1
          Show Axes: false
          Show Trail: false
          Value: true
        camera_link:
          Alpha: 1
          Show Axes: false
          Show Trail: false
          Value: true
        camera_optical_link:
          Alpha: 1
          Show Axes: false
          Show Trail: false
        front_left_wheel_link:
          Alpha: 1
          Show Axes: false
          Show Trail: false
          Value: true
        front_right_wheel_link:
          Alpha: 1
          Show Axes: false
          Show Trail: false
          Value: true
        imu_link:
          Alpha: 1
          Show Axes: false
          Show Trail: false
          Value: true
        lidar_link:
          Alpha: 1
          Show Axes: false
          Show Trail: false
          Value: true
        rear_left_wheel_link:
          Alpha: 1
          Show Axes: false
          Show Trail: false
          Value: true
        rear_right_wheel_link:
          Alpha: 1
          Show Axes: false
          Show Trail: false
          Value: true
      Mass Properties:
        Inertia: false
        Mass: false
      Name: RobotModel
      TF Prefix: ""
      Update Interval: 0
      Value: true
      Visual Enabled: true
    - Class: rviz_default_plugins/TF
      Enabled: false
      Frame Timeout: 15
      Frames:
        All Enabled: false
      Marker Scale: 1
      Name: TF
      Show Arrows: true
      Show Axes: true
      Show Names: false
      Tree:
        {}
      Update Interval: 0
      Value: false
    - Alpha: 1
      Autocompute Intensity Bounds: true
      Autocompute Value Bounds:
        Max Value: 10
        Min Value: -10
        Value: true
      Axis: Z
      Channel Name: intensity
      Class: rviz_default_plugins/LaserScan
      Color: 255; 255; 255
      Color Transformer: Intensity
      Decay Time: 0
      Enabled: true
      Invert Rainbow: false
      Max Color: 255; 255; 255
      Max Intensity: 0
      Min Color: 0; 0; 0
      Min Intensity: 0
      Name: LaserScan
      Position Transformer: XYZ
      Selectable: true
      Size (Pixels): 3
      Size (m): 0.009999999776482582
      Style: Points
      Topic:
        Depth: 5
        Durability Policy: Volatile
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Best Effort
        Value: /scan
      Use Fixed Frame: true
      Use rainbow: true
      Value: true
    - Alpha: 1
      Autocompute Intensity Bounds: true
      Autocompute Value Bounds:
        Max Value: 10
        Min Value: -10
        Value: true
      Axis: Z
      Channel Name: intensity
      Class: rviz_default_plugins/PointCloud2
      Color: 255; 255; 255
      Color Transformer: ""
      Decay Time: 0
      Enabled: true
      Invert Rainbow: false
      Max Color: 255; 255; 255
      Max Intensity: 4096
      Min Color: 0; 0; 0
      Min Intensity: 0
      Name: Bumper Hit
      Position Transformer: ""
      Selectable: true
      Size (Pixels): 3
      Size (m): 0.07999999821186066
      Style: Spheres
      Topic:
        Depth: 5
        Durability Policy: Volatile
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Best Effort
        Value: /mobile_base/sensors/bumper_pointcloud
      Use Fixed Frame: true
      Use rainbow: true
      Value: true
    - Alpha: 1
      Class: rviz_default_plugins/Map
      Color Scheme: map
      Draw Behind: true
      Enabled: true
      Name: Map
      Topic:
        Depth: 1
        Durability Policy: Transient Local
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /map
      Update Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /map_updates
      Use Timestamp: false
      Value: true
    - Alpha: 1
      Class: nav2_rviz_plugins/ParticleCloud
      Color: 0; 180; 0
      Enabled: true
      Max Arrow Length: 0.30000001192092896
      Min Arrow Length: 0.019999999552965164
      Name: Amcl Particle Swarm
      Shape: Arrow (Flat)
      Topic:
        Depth: 5
        Durability Policy: Volatile
        Filter size: 10
        History Policy: Keep Last
        Reliability Policy: Best Effort
        Value: /particle_cloud
      Value: true
    - Class: rviz_common/Group
      Displays:
        - Alpha: 0.30000001192092896
          Class: rviz_default_plugins/Map
          Color Scheme: costmap
          Draw Behind: false
          Enabled: true
          Name: Global Costmap
          Topic:
            Depth: 1
            Durability Policy: Transient Local
            Filter size: 10
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /global_costmap/costmap
          Update Topic:
            Depth: 5
            Durability Policy: Volatile
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /global_costmap/costmap_updates
          Use Timestamp: false
          Value: true
        - Alpha: 0.30000001192092896
          Class: rviz_default_plugins/Map
          Color Scheme: costmap
          Draw Behind: false
          Enabled: true
          Name: Downsampled Costmap
          Topic:
            Depth: 1
            Durability Policy: Transient Local
            Filter size: 10
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /downsampled_costmap
          Update Topic:
            Depth: 5
            Durability Policy: Volatile
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /downsampled_costmap_updates
          Use Timestamp: false
          Value: true
        - Alpha: 1
          Buffer Length: 1
          Class: rviz_default_plugins/Path
          Color: 255; 0; 0
          Enabled: true
          Head Diameter: 0.019999999552965164
          Head Length: 0.019999999552965164
          Length: 0.30000001192092896
          Line Style: Lines
          Line Width: 0.029999999329447746
          Name: Path
          Offset:
            X: 0
            Y: 0
            Z: 0
          Pose Color: 255; 85; 255
          Pose Style: Arrows
          Radius: 0.029999999329447746
          Shaft Diameter: 0.004999999888241291
          Shaft Length: 0.019999999552965164
          Topic:
            Depth: 5
            Durability Policy: Volatile
            Filter size: 10
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /plan
          Value: true
        - Alpha: 1
          Autocompute Intensity Bounds: true
          Autocompute Value Bounds:
            Max Value: 10
            Min Value: -10
            Value: true
          Axis: Z
          Channel Name: intensity
          Class: rviz_default_plugins/PointCloud2
          Color: 125; 125; 125
          Color Transformer: FlatColor
          Decay Time: 0
          Enabled: true
          Invert Rainbow: false
          Max Color: 255; 255; 255
          Max Intensity: 4096
          Min Color: 0; 0; 0
          Min Intensity: 0
          Name: VoxelGrid
          Position Transformer: XYZ
          Selectable: true
          Size (Pixels): 3
          Size (m): 0.05000000074505806
          Style: Boxes
          Topic:
            Depth: 5
            Durability Policy: Volatile
            Filter size: 10
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /global_costmap/voxel_marked_cloud
          Use Fixed Frame: true
          Use rainbow: true
          Value: true
        - Alpha: 1
          Class: rviz_default_plugins/Polygon
          Color: 25; 255; 0
          Enabled: false
          Name: Polygon
          Topic:
            Depth: 5
            Durability Policy: Volatile
            Filter size: 10
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /global_costmap/published_footprint
          Value: false
      Enabled: true
      Name: Global Planner
    - Class: rviz_common/Group
      Displays:
        - Alpha: 0.699999988079071
          Class: rviz_default_plugins/Map
          Color Scheme: costmap
          Draw Behind: false
          Enabled: true
          Name: Local Costmap
          Topic:
            Depth: 1
            Durability Policy: Transient Local
            Filter size: 10
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /local_costmap/costmap
          Update Topic:
            Depth: 5
            Durability Policy: Volatile
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /local_costmap/costmap_updates
          Use Timestamp: false
          Value: true
        - Alpha: 1
          Buffer Length: 1
          Class: rviz_default_plugins/Path
          Color: 0; 12; 255
          Enabled: true
          Head Diameter: 0.30000001192092896
          Head Length: 0.20000000298023224
          Length: 0.30000001192092896
          Line Style: Lines
          Line Width: 0.029999999329447746
          Name: Local Plan
          Offset:
            X: 0
            Y: 0
            Z: 0
          Pose Color: 255; 85; 255
          Pose Style: None
          Radius: 0.029999999329447746
          Shaft Diameter: 0.10000000149011612
          Shaft Length: 0.10000000149011612
          Topic:
            Depth: 5
            Durability Policy: Volatile
            Filter size: 10
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /local_plan
          Value: true
        - Class: rviz_default_plugins/MarkerArray
          Enabled: false
          Name: Trajectories
          Namespaces:
            {}
          Topic:
            Depth: 5
            Durability Policy: Volatile
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /marker
          Value: false
        - Alpha: 1
          Class: rviz_default_plugins/Polygon
          Color: 25; 255; 0
          Enabled: true
          Name: Polygon
          Topic:
            Depth: 5
            Durability Policy: Volatile
            Filter size: 10
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /local_costmap/published_footprint
          Value: true
        - Alpha: 1
          Autocompute Intensity Bounds: true
          Autocompute Value Bounds:
            Max Value: 10
            Min Value: -10
            Value: true
          Axis: Z
          Channel Name: intensity
          Class: rviz_default_plugins/PointCloud2
          Color: 255; 255; 255
          Color Transformer: RGB8
          Decay Time: 0
          Enabled: true
          Invert Rainbow: false
          Max Color: 255; 255; 255
          Max Intensity: 4096
          Min Color: 0; 0; 0
          Min Intensity: 0
          Name: VoxelGrid
          Position Transformer: XYZ
          Selectable: true
          Size (Pixels): 3
          Size (m): 0.009999999776482582
          Style: Flat Squares
          Topic:
            Depth: 5
            Durability Policy: Volatile
            Filter size: 10
            History Policy: Keep Last
            Reliability Policy: Reliable
            Value: /local_costmap/voxel_marked_cloud
          Use Fixed Frame: true
          Use rainbow: true
          Value: true
      Enabled: true
      Name: Controller
    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: MarkerArray
      Namespaces:
        {}
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /waypoints
      Value: true
    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: SafetyZoneMarkers
      Namespaces:
        {}
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /safety_zone_markers
      Value: true
    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: WormholeMarkers
      Namespaces:
        {}
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /wormhole_markers
      Value: true
    - Class: rviz_default_plugins/Marker
      Enabled: true
      Name: BatteryMarker
      Namespaces:
        {}
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /battery_marker
      Value: true
    - Class: rviz_default_plugins/InteractiveMarkers
      Enable Transparency: true
      Enabled: true
      Interactive Markers Namespace: /wormhole_interactive_markers
      Name: DoorToggleHandles
      Show Axes: false
      Show Descriptions: false
      Show Visual Aids: false
      Value: true
  Enabled: true
  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: map
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/Interact
      Hide Inactive Objects: true
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/FocusCamera
    - Class: rviz_default_plugins/Measure
      Line color: 128; 128; 0
    - Class: rviz_default_plugins/SetInitialPose
      Covariance x: 0.25
      Covariance y: 0.25
      Covariance yaw: 0.06853891909122467
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /initialpose
    - Class: rviz_default_plugins/PublishPoint
      Single click: true
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /clicked_point
    - Class: nav2_rviz_plugins/GoalTool
  Transformation:
    Current:
      Class: rviz_default_plugins/TF
  Value: true
  Views:
    Current:
      Angle: 0.0
      Class: rviz_default_plugins/TopDownOrtho
      Enable Stereo Rendering:
        Stereo Eye Separation: 0.05999999865889549
        Stereo Focal Distance: 1
        Swap Stereo Eyes: false
        Value: false
      Invert Z Axis: false
      Name: Current View
      Near Clip Distance: 0.009999999776482582
      Scale: 55
      Target Frame: <Fixed Frame>
      Value: TopDownOrtho (rviz_default_plugins)
      X: 0
      Y: 0
    Saved:
      - Angle: -1.5707999467849731
        Class: rviz_default_plugins/TopDownOrtho
        Invert Z Axis: false
        Name: Gazebo Forward (UP)
        Near Clip Distance: 0.01
        Scale: 160
        Target Frame: <Fixed Frame>
        Value: TopDownOrtho (rviz_default_plugins)
        X: 0
        Y: 0
      - Angle: 0.0
        Class: rviz_default_plugins/TopDownOrtho
        Invert Z Axis: false
        Name: Map North (UP)
        Near Clip Distance: 0.01
        Scale: 160
        Target Frame: <Fixed Frame>
        Value: TopDownOrtho (rviz_default_plugins)
        X: 0
        Y: 0
      - Class: rviz_default_plugins/Orbit
        Distance: 13.0
        Focal Point:
          X: 0
          Y: 0
          Z: 0
        Focal Shape Fixed Size: true
        Focal Shape Size: 0.05
        Invert Z Axis: false
        Name: 3D Forward UP (Perspective)
        Near Clip Distance: 0.01
        Pitch: 0.785398
        Target Frame: <Fixed Frame>
        Value: Orbit (rviz)
        Yaw: 3.14159
Window Geometry:
  Camera Image:
    collapsed: false
  Displays:
    collapsed: false
  Height: 932
  Hide Left Dock: false
  Hide Right Dock: true
  Navigation 2:
    collapsed: false
  QMainWindow State: 000000ff00000000fd00000004000000000000016a0000034afc020000000bfb0000001200530065006c0065006300740069006f006e00000001e10000009b0000005c00fffffffb0000001e0054006f006f006c002000500072006f007000650072007400690065007302000001ed000001df00000185000000a3fb000000120056006900650077007300200054006f006f02000001df000002110000018500000122fb000000200054006f006f006c002000500072006f0070006500720074006900650073003203000002880000011d000002210000017afb0000001800430061006d00650072006100200049006d006100670065010000003d000000d70000002800fffffffb000000100044006900730070006c006100790073010000011a00000141000000c900fffffffb0000002000730065006c0065006300740069006f006e00200062007500660066006500720200000138000000aa0000023a00000294fb00000014005700690064006500530074006500720065006f02000000e6000000d2000003ee0000030bfb0000000c004b0069006e0065006300740200000186000001060000030c00000261fb00000018004e0061007600690067006100740069006f006e002000320100000261000001260000012600fffffffb0000001e005200650061006c00730065006e0073006500430061006d00650072006100000002c6000000c10000000000000000000000010000010f0000034afc0200000003fb0000001e0054006f006f006c002000500072006f00700065007200740069006500730100000041000000780000000000000000fb0000000a00560069006500770073000000003d0000034a000000a400fffffffb0000001200530065006c0065006300740069006f006e010000025a000000b200000000000000000000000200000490000000a9fc0100000001fb0000000a00560069006500770073030000004e00000080000002e10000019700000003000004420000003efc0100000002fb0000000800540069006d00650100000000000004420000000000000000fb0000000800540069006d00650100000000000004500000000000000000000004990000034a00000004000000040000000800000008fc0000000100000002000000010000000a0054006f006f006c00730100000000ffffffff0000000000000000
  Selection:
    collapsed: false
  Tool Properties:
    collapsed: false
  Views:
    collapsed: true
  Width: 1545
  X: 375
  Y: 111
```

### Step 6.0b: Create Dedicated Workshop 4 Nav2 Config (`config/multimap_nav2_params.yaml`)

Dedicated Workshop 4 Nav2 parameters configuration stored under `mobile_robot_multimap/config/multimap_nav2_params.yaml` (required by `multi_map_navigation_bringup.launch.py` below).

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config/multimap_nav2_params.yaml
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config/multimap_nav2_params.yaml
```

Paste and save:

```yaml
# ==============================================================================
# Nav2 Stack Production Parameter Configuration (Mobile Robot Decoupled Architecture)
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# Tuned for: 4-Wheel Differential Drive Mobile Robot (0.40m x 0.30m)
# Frame Hierarchy: map -> odom -> base_footprint -> base_link -> lidar_link
# Output Topic: /cmd_vel_nav (multiplexed to /cmd_vel via twist_mux)
# ==============================================================================

# ==============================================================================
# 1. AMCL (Adaptive Monte Carlo Localization)
# ==============================================================================
amcl:
  ros__parameters:
    use_sim_time: True
    alpha1: 0.05
    alpha2: 0.05
    alpha3: 0.05
    alpha4: 0.05
    base_frame_id: "base_footprint"
    beam_skip_distance: 0.5
    beam_skip_error_threshold: 0.9
    beam_skip_threshold: 0.3
    do_beamskip: false
    global_frame_id: "map"
    lambda_short: 0.1
    laser_likelihood_max_dist: 2.0
    laser_max_range: 12.0
    laser_min_range: 0.15
    laser_model_type: "likelihood_field"
    max_beams: 120
    max_particles: 3000
    min_particles: 500
    odom_frame_id: "odom"
    pf_err: 0.02
    pf_z: 0.99
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    resample_interval: 1
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    save_pose_rate: 2.0
    sigma_hit: 0.10
    tf_broadcast: true
    transform_tolerance: 3.0
    update_min_a: 0.05
    update_min_d: 0.05
    z_hit: 0.90
    z_max: 0.05
    z_rand: 0.05
    z_short: 0.05
    scan_topic: /scan
    set_initial_pose: true
    always_reset_initial_pose: true
    initial_pose:
      x: 0.0
      y: 0.0
      z: 0.0
      yaw: 0.0

# ==============================================================================
# 2. Behavior Tree (BT) Navigator
# ==============================================================================
bt_navigator:
  ros__parameters:
    use_sim_time: True
    global_frame: map
    robot_base_frame: base_footprint
    odom_topic: /odom
    transform_tolerance: 3.0
    bt_loop_duration: 10
    default_server_timeout: 1000
    wait_for_service_timeout: 1000
    action_server_result_timeout: 900.0
    enable_groot_monitoring: false
    default_nav_to_pose_bt_xml: "/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml"
    default_nav_through_poses_bt_xml: "/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml"
    navigators: ["navigate_to_pose", "navigate_through_poses"]
    navigate_to_pose:
      plugin: "nav2_bt_navigator/NavigateToPoseNavigator"
    navigate_through_poses:
      plugin: "nav2_bt_navigator/NavigateThroughPosesNavigator"
    plugin_lib_names:
      - nav2_compute_path_to_pose_action_bt_node
      - nav2_compute_path_through_poses_action_bt_node
      - nav2_smooth_path_action_bt_node
      - nav2_follow_path_action_bt_node
      - nav2_spin_action_bt_node
      - nav2_wait_action_bt_node
      - nav2_assisted_teleop_action_bt_node
      - nav2_back_up_action_bt_node
      - nav2_drive_on_heading_bt_node
      - nav2_clear_costmap_service_bt_node
      - nav2_is_stuck_condition_bt_node
      - nav2_goal_reached_condition_bt_node
      - nav2_goal_updated_condition_bt_node
      - nav2_globally_updated_goal_condition_bt_node
      - nav2_is_path_valid_condition_bt_node
      - nav2_initial_pose_received_condition_bt_node
      - nav2_reinitialize_global_localization_service_bt_node
      - nav2_rate_controller_bt_node
      - nav2_distance_controller_bt_node
      - nav2_speed_controller_bt_node
      - nav2_truncate_path_action_bt_node
      - nav2_truncate_path_local_action_bt_node
      - nav2_goal_updater_node_bt_node
      - nav2_recovery_node_bt_node
      - nav2_pipeline_sequence_bt_node
      - nav2_round_robin_node_bt_node
      - nav2_transform_available_condition_bt_node
      - nav2_time_expired_condition_bt_node
      - nav2_path_expiring_timer_condition
      - nav2_distance_traveled_condition_bt_node
      - nav2_single_trigger_bt_node
      - nav2_goal_updated_controller_bt_node
      - nav2_is_battery_low_condition_bt_node
      - nav2_navigate_through_poses_action_bt_node
      - nav2_navigate_to_pose_action_bt_node
      - nav2_remove_passed_goals_action_bt_node
      - nav2_planner_selector_bt_node
      - nav2_controller_selector_bt_node
      - nav2_goal_checker_selector_bt_node
      - nav2_controller_cancel_bt_node
      - nav2_path_longer_on_approach_bt_node
      - nav2_wait_cancel_bt_node
      - nav2_spin_cancel_bt_node
      - nav2_back_up_cancel_bt_node
      - nav2_assisted_teleop_cancel_bt_node
      - nav2_drive_on_heading_cancel_bt_node

# ==============================================================================
# 3. Controller Server (Regulated Pure Pursuit Planner - Mobile Robot Standard)
# ==============================================================================
controller_server:
  ros__parameters:
    use_sim_time: True
    controller_frequency: 20.0
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.5
    min_theta_velocity_threshold: 0.001
    failure_tolerance: 0.5
    transform_tolerance: 3.0
    progress_checker_plugin: "progress_checker"
    goal_checker_plugins: ["general_goal_checker"]
    current_goal_checker: "general_goal_checker"
    controller_plugins: ["FollowPath"]

    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.10
      movement_time_allowance: 15.0

    general_goal_checker:
      stateful: True
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.20
      yaw_goal_tolerance: 0.40
      transform_tolerance: 3.0

    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: 0.35
      lookahead_dist: 0.50
      min_lookahead_dist: 0.35
      max_lookahead_dist: 0.90
      lookahead_time: 1.5
      rotate_to_heading_angular_vel: 1.0
      transform_tolerance: 3.0
      use_velocity_scaled_lookahead_dist: true
      min_approach_linear_velocity: 0.05
      approach_velocity_scaling_dist: 0.6
      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 0.6
      use_regulated_linear_velocity_scaling: true
      use_cost_regulated_linear_velocity_scaling: true
      regulated_linear_scaling_min_radius: 0.9
      regulated_linear_scaling_min_speed: 0.10
      use_fixed_curvature_lookahead: false
      curvature_lookahead_dist: 0.8
      use_rotate_to_heading: true
      rotate_to_heading_min_angle: 0.785
      max_angular_accel: 2.5
      max_robot_pose_search_dist: 10.0
      interpolate_curvature_after_goal: false
      cost_scaling_dist: 0.45
      cost_scaling_gain: 1.0
      inflation_cost_scaling_factor: 2.5
      prune_plan: true
      pruning_distance: 0.5

# ==============================================================================
# 4. Planner Server (Global Smac / NavFn Planner)
# ==============================================================================
planner_server:
  ros__parameters:
    expected_planner_frequency: 1.0
    use_sim_time: True
    transform_tolerance: 3.0
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      tolerance: 0.5
      use_astar: true
      allow_unknown: false

# ==============================================================================
# 5. Local Costmap Configuration (Expanded 5x5m with Navigable Inflation)
# ==============================================================================
local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 10.0       # 10.0 Hz obstacle layer computation
      publish_frequency: 5.0       # 5.0 Hz RViz visualizer streaming
      global_frame: odom
      robot_base_frame: base_footprint
      use_sim_time: True
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      robot_radius: 0.22
      track_unknown_space: false
      transform_tolerance: 3.0
      plugins: ["obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.5
          raytrace_min_range: 0.0
          obstacle_max_range: 3.0
          obstacle_min_range: 0.0
          observation_persistence: 0.0
          inf_is_valid: true
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.50
      always_send_full_costmap: True

# ==============================================================================
# 6. Global Costmap Configuration
# ==============================================================================
global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 2.0
      publish_frequency: 2.0
      global_frame: map
      robot_base_frame: base_footprint
      use_sim_time: True
      robot_radius: 0.22
      resolution: 0.05
      track_unknown_space: true
      transform_tolerance: 3.0
      transform_timeout: 3.0
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_topic: /map
        map_subscribe_transient_local: True
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.5
          raytrace_min_range: 0.0
          obstacle_max_range: 3.0
          obstacle_min_range: 0.0
          inf_is_valid: true
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.50
      always_send_full_costmap: True

# ==============================================================================
# 7. Behavior Server (Spin, BackUp, Wait Recoveries)
# ==============================================================================
behavior_server:
  ros__parameters:
    costmap_topic: local_costmap/costmap_raw
    footprint_topic: local_costmap/published_footprint
    cycle_frequency: 10.0
    behavior_plugins: ["spin", "backup", "wait"]
    spin:
      plugin: "nav2_behaviors/Spin"
    backup:
      plugin: "nav2_behaviors/BackUp"
    wait:
      plugin: "nav2_behaviors/Wait"
    global_frame: odom
    robot_base_frame: base_footprint
    transform_tolerance: 3.0
    use_sim_time: True
    simulate_ahead_time: 2.0
    max_rotational_vel: 0.8
    min_rotational_vel: 0.3
    rotational_acc_lim: 1.5

# ==============================================================================
# 8. Waypoint Follower Configuration
# ==============================================================================
waypoint_follower:
  ros__parameters:
    use_sim_time: True
    loop_rate: 1
    stop_on_failure: false
    waypoint_task_executor_plugin: "wait_at_waypoint"
    wait_at_waypoint:
      plugin: "nav2_waypoint_follower::WaitAtWaypoint"
      enabled: True
      waypoint_pause_duration: 200
```

### Step 6.1: Create Workshop 4 Master Launch File (`launch/multi_map_navigation_bringup.launch.py`)

Launches `multimap_world.launch.py` + `global_localization.launch.py` (`multimap_amcl.yaml`) + Nav2 (`multimap_nav2_params.yaml` with `door_barrier_layer`) + `multimap_navigation.rviz` + C++ or Python `multi_map_navigator` & `battery_dock_manager`.

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/launch
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/launch/multi_map_navigation_bringup.launch.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/launch/multi_map_navigation_bringup.launch.py
```

Paste and save:

```python
#!/usr/bin/env python3
"""
================================================================================
Workshop 4 Master Launch File: Multi-Map Home Navigation & Battery Auto-Docking
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Uses dedicated mobile_robot_multimap configs/launch/rviz without modifying
Workshop 1-3 packages.
================================================================================
"""

import os
import sqlite3
import subprocess
import time
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _cleanup_stale_multimap_nodes():
    targets = {
        'multi_map_navigator', 'multi_map_navigator.py',
        'battery_dock_manager', 'battery_dock_manager.py',
        'amcl', 'bt_navigator', 'controller_server',
        'planner_server', 'behavior_server', 'map_server',
        'waypoint_follower', 'lifecycle_manager',
        'twist_mux', 'twist_relay.py', 'joy_node', 'teleop_node',
    }
    try:
        out = subprocess.check_output(['ps', '-eo', 'pid=,args='], text=True)
    except Exception:
        return
    my_pid = os.getpid()
    for line in out.splitlines():
        parts = line.strip().split(None, 1)
        if len(parts) < 2:
            continue
        pid = int(parts[0])
        if pid == my_pid:
            continue
        argv = parts[1].split()
        if not argv:
            continue
        exe = os.path.basename(argv[0])
        is_direct = exe in targets
        is_py_node = (
            exe.startswith('python')
            and len(argv) > 1
            and os.path.basename(argv[1]) != 'ros2'
            and any(os.path.basename(tok) in targets for tok in argv[1:] if not tok.startswith('-'))
        )
        if is_direct or is_py_node:
            subprocess.run(['kill', '-TERM', str(pid)], capture_output=True)
    time.sleep(0.2)


def _lookup_room_info(db_path: str, room_name: str):
    conn = sqlite3.connect(db_path)
    cur = conn.cursor()
    cur.execute(
        "SELECT map_yaml, spawn_x, spawn_y FROM rooms WHERE name = ? LIMIT 1;",
        (room_name,),
    )
    row = cur.fetchone()
    conn.close()
    if not row:
        return f"{room_name}_map.yaml", 0.0, 0.0
    return row[0], float(row[1]), float(row[2])


def launch_setup(context, *args, **kwargs):
    _cleanup_stale_multimap_nodes()
    pkg_loc = get_package_share_directory('mobile_robot_localization')
    pkg_nav = get_package_share_directory('mobile_robot_navigation')
    pkg_bringup = get_package_share_directory('mobile_robot_bringup')
    pkg_multimap = get_package_share_directory('mobile_robot_multimap')

    initial_map = context.perform_substitution(LaunchConfiguration('initial_map')).strip()
    sim = context.perform_substitution(LaunchConfiguration('sim')).strip().lower()
    is_hardware = sim in ('hardware', 'real')
    raw_use_sim_time = context.perform_substitution(LaunchConfiguration('use_sim_time')).strip().lower()
    use_sim_time = 'false' if (is_hardware and raw_use_sim_time == 'auto') else (
        'false' if is_hardware else ('true' if raw_use_sim_time in ('auto', 'true', '1', 'yes') else 'false')
    )
    use_rviz = context.perform_substitution(LaunchConfiguration('use_rviz')).strip().lower() in ('true', '1', 'yes')
    gui = context.perform_substitution(LaunchConfiguration('gui')).strip()
    safety_zone = context.perform_substitution(LaunchConfiguration('safety_zone')).strip()
    port = context.perform_substitution(LaunchConfiguration('port')).strip()
    baudrate = context.perform_substitution(LaunchConfiguration('baudrate')).strip()

    use_py = context.perform_substitution(LaunchConfiguration('use_py')).strip().lower()
    use_cpp = context.perform_substitution(LaunchConfiguration('use_cpp')).strip().lower()
    lang = context.perform_substitution(LaunchConfiguration('lang')).strip().lower()
    run_python = (use_py in ('true', '1', 'yes')) or (use_cpp in ('false', '0', 'no')) or (lang in ('py', 'python'))

    nav_exec = 'multi_map_navigator.py' if run_python else 'multi_map_navigator'
    bat_exec = 'battery_dock_manager.py' if run_python else 'battery_dock_manager'

    full_runtime_minutes = float(context.perform_substitution(LaunchConfiguration('full_runtime_minutes')))
    charge_time_seconds = float(context.perform_substitution(LaunchConfiguration('charge_time_seconds')))
    low_battery_threshold = float(context.perform_substitution(LaunchConfiguration('low_battery_threshold')))
    dock_resume_threshold = float(context.perform_substitution(LaunchConfiguration('dock_resume_threshold')))
    initial_battery = float(context.perform_substitution(LaunchConfiguration('initial_battery')))
    max_speed = float(context.perform_substitution(LaunchConfiguration('max_speed')))
    reset_doors = context.perform_substitution(LaunchConfiguration('reset_doors_on_startup')).strip().lower() in ('true', '1', 'yes')
    reset_zones = context.perform_substitution(LaunchConfiguration('reset_zones_on_startup')).strip().lower() in ('true', '1', 'yes')

    sim_time_bool = use_sim_time.lower() in ('true', '1', 'yes')
    db_path = os.path.join(pkg_multimap, 'database', 'wormholes.db')
    maps_dir = os.path.join(pkg_multimap, 'maps')
    map_yaml, spawn_x, spawn_y = _lookup_room_info(db_path, initial_map)
    full_map_yaml = os.path.join(maps_dir, map_yaml)

    nav_params_path = os.path.join(pkg_multimap, 'config', 'multimap_nav2_params.yaml')
    amcl_config_path = os.path.join(pkg_multimap, 'config', 'multimap_amcl.yaml')
    rviz_config_path = os.path.join(pkg_multimap, 'rviz', 'multimap_navigation.rviz')
    bt_xml_path = os.path.join(pkg_nav, 'behavior_tree', 'simple_navigation_w_replanning_and_recoveries.xml')
    if not os.path.exists(bt_xml_path):
        bt_xml_path = '/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml'

    configured_params = RewrittenYaml(
        source_file=nav_params_path,
        root_key='',
        param_rewrites={
            'use_sim_time': use_sim_time,
            'autostart': 'true',
            'default_nav_to_pose_bt_xml': bt_xml_path,
            'default_bt_xml_filename': bt_xml_path,
        },
        convert_types=True,
    )

    if is_hardware:
        sim_world = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_bringup, 'launch', 'hardware_robot.launch.py')),
            launch_arguments={
                'port': port,
                'baudrate': baudrate,
                'use_cpp': 'false' if run_python else 'true',
                'launch_rviz': 'false',
            }.items(),
        )
    else:
        sim_world = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_multimap, 'launch', 'multimap_world.launch.py')),
            launch_arguments={
                'sim': sim,
                'world': 'big_home',
                'spawn_x': str(spawn_x),
                'spawn_y': str(spawn_y),
                'spawn_yaw': '0.0',
                'gui': gui,
                'use_rviz': 'false',
                'use_sim_time': use_sim_time,
                'safety_zone': safety_zone,
            }.items(),
        )

    localization = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_loc, 'launch', 'global_localization.launch.py')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'map': full_map_yaml,
                    'amcl_config': amcl_config_path,
                    'autostart': 'true',
                }.items(),
            )
        ],
    )

    nav_remaps = [('/cmd_vel', '/cmd_vel_nav')]
    nav_nodes = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                output='screen',
                parameters=[configured_params],
                remappings=nav_remaps,
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=[configured_params],
                remappings=nav_remaps,
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                parameters=[configured_params],
                remappings=nav_remaps,
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                parameters=[configured_params],
                remappings=nav_remaps + [
                    ('/goal_pose', '/bt_navigator/goal_pose_unused'),
                    ('/navigate_to_pose/_action/send_goal', '/bt_navigator/navigate_to_pose/_action/send_goal'),
                    ('/navigate_to_pose/_action/cancel_goal', '/bt_navigator/navigate_to_pose/_action/cancel_goal'),
                    ('/navigate_to_pose/_action/get_result', '/bt_navigator/navigate_to_pose/_action/get_result'),
                    ('/navigate_to_pose/_action/feedback', '/bt_navigator/navigate_to_pose/_action/feedback'),
                    ('/navigate_to_pose/_action/status', '/bt_navigator/navigate_to_pose/_action/status'),
                ],
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
                parameters=[configured_params],
                remappings=nav_remaps,
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[
                    {'use_sim_time': sim_time_bool},
                    {'autostart': True},
                    {'node_names': ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower']},
                    {'bond_timeout': 10.0},
                    {'attempt_respawn_reconnection': True},
                ],
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
        ],
    )

    multimap_actions = [
        Node(
            package='mobile_robot_multimap',
            executable=nav_exec,
            name='multi_map_navigator',
            output='screen',
            parameters=[
                {
                    'use_sim_time': sim_time_bool,
                    'database_path': db_path,
                    'maps_directory': maps_dir,
                    'initial_map': initial_map,
                    'full_runtime_minutes': full_runtime_minutes,
                    'charge_time_seconds': charge_time_seconds,
                    'low_battery_threshold': low_battery_threshold,
                    'dock_resume_threshold': dock_resume_threshold,
                    'max_speed': max_speed,
                    'reset_doors_on_startup': reset_doors,
                    'reset_zones_on_startup': reset_zones,
                    'bt_nav_action_name': '/bt_navigator/navigate_to_pose',
                }
            ],
        ),
    ]
    bat_exec_path = os.path.join(
        get_package_prefix('mobile_robot_multimap'),
        'lib',
        'mobile_robot_multimap',
        bat_exec,
    )
    if os.path.exists(bat_exec_path):
        multimap_actions.append(
            Node(
                package='mobile_robot_multimap',
                executable=bat_exec,
                name='battery_dock_manager',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': sim_time_bool,
                        'full_runtime_minutes': full_runtime_minutes,
                        'charge_time_seconds': charge_time_seconds,
                        'low_battery_threshold': low_battery_threshold,
                        'battery_percentage': initial_battery,
                    }
                ],
            )
        )
    multimap_nodes = TimerAction(
        period=5.0,
        actions=multimap_actions,
    )

    actions = [
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        sim_world,
        localization,
        nav_nodes,
        multimap_nodes,
    ]

    if use_rviz:
        actions.append(
            TimerAction(
                period=6.5,
                actions=[
                    Node(
                        package='rviz2',
                        executable='rviz2',
                        name='rviz2',
                        output='screen',
                        arguments=['-d', rviz_config_path],
                        parameters=[{'use_sim_time': sim_time_bool}],
                        additional_env={'QT_QPA_PLATFORM': 'xcb'},
                        respawn=True,
                        respawn_delay=2.0,
                    )
                ],
            )
        )

    if abs(spawn_x) > 1e-3 or abs(spawn_y) > 1e-3:
        pose_yaml = (
            f"{{header: {{frame_id: 'map'}}, pose: {{pose: {{position: {{x: {spawn_x}, y: {spawn_y}, z: 0.0}}, "
            f"orientation: {{w: 1.0}}}}}}}}"
        )
        actions.append(
            TimerAction(
                period=6.5,
                actions=[
                    ExecuteProcess(
                        cmd=['ros2', 'topic', 'pub', '/initialpose',
                             'geometry_msgs/msg/PoseWithCovarianceStamped', pose_yaml, '--once'],
                        output='log',
                    )
                ],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('initial_map', default_value='hall', description='Starting room name in wormholes.db'),
        DeclareLaunchArgument('sim', default_value='classic', description='Backend: classic, ign, gz, or hardware'),
        DeclareLaunchArgument('use_sim_time', default_value='auto', description='Use simulation clock (auto: true for sim, false for hardware)'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0', description='Serial port for real hardware (sim:=hardware)'),
        DeclareLaunchArgument('baudrate', default_value='115200', description='Serial baud rate for real hardware (sim:=hardware)'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Launch RViz2'),
        DeclareLaunchArgument('gui', default_value='true', description='Launch Gazebo GUI'),
        DeclareLaunchArgument('safety_zone', default_value='none', description='Safety zone node (py, cpp, or none)'),
        DeclareLaunchArgument('use_cpp', default_value='true', description='Use C++ multi_map_navigator & battery_dock_manager (default true)'),
        DeclareLaunchArgument('use_py', default_value='false', description='Set true to use Python rclpy implementations'),
        DeclareLaunchArgument('lang', default_value='', description='Optional alias: cpp or py'),
        DeclareLaunchArgument('full_runtime_minutes', default_value='7.0', description='Full battery runtime in minutes (dynamically changeable)'),
        DeclareLaunchArgument('charge_time_seconds', default_value='30.0', description='0->100% fast charge duration in seconds (dynamically changeable)'),
        DeclareLaunchArgument('low_battery_threshold', default_value='15.0', description='Low battery auto-dock trigger percentage'),
        DeclareLaunchArgument('dock_resume_threshold', default_value='95.0', description='Battery % before resuming queued mission after dock charge'),
        DeclareLaunchArgument('initial_battery', default_value='100.0', description='Initial battery percentage'),
        DeclareLaunchArgument('max_speed', default_value='0.35', description='Maximum navigation linear speed m/s (dynamically changeable)'),
        DeclareLaunchArgument('reset_doors_on_startup', default_value='true', description='Reset all doors to OPEN when navigator starts'),
        DeclareLaunchArgument('reset_zones_on_startup', default_value='true', description='Clear temporary zones and disable defaults on startup (set false to persist)'),
        OpaqueFunction(function=launch_setup),
    ])
```

### Step 6.2: Create `mobile_robot_multimap/CMakeLists.txt`

> [!NOTE]
> **Milestone 6 CMake Configuration:** Builds `wormhole_db_lib`, core `multi_map_navigator`, `multi_map_client`, `wormhole_recorder`, Python modules (`mobile_robot_multimap`), and all package assets (`database/`, `launch/`, `config/`, `rviz/`, `maps/`, `worlds/`, `models/`). *(If you cloned the full repo directly, your `CMakeLists.txt` already includes every milestone target.)*

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt
```

Paste and save:

```cmake
# ==============================================================================
# Milestone 6 — mobile_robot_multimap CMake Build Configuration
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# Builds wormhole_db_lib, multi_map_navigator, multi_map_client,
# wormhole_recorder, Python modules, launch files, maps, worlds & models.
# ==============================================================================

cmake_minimum_required(VERSION 3.8)
project(mobile_robot_multimap)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)
find_package(nav2_msgs REQUIRED)
find_package(mobile_robot_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(SQLite3 REQUIRED)

include_directories(include)

add_library(wormhole_db_lib
  src/wormhole_db.cpp
)
target_link_libraries(wormhole_db_lib
  SQLite::SQLite3
)

add_executable(multi_map_navigator
  src/multi_map_navigator.cpp
)
ament_target_dependencies(multi_map_navigator
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  interactive_markers
  nav2_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(multi_map_navigator
  wormhole_db_lib
)

add_executable(multi_map_client
  src/multi_map_client.cpp
)
ament_target_dependencies(multi_map_client
  rclcpp
  rclcpp_action
  geometry_msgs
  mobile_robot_msgs
)

add_executable(wormhole_recorder
  src/wormhole_recorder.cpp
)
ament_target_dependencies(wormhole_recorder
  ament_index_cpp
  rclcpp
  geometry_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(wormhole_recorder
  wormhole_db_lib
  SQLite::SQLite3
)

install(TARGETS
  wormhole_db_lib
  multi_map_navigator
  multi_map_client
  wormhole_recorder
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY database launch config rviz maps worlds models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/multi_map_navigator.py
  scripts/send_multimap_goal.py
  scripts/wormhole_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
```

### Step 6.3: Create `mobile_robot_multimap/package.xml`

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/package.xml
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/package.xml
```

Paste and save:

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>mobile_robot_multimap</name>
  <version>1.1.0</version>
  <description>Workshop 4: Multi-Map Navigation, Dijkstra Wormhole Routing, Semantic Locations, RViz Bridge &amp; Battery Auto-Docking</description>
  <maintainer email="rahul.r.joshua123@gmail.com">Rahul Ramasamy</maintainer>
  <license>MIT</license>

  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>ament_cmake_python</buildtool_depend>

  <depend>ament_index_cpp</depend>
  <depend>rclcpp</depend>
  <depend>rclcpp_action</depend>
  <depend>std_msgs</depend>
  <depend>std_srvs</depend>
  <depend>geometry_msgs</depend>
  <depend>nav_msgs</depend>
  <depend>sensor_msgs</depend>
  <depend>visualization_msgs</depend>
  <depend>interactive_markers</depend>
  <depend>cv_bridge</depend>
  <depend>nav2_msgs</depend>
  <depend>mobile_robot_msgs</depend>
  <depend>tf2</depend>
  <depend>tf2_ros</depend>
  <depend>libsqlite3-dev</depend>
  <depend>libopencv-dev</depend>

  <exec_depend>rclpy</exec_depend>
  <exec_depend>python3-yaml</exec_depend>
  <exec_depend>python3-numpy</exec_depend>
  <exec_depend>python3-opencv</exec_depend>
  <exec_depend>nav2_bringup</exec_depend>
  <exec_depend>nav2_amcl</exec_depend>
  <exec_depend>nav2_map_server</exec_depend>
  <exec_depend>nav2_lifecycle_manager</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>rviz2</exec_depend>
  <exec_depend>mobile_robot_bringup</exec_depend>
  <exec_depend>mobile_robot_mapping</exec_depend>
  <exec_depend>mobile_robot_localization</exec_depend>
  <exec_depend>mobile_robot_navigation</exec_depend>

  <test_depend>ament_lint_auto</test_depend>
  <test_depend>ament_lint_common</test_depend>

  <export>
    <build_type>ament_cmake</build_type>
    <gazebo_ros gazebo_model_path="${prefix}/models"/>
  </export>
</package>
```

### ⚡ MILESTONE 6 VERIFICATION — Master Bringup, Cross-Room Navigation & Live `max_speed`

Build first:
```bash
cd ~/ros2_multimap_navigation_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mobile_robot_msgs mobile_robot_multimap --symlink-install --parallel-workers 2
source install/setup.bash
```

#### Step A — Launch Full Navigation Stack (All Launch Arguments Reference)

| Launch Arg | Default | Description |
| :--- | :--- | :--- |
| `sim` | `classic` | `classic` (Gazebo 11), `ign` (Fortress), `gz` (Gz Sim), or `hardware` (real robot) |
| `use_cpp` / `use_py` / `lang` | `true` / `false` / `""` | Select C++ nodes (`use_cpp:=true`) or Python nodes (`use_py:=true` or `lang:=py`) |
| `initial_map` | `hall` | Starting room name from SQLite `rooms` table (spawns robot inside that room & loads its map) |
| `max_speed` | `0.35` | Default normal linear velocity `0.35 m/s` (`0.05..1.0 m/s`, live tunable via `ros2 param set`) |
| `reset_doors_on_startup` | `true` | Automatically resets all 18 directed wormholes to OPEN at launch |
| `reset_zones_on_startup` | `true` | Clears temporary session zones and disables defaults on relaunch (`false` keeps custom zones) |
| `full_runtime_minutes` | `7.0` | Minutes for a `100% -> 0%` active driving battery discharge |
| `charge_time_seconds` | `30.0` | Seconds for a `0% -> 100%` fast charge on `charging_dock` |
| `low_battery_threshold` | `15.0` | Battery `%` threshold triggering automatic return to `charging_dock` |
| `dock_resume_threshold` | `95.0` | Battery `%` required before auto-resuming a queued goal after recharge |
| `initial_battery` | `100.0` | Starting battery `%` at launch |
| `gui` / `use_rviz` / `safety_zone` | `true` / `true` / `none` | Headless flags + optional safety zone node (`none|py|cpp`) |
| `port` / `baudrate` | `/dev/ttyUSB0` / `115200` | Microcontroller serial port & baud rate when `sim:=hardware` |

*Launch Option 1 (Gazebo Classic + C++, default normal speed):*
```bash
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=classic use_cpp:=true
```
*Launch Option 2 (Gazebo Classic + Python):*
```bash
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=classic use_py:=true
```
*Launch Option 3 (Ignition Gazebo Fortress + C++):*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_cpp:=true
```
*Launch Option 4 (Ignition Gazebo Fortress + Python, starting inside `bedroom_3`):*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_py:=true initial_map:=bedroom_3
```
*Launch Option 5 (Modern Gazebo / Gz Sim + C++):*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_cpp:=true
```
*Launch Option 6 (Modern Gazebo / Gz Sim + Python):*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_py:=true
```

#### Step B — All Available CLI Navigation Commands (Separate Terminal Blocks)

1. **Navigate to ANY of the 13 Named Semantic Locations:**
   Available names: `charging_dock`, `hall_center`, `sofa`, `tv_area`, `master_bed`, `guest_bed`, `kids_bed`, `bathroom`, `study_desk`, `home_gym`, `dining_table`, `kitchen_counter`, `fridge`
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client master_bed
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client --loc fridge
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap send_multimap_goal.py kitchen_counter
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap send_multimap_goal.py charging_dock
```

2. **Navigate to ANY of the 8 Rooms by Name:**
   Available rooms: `hall`, `bedroom_1`, `bathroom`, `bedroom_2`, `study`, `bedroom_3`, `dining_room`, `kitchen`
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client bedroom_2
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap send_multimap_goal.py dining_room
```

3. **Navigate to Exact Coordinates `(target_map, x, y, yaw)` Across Rooms:**
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client bedroom_1 -6.5 6.0 1.57
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap send_multimap_goal.py study -8.5 -1.5 3.14
```

4. **Interactive RViz Cross-Room Clicking (`Nav2 Goal` AND `2D Goal Pose`):**
   - **RViz `Nav2 Goal` button (`/navigate_to_pose`):** `bt_navigator` runs internally on `/bt_navigator/navigate_to_pose`, while `multi_map_navigator` intercepts `/navigate_to_pose`. Clicking **Nav2 Goal** inside *any* room—even an unloaded room, OR clicking the emerald **`CHARGING DOCK`** pad from inside `bedroom_3`—automatically routes across rooms via Dijkstra, switches maps seamlessly at doorways, and finishes with **`Goal succeeded`** in RViz!
   - **RViz `2D Goal Pose` button (`/goal_pose`):** Resolved via `findRoomAtPoint(x, y)` and automatically dispatched to `MultiMapNavigate`.
   - **Action CLI equivalent for `/navigate_to_pose`:**
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 5.03, y: -0.61, z: 0.0}, orientation: {w: 1.0}}}}"
```

5. **Preempt Mid-Run & Dynamically Tune `max_speed` (`0.05..1.0 m/s`):**
   *Send a new goal while another goal is active to preempt immediately:*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap send_multimap_goal.py study
```
   *Increase or decrease speed live while moving (updates both `diff_drive_controller` & `FollowPath.desired_linear_vel`):*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param set /multi_map_navigator max_speed 0.65
```
   *Verify the active Nav2 controller velocity:*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param get /controller_server FollowPath.desired_linear_vel
```

6. **Next in Milestone 7 — Interactive Doors, `DoorManager` & LiDAR Auto-Detect:**
   - At Milestone 6, all 9 doorways are open and cross-room navigation uses core Dijkstra + continuous map switching.
   - Once you add `DoorManager` in **Milestone 7** below, interactive **Green/Red `OPEN`/`CLOSED` cubes** appear in RViz (**`Interact`** mode) alongside `/set_wormhole_state`, `/probe_door`, wait-at-closed-door, mid-run detouring, and LiDAR auto-door detection!

> [!TIP]
> **Continuous On-the-Fly Wormhole Switching (Manual Teleop Too!):**
> Even when driving manually or clicking near a doorway edge (`<= 0.55 m` overlap radius), `autoWormholeMonitor()` runs at `5 Hz`, calls `/map_server/load_map`, clears costmaps, and shifts `/current_map` without stopping the robot.

#### Step C — Verify `wormhole_recorder` CLI (C++ & Python) Against `wormholes.db`

Now that `mobile_robot_msgs` (Milestone 4) and `mobile_robot_multimap` (Step 6.2–6.3) are built, test the C++ and Python `wormhole_recorder` tools:

> [!NOTE]
> - **`list`, `add-room`, `record-location --coords`, `record-wormhole --entry-x ...`, and `remove-*`** work both offline and online (`src/mobile_robot_multimap/database/wormholes.db` is symlinked into `install/`).
> - **`record-location --click`** needs RViz running (for `/clicked_point`), and **`set-door`** / **`probe-door`** need `multi_map_navigator` running (Step A above).

1. **Inspect Rooms, Wormholes, Locations & Zones (`list`) — Python & C++:**
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py list
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder list
```

2. **Register a Custom Room (`add-room`) — Python & C++:**
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py add-room balcony balcony_map.yaml --label "Sun Balcony" --spawn 12.5 0.0
```
```bash
# Clean up before testing the C++ binary (or re-run directly to upsert):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py remove-room balcony
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder add-room balcony balcony_map.yaml --label "Sun Balcony" --spawn 12.5 0.0
```

3. **Record a Semantic Location (`--coords` Offline or `--click` in RViz) & Doorway Wormhole:**
```bash
# Exact coordinates (works immediately without waiting for an RViz click):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder record-location coffee_machine kitchen --desc "Espresso counter" --coords 10.2 -2.0 0.0
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder record-wormhole kitchen balcony --entry-x 11.8 --entry-y 0.0 --entry-yaw 0.0 --bidirectional
```
```bash
# Optional interactive RViz click (requires Step A RViz running + top-bar 'Publish Point' click):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py record-location coffee_machine kitchen --desc "Espresso counter" --click
```

4. **Clean Up Test `balcony` / `coffee_machine` Entries from `wormholes.db`:**
   *(Online `set-door` and `probe-door` service calls unlock next in **Milestone 7** after creating `DoorManager`.)*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder remove-wormhole kitchen balcony
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder remove-location coffee_machine
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder remove-room balcony
```

---

## <a id="milestone-7-dynamic-door-state-lidar-auto-detect-closed-doors-probe_door--mid-run-replan"></a>Milestone 7: Dynamic Door State, LiDAR Auto-Detect Closed Doors (`/probe_door`) & Mid-Run Replan

* **Package**: `mobile_robot_multimap`
* **Features**: Live doorway state (`/set_wormhole_state`, `set-door`, RViz **Interact** cube handles), animated red RViz door barriers + `/closed_doors_cloud` Nav2 barrier layer, `0.85 m` wait-at-closed-door + open-prefix corridor traversal, and `/scan` auto-detect closed doors (`/probe_door`).

```mermaid
flowchart TD
    DoorEvent["RViz Interact / /set_wormhole_state / LiDAR /scan"] --> DBUpdate["Update wormholes.db + /closed_doors_cloud"]
    DBUpdate --> RouteCheck{"Alternate Open Route?"}
    RouteCheck -->|"Yes"| Detour["Mid-Run Replan via Alternate Room"]
    RouteCheck -->|"No"| WaitDoor["Approach Open Prefix -> Wait 0.85m Outside Closed Door -> Resume on Open"]
```

### Step 7.0a: Create C++ `DoorManager` Header (`include/mobile_robot_multimap/door_manager.hpp`)

> [!NOTE]
> **Milestone 7 Modular Code:** Create `door_manager.hpp`, `door_manager.cpp`, and `mobile_robot_multimap/door_manager.py` below, then add `src/door_manager.cpp` to `CMakeLists.txt` in **Step 7.2** and rebuild to activate `/set_wormhole_state`, `/probe_door`, RViz interactive doorway cubes, `/closed_doors_cloud`, wait-at-closed-door, and LiDAR auto-door detection.

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/door_manager.hpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/door_manager.hpp
```

Paste and save:

```cpp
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
```

### Step 7.0b: Create C++ `DoorManager` Implementation (`src/door_manager.cpp`)

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/door_manager.cpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/door_manager.cpp
```

Paste and save:

```cpp
/*
 * ================================================================================
 * Milestone 7 — C++ DoorManager Implementation
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Implements dynamic doorway blocking, wait-at-closed-door logic, RViz
 * interactive doorway cubes, /closed_doors_cloud, and LiDAR auto-reopen.
 * ================================================================================
 */

#include "mobile_robot_multimap/door_manager.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <future>
#include <optional>
#include <thread>

#include "tf2/exceptions.h"

namespace mobile_robot_multimap
{

using namespace std::chrono_literals;

DoorManager::DoorManager(const NavigatorContext & ctx, bool auto_door_detect)
: ctx_(ctx), auto_door_detect_(auto_door_detect)
{
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    for (const auto & e : *ctx_.cached_edges) {
      if (e.from_map < e.to_map) {
        door_angles_[e.from_map + "|" + e.to_map] = e.is_open ? 0.0 : 1.0;
      }
    }
  }

  set_wormhole_srv_ = ctx_.node->create_service<mobile_robot_msgs::srv::SetWormholeState>(
    "/set_wormhole_state",
    std::bind(&DoorManager::handleSetWormholeState, this,
      std::placeholders::_1, std::placeholders::_2));
  probe_door_srv_ = ctx_.node->create_service<mobile_robot_msgs::srv::ProbeDoor>(
    "/probe_door",
    std::bind(&DoorManager::handleProbeDoor, this,
      std::placeholders::_1, std::placeholders::_2));

  closed_doors_pub_ = ctx_.node->create_publisher<sensor_msgs::msg::PointCloud2>(
    "/closed_doors_cloud", 10);
  interactive_server_ = std::make_shared<interactive_markers::InteractiveMarkerServer>(
    "wormhole_interactive_markers", ctx_.node);
  syncInteractiveDoorMarkers();
}

bool DoorManager::isEdgeStillOpen(const std::string & from_map, const std::string & to_map) const
{
  std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
  for (const auto & e : *ctx_.cached_edges) {
    if (e.from_map == from_map && e.to_map == to_map) {
      return e.is_open;
    }
  }
  return true;
}

void DoorManager::handleSetWormholeState(
  const std::shared_ptr<mobile_robot_msgs::srv::SetWormholeState::Request> req,
  std::shared_ptr<mobile_robot_msgs::srv::SetWormholeState::Response> res)
{
  bool updated = false;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    if (ctx_.db->setWormholeOpen(req->from_map, req->to_map, req->is_open, req->bidirectional)) {
      *ctx_.cached_edges = ctx_.db->getAllEdges(false);
      updated = true;
      auto_closed_edges_.erase(req->from_map + "|" + req->to_map);
      auto_clear_since_.erase(req->from_map + "|" + req->to_map);
      if (req->bidirectional) {
        auto_closed_edges_.erase(req->to_map + "|" + req->from_map);
        auto_clear_since_.erase(req->to_map + "|" + req->from_map);
      }
    }
  }
  if (updated) {
    res->success = true;
    res->message = "Updated wormhole '" + req->from_map + " -> " + req->to_map +
      "' is_open=" + (req->is_open ? "true" : "false");
    RCLCPP_INFO(ctx_.node->get_logger(), "[Dynamic Door] %s", res->message.c_str());
    publishClosedDoorsCloud();
    ctx_.publish_markers();
    syncInteractiveDoorMarkers();
    if (req->is_open) {
      ctx_.clear_costmaps_async();
    }
  } else {
    res->success = false;
    res->message = ctx_.db->lastError();
    RCLCPP_WARN(ctx_.node->get_logger(), "[Dynamic Door] Failed: %s", res->message.c_str());
  }
}

void DoorManager::handleProbeDoor(
  const std::shared_ptr<mobile_robot_msgs::srv::ProbeDoor::Request> req,
  std::shared_ptr<mobile_robot_msgs::srv::ProbeDoor::Response> res)
{
  const std::string cur_map = ctx_.get_current_map();
  std::optional<WormholeEdge> target_edge;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    for (const auto & e : *ctx_.cached_edges) {
      if ((e.from_map == req->from_map && e.to_map == req->to_map) ||
        (req->from_map.empty() && e.from_map == cur_map && e.to_map == req->to_map))
      {
        target_edge = e;
        break;
      }
    }
  }
  if (!target_edge.has_value()) {
    res->success = false;
    res->is_open = false;
    res->min_clearance = 0.0f;
    res->message = "No matching wormhole edge for '" + req->from_map + " -> " + req->to_map + "'";
    return;
  }

  double min_clr = 10.0;
  int hits = 0;
  const bool blocked = probeDoorWithScan(*target_edge, min_clr, hits);
  const bool new_open = !blocked;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    ctx_.db->setWormholeOpen(target_edge->from_map, target_edge->to_map, new_open, true);
    *ctx_.cached_edges = ctx_.db->getAllEdges(false);
    auto_closed_edges_.erase(target_edge->from_map + "|" + target_edge->to_map);
    auto_closed_edges_.erase(target_edge->to_map + "|" + target_edge->from_map);
    auto_clear_since_.erase(target_edge->from_map + "|" + target_edge->to_map);
    auto_clear_since_.erase(target_edge->to_map + "|" + target_edge->from_map);
  }
  publishClosedDoorsCloud();
  ctx_.publish_markers();
  syncInteractiveDoorMarkers();
  if (new_open) {
    ctx_.clear_costmaps_async();
  }
  res->success = true;
  res->is_open = new_open;
  res->min_clearance = static_cast<float>(min_clr);
  res->message = blocked
    ? ("Doorway '" + target_edge->from_map + " <-> " + target_edge->to_map +
      "' blocked on LiDAR (" + std::to_string(hits) + " hits, min=" + std::to_string(min_clr) +
      "m) -> marked CLOSED")
    : ("Doorway '" + target_edge->from_map + " <-> " + target_edge->to_map +
      "' clear on LiDAR -> marked OPEN");
  RCLCPP_INFO(ctx_.node->get_logger(), "[Probe Door] %s", res->message.c_str());
}

void DoorManager::publishClosedDoorsCloud()
{
  std::vector<WormholeEdge> edges;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    edges = *ctx_.cached_edges;
  }

  std::vector<float> pts;
  for (const auto & e : edges) {
    if (e.from_map > e.to_map || e.is_open) {
      continue;
    }
    const double ux = std::cos(e.entry_yaw);
    const double uy = std::sin(e.entry_yaw);
    const double tx = -uy;
    const double ty = ux;
    for (double s = -0.90; s <= 0.901; s += 0.06) {
      for (double w = -0.06; w <= 0.061; w += 0.06) {
        pts.push_back(static_cast<float>(e.entry_x + s * tx + w * ux));
        pts.push_back(static_cast<float>(e.entry_y + s * ty + w * uy));
        pts.push_back(0.15f);
      }
    }
  }

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "map";
  cloud.header.stamp = ctx_.node->now();
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(pts.size() / 3);
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = 12;
  cloud.row_step = cloud.point_step * cloud.width;

  const char * names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    sensor_msgs::msg::PointField f;
    f.name = names[i];
    f.offset = static_cast<uint32_t>(i * 4);
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    cloud.fields.push_back(f);
  }
  cloud.data.resize(pts.size() * sizeof(float));
  if (!pts.empty()) {
    std::memcpy(cloud.data.data(), pts.data(), cloud.data.size());
  }
  closed_doors_pub_->publish(cloud);
}

void DoorManager::syncInteractiveDoorMarkers()
{
  if (!interactive_server_) {
    return;
  }
  std::vector<WormholeEdge> edges;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    edges = *ctx_.cached_edges;
  }
  const auto stamp = ctx_.node->now();
  for (const auto & e : edges) {
    if (e.from_map > e.to_map) {
      continue;
    }
    const std::string key = e.from_map + "|" + e.to_map;
    visualization_msgs::msg::InteractiveMarker im;
    im.header.frame_id = "map";
    im.header.stamp = stamp;
    im.name = key;
    im.description = "";
    im.pose.position.x = e.entry_x;
    im.pose.position.y = e.entry_y;
    im.pose.position.z = 1.35;
    im.scale = 0.65f;

    visualization_msgs::msg::InteractiveMarkerControl ctrl;
    ctrl.name = "toggle_btn";
    ctrl.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::BUTTON;
    ctrl.always_visible = true;

    visualization_msgs::msg::Marker box;
    box.type = visualization_msgs::msg::Marker::CUBE;
    box.scale.x = 0.48;
    box.scale.y = 0.48;
    box.scale.z = 0.28;
    box.color.r = e.is_open ? 0.00f : 0.95f;
    box.color.g = e.is_open ? 0.72f : 0.08f;
    box.color.b = e.is_open ? 0.28f : 0.08f;
    box.color.a = 0.95f;
    ctrl.markers.push_back(box);

    visualization_msgs::msg::Marker lbl;
    lbl.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    lbl.pose.position.y = -0.48;
    lbl.pose.position.z = 0.25;
    lbl.scale.z = 0.34;
    lbl.color.r = e.is_open ? 0.00f : 0.90f;
    lbl.color.g = e.is_open ? 0.52f : 0.05f;
    lbl.color.b = e.is_open ? 0.18f : 0.05f;
    lbl.color.a = 1.0f;
    lbl.text = e.is_open ? "OPEN" : "CLOSED";
    ctrl.markers.push_back(lbl);
    im.controls.push_back(ctrl);

    interactive_server_->insert(
      im, std::bind(&DoorManager::onInteractiveDoorFeedback, this, std::placeholders::_1));
  }
  interactive_server_->applyChanges();
}

void DoorManager::onInteractiveDoorFeedback(
  const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & fb)
{
  if (fb->event_type != visualization_msgs::msg::InteractiveMarkerFeedback::BUTTON_CLICK) {
    return;
  }
  const auto pos = fb->marker_name.find('|');
  if (pos == std::string::npos) {
    return;
  }
  const std::string from_map = fb->marker_name.substr(0, pos);
  const std::string to_map = fb->marker_name.substr(pos + 1);
  bool new_open = true;
  bool updated = false;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    for (const auto & e : *ctx_.cached_edges) {
      if (e.from_map == from_map && e.to_map == to_map) {
        new_open = !e.is_open;
        if (ctx_.db->setWormholeOpen(from_map, to_map, new_open, true)) {
          *ctx_.cached_edges = ctx_.db->getAllEdges(false);
          auto_closed_edges_.erase(from_map + "|" + to_map);
          auto_closed_edges_.erase(to_map + "|" + from_map);
          auto_clear_since_.erase(from_map + "|" + to_map);
          auto_clear_since_.erase(to_map + "|" + from_map);
          updated = true;
        }
        break;
      }
    }
  }
  if (updated) {
    RCLCPP_INFO(ctx_.node->get_logger(),
      "[RViz Interactive Door] Clicked '%s <-> %s' -> marked %s",
      from_map.c_str(), to_map.c_str(), new_open ? "OPEN" : "CLOSED");
    publishClosedDoorsCloud();
    ctx_.publish_markers();
    syncInteractiveDoorMarkers();
    if (new_open) {
      ctx_.clear_costmaps_async();
    }
  }
}

void DoorManager::appendDoorMarkers(
  visualization_msgs::msg::MarkerArray & arr,
  const std::vector<WormholeEdge> & edges,
  const rclcpp::Time & stamp,
  int & mid,
  std::string & marker_sig,
  bool & door_animating)
{
  for (const auto & e : edges) {
    if (e.from_map > e.to_map) {
      continue;
    }
    const std::string key = e.from_map + "|" + e.to_map;
    marker_sig += e.is_open ? "1" : "0";
    const double target_prog = e.is_open ? 0.0 : 1.0;
    auto it = door_angles_.find(key);
    if (it == door_angles_.end()) {
      door_angles_[key] = target_prog;
    }
    double & prog = door_angles_[key];
    const double diff = target_prog - prog;
    if (std::abs(diff) <= 0.16) {
      if (std::abs(diff) > 1e-6) {
        door_animating = true;
      }
      prog = target_prog;
    } else {
      door_animating = true;
      prog += (diff > 0.0 ? 0.16 : -0.16);
    }

    const int door_id = mid++;
    visualization_msgs::msg::Marker barrier;
    barrier.header.frame_id = "map";
    barrier.header.stamp = stamp;
    barrier.ns = "closed_doors";
    barrier.id = door_id;

    if (e.is_open && prog <= 0.02) {
      barrier.action = visualization_msgs::msg::Marker::DELETE;
      arr.markers.push_back(barrier);
      continue;
    }

    const double wall_yaw = e.entry_yaw + M_PI_2;
    const double tx = std::cos(wall_yaw);
    const double ty = std::sin(wall_yaw);
    const double full_w = 1.76;
    const double cur_w = std::max(0.10, full_w * prog);
    const double offset_from_jamb = 0.5 * cur_w - 0.5 * full_w;

    barrier.type = visualization_msgs::msg::Marker::CUBE;
    barrier.action = visualization_msgs::msg::Marker::ADD;
    barrier.pose.position.x = e.entry_x + offset_from_jamb * tx;
    barrier.pose.position.y = e.entry_y + offset_from_jamb * ty;
    barrier.pose.position.z = 0.52;
    barrier.pose.orientation.z = std::sin(wall_yaw * 0.5);
    barrier.pose.orientation.w = std::cos(wall_yaw * 0.5);
    barrier.scale.x = cur_w;
    barrier.scale.y = 0.12;
    barrier.scale.z = 1.04;
    barrier.color.r = 0.95f;
    barrier.color.g = 0.12f;
    barrier.color.b = 0.12f;
    barrier.color.a = static_cast<float>(0.35 + 0.55 * prog);
    arr.markers.push_back(barrier);
  }
}

bool DoorManager::probeDoorWithScan(
  const WormholeEdge & edge,
  double & min_clearance,
  int & hit_count) const
{
  min_clearance = 10.0;
  hit_count = 0;
  auto scan = ctx_.get_latest_scan();
  if (!scan) {
    return false;
  }

  geometry_msgs::msg::TransformStamped tf;
  try {
    const std::string frame = scan->header.frame_id.empty() ? "lidar_link" : scan->header.frame_id;
    tf = ctx_.tf_buffer->lookupTransform("map", frame, tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    return false;
  }

  const double sx = tf.transform.translation.x;
  const double sy = tf.transform.translation.y;
  const double syaw = ctx_.quat_to_yaw(tf.transform.rotation);
  const double ux = std::cos(edge.entry_yaw);
  const double uy = std::sin(edge.entry_yaw);
  const double tx = -uy;
  const double ty = ux;

  double min_lat = 10.0;
  double max_lat = -10.0;
  for (size_t i = 0; i < scan->ranges.size(); ++i) {
    const float r = scan->ranges[i];
    if (!std::isfinite(r) || r < std::max(0.18f, scan->range_min) || r > scan->range_max) {
      continue;
    }
    const double ang = syaw + scan->angle_min + static_cast<double>(i) * scan->angle_increment;
    const double px = sx + static_cast<double>(r) * std::cos(ang);
    const double py = sy + static_cast<double>(r) * std::sin(ang);
    const double dx = px - edge.entry_x;
    const double dy = py - edge.entry_y;
    const double d_along = dx * ux + dy * uy;
    const double d_lat = dx * tx + dy * ty;
    if (std::abs(d_along) <= 0.45 && std::abs(d_lat) <= 0.65) {
      ++hit_count;
      min_clearance = std::min(min_clearance, static_cast<double>(r));
      min_lat = std::min(min_lat, d_lat);
      max_lat = std::max(max_lat, d_lat);
    }
  }
  return (hit_count >= 4) && ((max_lat - min_lat) >= 0.25);
}

bool DoorManager::isDoorwayVisiblyClearWithScan(const WormholeEdge & edge) const
{
  double min_clr = 10.0;
  int hits = 0;
  if (probeDoorWithScan(edge, min_clr, hits) || hits > 0) {
    return false;
  }
  auto scan = ctx_.get_latest_scan();
  if (!scan) {
    return false;
  }
  geometry_msgs::msg::TransformStamped tf;
  try {
    const std::string frame = scan->header.frame_id.empty() ? "lidar_link" : scan->header.frame_id;
    tf = ctx_.tf_buffer->lookupTransform("map", frame, tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    return false;
  }
  const double sx = tf.transform.translation.x;
  const double sy = tf.transform.translation.y;
  const double syaw = ctx_.quat_to_yaw(tf.transform.rotation);
  const double vx = edge.entry_x - sx;
  const double vy = edge.entry_y - sy;
  const double dist_door = std::hypot(vx, vy);
  if (dist_door < 0.35 || dist_door > 6.5) {
    return false;
  }

  int through_rays = 0;
  for (size_t i = 0; i < scan->ranges.size(); ++i) {
    const float r = scan->ranges[i];
    if (!std::isfinite(r) || r < std::max(0.18f, scan->range_min)) {
      continue;
    }
    const double ang = syaw + scan->angle_min + static_cast<double>(i) * scan->angle_increment;
    const double rx_dir = std::cos(ang);
    const double ry_dir = std::sin(ang);
    const double proj = vx * rx_dir + vy * ry_dir;
    const double perp = std::abs(vx * (-ry_dir) + vy * rx_dir);
    if (proj > 0.30 && perp <= 0.45 && static_cast<double>(r) >= dist_door + 0.45) {
      ++through_rays;
      if (through_rays >= 3) {
        return true;
      }
    }
  }
  return false;
}

void DoorManager::markAutoClosed(const WormholeEdge & edge)
{
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    ctx_.db->setWormholeOpen(edge.from_map, edge.to_map, false, true);
    *ctx_.cached_edges = ctx_.db->getAllEdges(false);
    auto_closed_edges_.insert(edge.from_map + "|" + edge.to_map);
    auto_closed_edges_.insert(edge.to_map + "|" + edge.from_map);
  }
  publishClosedDoorsCloud();
  ctx_.publish_markers();
  syncInteractiveDoorMarkers();
}

bool DoorManager::checkBlockedDuringApproach(
  const WormholeEdge & edge,
  double trigger_radius,
  double dist_to_entry,
  DoorApproachWatch & watch,
  const NavStatusCb & status_cb)
{
  if (!auto_door_detect_ || dist_to_entry > 6.0 || dist_to_entry <= trigger_radius) {
    return false;
  }
  double min_clr = 10.0;
  int hits = 0;
  if (probeDoorWithScan(edge, min_clr, hits)) {
    if (!watch.blocked_timer_active) {
      watch.blocked_timer_active = true;
      watch.blocked_since = std::chrono::steady_clock::now();
    } else {
      const double held = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - watch.blocked_since).count();
      if (held >= 1.5) {
        RCLCPP_WARN(ctx_.node->get_logger(),
          "[AUTO-DOOR DETECT] LiDAR confirms '%s <-> %s' physically blocked (%d hits, min=%.2fm) -> auto-closing & replanning!",
          edge.from_map.c_str(), edge.to_map.c_str(), hits, min_clr);
        markAutoClosed(edge);
        if (status_cb) {
          status_cb("AUTO-DOOR DETECT: Physical door closed -> replanning!", 0.0f, ctx_.get_battery_pct());
        }
        return true;
      }
    }
  } else {
    watch.blocked_timer_active = false;
  }
  return false;
}

bool DoorManager::checkBlockedAfterFailure(const WormholeEdge & edge, double dist_to_entry)
{
  if (!auto_door_detect_ || dist_to_entry > 6.5) {
    return false;
  }
  double min_clr = 10.0;
  int hits = 0;
  if (probeDoorWithScan(edge, min_clr, hits)) {
    RCLCPP_WARN(ctx_.node->get_logger(),
      "[AUTO-DOOR DETECT] Nav2 failed at '%s <-> %s' with LiDAR blockage (%d hits) -> closing & replanning!",
      edge.from_map.c_str(), edge.to_map.c_str(), hits);
    markAutoClosed(edge);
    return true;
  }
  return false;
}

void DoorManager::checkAutoReopen(double rx, double ry)
{
  if (!auto_door_detect_) {
    return;
  }
  const std::string cur_map = ctx_.get_current_map();
  std::vector<WormholeEdge> edges;
  std::set<std::string> auto_closed_copy;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    edges = *ctx_.cached_edges;
    auto_closed_copy = auto_closed_edges_;
  }
  if (auto_closed_copy.empty()) {
    return;
  }

  for (const auto & edge : edges) {
    if (edge.is_open || edge.from_map != cur_map) {
      continue;
    }
    const std::string key = edge.from_map + "|" + edge.to_map;
    if (auto_closed_copy.count(key) == 0) {
      continue;
    }
    const double dist_door = std::hypot(rx - edge.entry_x, ry - edge.entry_y);
    if (dist_door <= 6.5 && isDoorwayVisiblyClearWithScan(edge)) {
      auto it = auto_clear_since_.find(key);
      const auto now = std::chrono::steady_clock::now();
      if (it == auto_clear_since_.end()) {
        auto_clear_since_[key] = now;
      } else if (std::chrono::duration<double>(now - it->second).count() >= 1.5) {
        RCLCPP_INFO(ctx_.node->get_logger(),
          "[AUTO-DOOR DETECT] LiDAR confirms '%s <-> %s' is physically clear again -> auto-reopening!",
          edge.from_map.c_str(), edge.to_map.c_str());
        {
          std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
          ctx_.db->setWormholeOpen(edge.from_map, edge.to_map, true, true);
          *ctx_.cached_edges = ctx_.db->getAllEdges(false);
          auto_closed_edges_.erase(edge.from_map + "|" + edge.to_map);
          auto_closed_edges_.erase(edge.to_map + "|" + edge.from_map);
        }
        auto_clear_since_.erase(key);
        publishClosedDoorsCloud();
        ctx_.publish_markers();
        syncInteractiveDoorMarkers();
        ctx_.clear_costmaps_async();
        break;
      }
    } else {
      auto_clear_since_.erase(key);
    }
  }
}

bool DoorManager::waitAtClosedDoorUntilOpenOrPreempted(
  const std::string & target_map,
  const geometry_msgs::msg::PoseStamped & target_pose,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
  was_canceled = false;
  const std::string cur_map = ctx_.get_current_map();
  double rx = 0.0, ry = 0.0, ryaw = 0.0;
  ctx_.get_robot_pose(rx, ry, ryaw);
  std::pair<std::vector<WormholeEdge>, double> any_res;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    any_res = ctx_.db->findShortestPath(
      cur_map, target_map, rx, ry,
      target_pose.pose.position.x, target_pose.pose.position.y, false);
  }
  if (any_res.first.empty()) {
    error_msg = "No wormhole path found from '" + cur_map + "' to '" + target_map + "'.";
    return false;
  }

  const WormholeEdge wait_edge = any_res.first.front();
  const double dist_to_door = std::hypot(rx - wait_edge.entry_x, ry - wait_edge.entry_y);
  const std::string wait_msg = "Door '" + wait_edge.from_map + " <-> " + wait_edge.to_map +
    "' CLOSED -> waiting near doorway until opened";

  auto check_open_path = [&]() -> bool {
    double px = 0.0, py = 0.0, pyaw = 0.0;
    ctx_.get_robot_pose(px, py, pyaw);
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    return !ctx_.db->findShortestPath(
      ctx_.get_current_map(), target_map, px, py,
      target_pose.pose.position.x, target_pose.pose.position.y, true).first.empty();
  };

  auto nav2_client = ctx_.get_nav2_client();

  RCLCPP_WARN(ctx_.node->get_logger(),
    "[WAIT-AT-DOOR] Path to '%s' blocked by closed door '%s <-> %s' -> approaching doorway & waiting...",
    target_map.c_str(), wait_edge.from_map.c_str(), wait_edge.to_map.c_str());

  if (dist_to_door > 1.20 && nav2_client->wait_for_action_server(2s)) {
    const double wx = wait_edge.entry_x - 0.85 * std::cos(wait_edge.entry_yaw);
    const double wy = wait_edge.entry_y - 0.85 * std::sin(wait_edge.entry_yaw);
    nav2_msgs::action::NavigateToPose::Goal nav_goal;
    nav_goal.pose = ctx_.make_pose_stamped(wx, wy, wait_edge.entry_yaw, ctx_.node->now());

    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions opts;
    opts.feedback_callback = [status_cb, wait_msg, this](
        rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr,
        const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> fb) {
        if (status_cb) {
          status_cb(wait_msg, fb->distance_remaining, ctx_.get_battery_pct());
        }
      };

    auto gh_future = nav2_client->async_send_goal(nav_goal, opts);
    while (rclcpp::ok() && gh_future.wait_for(50ms) != std::future_status::ready) {
      if (is_canceled && is_canceled()) {
        was_canceled = true;
        return false;
      }
    }
    if (gh_future.wait_for(0ms) == std::future_status::ready) {
      auto nav_handle = gh_future.get();
      if (nav_handle) {
        auto res_future = nav2_client->async_get_result(nav_handle);
        while (rclcpp::ok() && res_future.wait_for(50ms) != std::future_status::ready) {
          if (is_canceled && is_canceled()) {
            nav2_client->async_cancel_goal(nav_handle);
            res_future.wait_for(400ms);
            was_canceled = true;
            return false;
          }
          if (check_open_path()) {
            nav2_client->async_cancel_goal(nav_handle);
            res_future.wait_for(400ms);
            publishClosedDoorsCloud();
            ctx_.clear_costmaps_async();
            std::this_thread::sleep_for(250ms);
            RCLCPP_INFO(ctx_.node->get_logger(),
              "[WAIT-AT-DOOR] Door reopened during approach! Resuming route to '%s'.",
              target_map.c_str());
            return true;
          }
          if (ctx_.is_low_battery_detour_active && ctx_.is_low_battery_detour_active()) {
            nav2_client->async_cancel_goal(nav_handle);
            res_future.wait_for(400ms);
            ctx_.detour_and_charge(status_cb, is_canceled, was_canceled, error_msg);
            if (was_canceled) {
              return false;
            }
            return ctx_.should_auto_resume_after_charge ? ctx_.should_auto_resume_after_charge() : true;
          }
        }
      }
    }
  }

  while (rclcpp::ok()) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    if (ctx_.wait_for_battery_swap &&
      !ctx_.wait_for_battery_swap(status_cb, is_canceled, was_canceled))
    {
      return false;
    }
    if (ctx_.is_low_battery_detour_active && ctx_.is_low_battery_detour_active()) {
      ctx_.detour_and_charge(status_cb, is_canceled, was_canceled, error_msg);
      if (was_canceled) {
        return false;
      }
      if (ctx_.should_auto_resume_after_charge && !ctx_.should_auto_resume_after_charge()) {
        error_msg = "Docked on low battery while waiting at closed door.";
        return false;
      }
      return true;
    }
    if (check_open_path()) {
      publishClosedDoorsCloud();
      ctx_.clear_costmaps_async();
      std::this_thread::sleep_for(250ms);
      RCLCPP_INFO(ctx_.node->get_logger(),
        "[WAIT-AT-DOOR] Door '%s <-> %s' opened! Resuming route to '%s'.",
        wait_edge.from_map.c_str(), wait_edge.to_map.c_str(), target_map.c_str());
      return true;
    }
    if (status_cb) {
      double px = 0.0, py = 0.0, pyaw = 0.0;
      ctx_.get_robot_pose(px, py, pyaw);
      const float rem = static_cast<float>(std::hypot(px - wait_edge.entry_x, py - wait_edge.entry_y));
      status_cb(wait_msg, rem, ctx_.get_battery_pct());
    }
    std::this_thread::sleep_for(200ms);
  }
  error_msg = "ROS shutting down while waiting at closed door.";
  return false;
}

}  // namespace mobile_robot_multimap
```

### Step 7.0c: Create Python `DoorManager` Module (`mobile_robot_multimap/door_manager.py`)

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/door_manager.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/door_manager.py
```

Paste and save:

```python
"""
================================================================================
Milestone 7 — Python DoorManager Module
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Dynamic door control (/set_wormhole_state, /probe_door), RViz interactive
doorway cubes, /closed_doors_cloud barriers, and LiDAR auto-reopen.
================================================================================
"""

import math
import threading
import time
from typing import Dict, Optional, Set, Tuple

import rclpy
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker

from mobile_robot_msgs.srv import ProbeDoor, SetWormholeState

from mobile_robot_multimap.rviz_markers import build_closed_doors_cloud
from mobile_robot_multimap.wormhole_db import WormholeEdge


class DoorManager:
    """Handles /set_wormhole_state, /probe_door, /closed_doors_cloud, interactive cubes & auto-reopen."""

    def __init__(self, host, auto_door_detect: bool = True):
        self.host = host
        self.auto_door_detect = auto_door_detect
        self.auto_closed_edges: Set[str] = set()
        self.auto_clear_since: Dict[str, float] = {}
        with host._db_lock:
            edges = list(host.cached_edges)
        self.door_angles: Dict[str, float] = {
            f"{e.from_map}|{e.to_map}": (0.0 if e.is_open else 1.0)
            for e in edges
            if e.from_map < e.to_map
        }

        self.set_wormhole_srv = host.create_service(
            SetWormholeState,
            "/set_wormhole_state",
            self.handle_set_wormhole_state,
            callback_group=host.cb_group,
        )
        self.probe_door_srv = host.create_service(
            ProbeDoor,
            "/probe_door",
            self.handle_probe_door,
            callback_group=host.cb_group,
        )
        self.closed_doors_pub = host.create_publisher(PointCloud2, "/closed_doors_cloud", 10)
        self.interactive_server = InteractiveMarkerServer(host, "wormhole_interactive_markers")
        self.sync_interactive_door_markers()

    def is_edge_still_open(self, from_map: str, to_map: str) -> bool:
        with self.host._db_lock:
            for e in self.host.cached_edges:
                if e.from_map == from_map and e.to_map == to_map:
                    return bool(e.is_open)
        return True

    def publish_closed_doors_cloud(self) -> None:
        with self.host._db_lock:
            edges = list(self.host.cached_edges)
        cloud = build_closed_doors_cloud(edges, self.host.get_clock().now().to_msg())
        self.closed_doors_pub.publish(cloud)

    def sync_interactive_door_markers(self) -> None:
        with self.host._db_lock:
            edges = list(self.host.cached_edges)
        stamp = self.host.get_clock().now().to_msg()
        for e in edges:
            if e.from_map > e.to_map:
                continue
            key = f"{e.from_map}|{e.to_map}"
            im = InteractiveMarker()
            im.header.frame_id = "map"
            im.header.stamp = stamp
            im.name = key
            im.description = ""
            im.pose.position.x = float(e.entry_x)
            im.pose.position.y = float(e.entry_y)
            im.pose.position.z = 1.35
            im.scale = 0.65

            ctrl = InteractiveMarkerControl()
            ctrl.name = "toggle_btn"
            ctrl.interaction_mode = InteractiveMarkerControl.BUTTON
            ctrl.always_visible = True

            box = Marker()
            box.type = Marker.CUBE
            box.scale.x, box.scale.y, box.scale.z = 0.48, 0.48, 0.28
            box.color.r = 0.00 if e.is_open else 0.95
            box.color.g = 0.72 if e.is_open else 0.08
            box.color.b = 0.28 if e.is_open else 0.08
            box.color.a = 0.95
            ctrl.markers.append(box)

            lbl = Marker()
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.pose.position.y = -0.48
            lbl.pose.position.z = 0.25
            lbl.scale.z = 0.34
            lbl.color.r = 0.00 if e.is_open else 0.90
            lbl.color.g = 0.52 if e.is_open else 0.05
            lbl.color.b = 0.18 if e.is_open else 0.05
            lbl.color.a = 1.0
            lbl.text = "OPEN" if e.is_open else "CLOSED"
            ctrl.markers.append(lbl)
            im.controls.append(ctrl)
            self.interactive_server.insert(im, feedback_callback=self.on_interactive_door_feedback)
        self.interactive_server.applyChanges()

    def on_interactive_door_feedback(self, fb) -> None:
        if fb.event_type != InteractiveMarkerFeedback.BUTTON_CLICK or "|" not in fb.marker_name:
            return
        from_map, to_map = fb.marker_name.split("|", 1)
        new_open = True
        updated = False
        with self.host._db_lock:
            for e in self.host.cached_edges:
                if e.from_map == from_map and e.to_map == to_map:
                    new_open = not e.is_open
                    ok, _ = self.host.db.set_wormhole_open(from_map, to_map, new_open, True)
                    if ok:
                        self.host.cached_edges = self.host.db.get_all_edges(only_open=False)
                        self.auto_closed_edges.discard(f"{from_map}|{to_map}")
                        self.auto_closed_edges.discard(f"{to_map}|{from_map}")
                        self.auto_clear_since.pop(f"{from_map}|{to_map}", None)
                        self.auto_clear_since.pop(f"{to_map}|{from_map}", None)
                        updated = True
                    break
        if updated:
            self.host.get_logger().info(
                f"[RViz Interactive Door] Clicked '{from_map} <-> {to_map}' -> marked {'OPEN' if new_open else 'CLOSED'}"
            )
            self.publish_closed_doors_cloud()
            self.host._publish_current_map_and_markers()
            self.sync_interactive_door_markers()
            if new_open:
                threading.Thread(target=self.host._clear_costmaps, daemon=True).start()

    def handle_set_wormhole_state(self, req, res):
        with self.host._db_lock:
            ok, msg = self.host.db.set_wormhole_open(req.from_map, req.to_map, req.is_open, req.bidirectional)
            if ok:
                self.host.cached_edges = self.host.db.get_all_edges(only_open=False)
                self.auto_closed_edges.discard(f"{req.from_map}|{req.to_map}")
                self.auto_clear_since.pop(f"{req.from_map}|{req.to_map}", None)
                if req.bidirectional:
                    self.auto_closed_edges.discard(f"{req.to_map}|{req.from_map}")
                    self.auto_clear_since.pop(f"{req.to_map}|{req.from_map}", None)
        res.success = ok
        res.message = msg
        if ok:
            self.host.get_logger().info(f"[Dynamic Door] {msg}")
            self.publish_closed_doors_cloud()
            self.host._publish_current_map_and_markers()
            self.sync_interactive_door_markers()
            if req.is_open:
                threading.Thread(target=self.host._clear_costmaps, daemon=True).start()
        else:
            self.host.get_logger().warn(f"[Dynamic Door] Failed: {msg}")
        return res

    def probe_door_with_scan(self, edge: WormholeEdge) -> Tuple[bool, float, int]:
        scan = self.host._get_latest_scan()
        if scan is None:
            return False, 10.0, 0
        try:
            frame = scan.header.frame_id or "lidar_link"
            tf = self.host.tf_buffer.lookup_transform("map", frame, rclpy.time.Time())
        except Exception:
            return False, 10.0, 0

        sx = tf.transform.translation.x
        sy = tf.transform.translation.y
        q = tf.transform.rotation
        syaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ux = math.cos(edge.entry_yaw)
        uy = math.sin(edge.entry_yaw)
        tx, ty = -uy, ux

        hits = 0
        min_clr = 10.0
        min_lat = 10.0
        max_lat = -10.0
        r_min = max(0.18, float(scan.range_min))
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < r_min or r > scan.range_max:
                continue
            ang = syaw + scan.angle_min + i * scan.angle_increment
            px = sx + r * math.cos(ang)
            py = sy + r * math.sin(ang)
            dx = px - edge.entry_x
            dy = py - edge.entry_y
            d_along = dx * ux + dy * uy
            d_lat = dx * tx + dy * ty
            if abs(d_along) <= 0.45 and abs(d_lat) <= 0.65:
                hits += 1
                min_clr = min(min_clr, float(r))
                min_lat = min(min_lat, d_lat)
                max_lat = max(max_lat, d_lat)
        return (hits >= 4) and ((max_lat - min_lat) >= 0.25), min_clr, hits

    def is_doorway_visibly_clear_with_scan(self, edge: WormholeEdge) -> bool:
        blocked, _, hits = self.probe_door_with_scan(edge)
        if blocked or hits > 0:
            return False
        scan = self.host._get_latest_scan()
        if scan is None:
            return False
        try:
            frame = scan.header.frame_id or "lidar_link"
            tf = self.host.tf_buffer.lookup_transform("map", frame, rclpy.time.Time())
        except Exception:
            return False

        sx = tf.transform.translation.x
        sy = tf.transform.translation.y
        q = tf.transform.rotation
        syaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        vx = edge.entry_x - sx
        vy = edge.entry_y - sy
        dist_door = math.hypot(vx, vy)
        if dist_door < 0.35 or dist_door > 6.5:
            return False

        through_rays = 0
        r_min = max(0.18, float(scan.range_min))
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < r_min:
                continue
            ang = syaw + scan.angle_min + i * scan.angle_increment
            rx_dir = math.cos(ang)
            ry_dir = math.sin(ang)
            proj = vx * rx_dir + vy * ry_dir
            perp = abs(vx * (-ry_dir) + vy * rx_dir)
            if proj > 0.30 and perp <= 0.45 and float(r) >= dist_door + 0.45:
                through_rays += 1
                if through_rays >= 3:
                    return True
        return False

    def handle_probe_door(self, req, res):
        target_edge: Optional[WormholeEdge] = None
        with self.host._db_lock:
            for e in self.host.cached_edges:
                if (e.from_map == req.from_map and e.to_map == req.to_map) or (
                    not req.from_map and e.from_map == self.host.current_map and e.to_map == req.to_map
                ):
                    target_edge = e
                    break
        if target_edge is None:
            res.success = False
            res.is_open = False
            res.min_clearance = 0.0
            res.message = f"No matching wormhole edge for '{req.from_map} -> {req.to_map}'"
            return res

        blocked, min_clr, hits = self.probe_door_with_scan(target_edge)
        new_open = not blocked
        with self.host._db_lock:
            self.host.db.set_wormhole_open(target_edge.from_map, target_edge.to_map, new_open, True)
            self.host.cached_edges = self.host.db.get_all_edges(only_open=False)
            self.auto_closed_edges.discard(f"{target_edge.from_map}|{target_edge.to_map}")
            self.auto_closed_edges.discard(f"{target_edge.to_map}|{target_edge.from_map}")
            self.auto_clear_since.pop(f"{target_edge.from_map}|{target_edge.to_map}", None)
            self.auto_clear_since.pop(f"{target_edge.to_map}|{target_edge.from_map}", None)
        self.publish_closed_doors_cloud()
        self.host._publish_current_map_and_markers()
        self.sync_interactive_door_markers()
        if new_open:
            threading.Thread(target=self.host._clear_costmaps, daemon=True).start()

        res.success = True
        res.is_open = new_open
        res.min_clearance = float(min_clr)
        res.message = (
            f"Doorway '{target_edge.from_map} <-> {target_edge.to_map}' blocked on LiDAR ({hits} hits, min={min_clr:.2f}m) -> marked CLOSED"
            if blocked
            else f"Doorway '{target_edge.from_map} <-> {target_edge.to_map}' clear on LiDAR -> marked OPEN"
        )
        self.host.get_logger().info(f"[Probe Door] {res.message}")
        return res

    def mark_auto_closed(self, edge: WormholeEdge) -> None:
        with self.host._db_lock:
            self.host.db.set_wormhole_open(edge.from_map, edge.to_map, False, True)
            self.host.cached_edges = self.host.db.get_all_edges(only_open=False)
            self.auto_closed_edges.add(f"{edge.from_map}|{edge.to_map}")
            self.auto_closed_edges.add(f"{edge.to_map}|{edge.from_map}")
        self.publish_closed_doors_cloud()
        self.host._publish_current_map_and_markers()
        self.sync_interactive_door_markers()

    def check_blocked_during_approach(
        self, edge: WormholeEdge, trigger_radius: float, dist_to_entry: float,
        blocked_since: Optional[float], status_cb
    ) -> Tuple[bool, Optional[float]]:
        if not self.auto_door_detect or not (trigger_radius < dist_to_entry <= 6.0):
            return False, blocked_since
        blocked, min_clr, hits = self.probe_door_with_scan(edge)
        if blocked:
            now = time.monotonic()
            if blocked_since is None:
                return False, now
            if (now - blocked_since) >= 1.5:
                self.host.get_logger().warn(
                    f"[AUTO-DOOR DETECT] LiDAR confirms '{edge.from_map} <-> {edge.to_map}' physically blocked "
                    f"({hits} hits, min={min_clr:.2f}m) -> auto-closing & replanning!"
                )
                self.mark_auto_closed(edge)
                if status_cb:
                    status_cb(
                        "AUTO-DOOR DETECT: Physical door closed -> replanning!",
                        0.0, self.host._current_battery_pct(),
                    )
                return True, blocked_since
            return False, blocked_since
        return False, None

    def check_blocked_after_failure(self, edge: WormholeEdge, dist_to_entry: float) -> bool:
        if not self.auto_door_detect or dist_to_entry > 6.5:
            return False
        blocked, _min_clr, hits = self.probe_door_with_scan(edge)
        if blocked:
            self.host.get_logger().warn(
                f"[AUTO-DOOR DETECT] Nav2 failed at '{edge.from_map} <-> {edge.to_map}' "
                f"with LiDAR blockage ({hits} hits) -> closing & replanning!"
            )
            self.mark_auto_closed(edge)
            return True
        return False

    def check_auto_reopen(self, rx: float, ry: float, edges) -> None:
        if not self.auto_door_detect:
            return
        with self.host._db_lock:
            auto_closed = set(self.auto_closed_edges)
        if not auto_closed:
            return
        now = time.monotonic()
        for edge in edges:
            if edge.is_open or edge.from_map != self.host.current_map:
                continue
            key = f"{edge.from_map}|{edge.to_map}"
            if key not in auto_closed:
                continue
            dist_door = math.hypot(rx - edge.entry_x, ry - edge.entry_y)
            if dist_door <= 6.5 and self.is_doorway_visibly_clear_with_scan(edge):
                if key not in self.auto_clear_since:
                    self.auto_clear_since[key] = now
                elif (now - self.auto_clear_since[key]) >= 1.5:
                    self.host.get_logger().info(
                        f"[AUTO-DOOR DETECT] LiDAR confirms '{edge.from_map} <-> {edge.to_map}' is physically clear again -> auto-reopening!"
                    )
                    with self.host._db_lock:
                        self.host.db.set_wormhole_open(edge.from_map, edge.to_map, True, True)
                        self.host.cached_edges = self.host.db.get_all_edges(only_open=False)
                        self.auto_closed_edges.discard(f"{edge.from_map}|{edge.to_map}")
                        self.auto_closed_edges.discard(f"{edge.to_map}|{edge.from_map}")
                    self.auto_clear_since.pop(key, None)
                    self.publish_closed_doors_cloud()
                    self.host._publish_current_map_and_markers()
                    self.sync_interactive_door_markers()
                    threading.Thread(target=self.host._clear_costmaps, daemon=True).start()
                    break
            else:
                self.auto_clear_since.pop(key, None)

    def wait_at_closed_door(self, target_map: str, target_pose, status_cb, is_canceled) -> Tuple[bool, bool, str]:
        pose = self.host._get_robot_pose()
        rx, ry = (pose[0], pose[1]) if pose else (0.0, 0.0)
        with self.host._db_lock:
            any_path, _ = self.host.db.find_shortest_path(
                self.host.current_map, target_map, rx, ry,
                target_pose.pose.position.x, target_pose.pose.position.y, only_open=False
            )
        if not any_path:
            return False, False, f"No wormhole path found from '{self.host.current_map}' to '{target_map}'."

        wait_edge = any_path[0]
        dist_to_door = math.hypot(rx - wait_edge.entry_x, ry - wait_edge.entry_y)
        wait_msg = f"Door '{wait_edge.from_map} <-> {wait_edge.to_map}' CLOSED -> waiting near doorway until opened"

        def has_open_path() -> bool:
            p = self.host._get_robot_pose()
            px, py = (p[0], p[1]) if p else (0.0, 0.0)
            with self.host._db_lock:
                op, _ = self.host.db.find_shortest_path(
                    self.host.current_map, target_map, px, py,
                    target_pose.pose.position.x, target_pose.pose.position.y, only_open=True
                )
            return bool(op)

        self.host.get_logger().warn(
            f"[WAIT-AT-DOOR] Path to '{target_map}' blocked by closed door "
            f"'{wait_edge.from_map} <-> {wait_edge.to_map}' -> approaching doorway & waiting..."
        )

        if dist_to_door > 1.20 and self.host.nav2_client.wait_for_server(timeout_sec=2.0):
            wx = wait_edge.entry_x - 0.85 * math.cos(wait_edge.entry_yaw)
            wy = wait_edge.entry_y - 0.85 * math.sin(wait_edge.entry_yaw)
            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = self.host._make_pose_stamped(wx, wy, wait_edge.entry_yaw)

            def on_fb(fb_msg):
                if status_cb:
                    status_cb(wait_msg, fb_msg.feedback.distance_remaining, self.host._current_battery_pct())

            send_fut = self.host.nav2_client.send_goal_async(nav_goal, feedback_callback=on_fb)
            while rclpy.ok() and not send_fut.done():
                if is_canceled():
                    return False, True, "Canceled"
                if has_open_path():
                    break
                time.sleep(0.05)
            nav_handle = send_fut.result() if send_fut.done() else None
            if nav_handle and nav_handle.accepted:
                res_fut = nav_handle.get_result_async()
                while rclpy.ok() and not res_fut.done():
                    if is_canceled():
                        self.host._cancel_nav2_and_wait(nav_handle, res_fut)
                        return False, True, "Canceled"
                    if has_open_path():
                        self.host._cancel_nav2_and_wait(nav_handle, res_fut)
                        self.publish_closed_doors_cloud()
                        self.host._clear_costmaps()
                        time.sleep(0.25)
                        self.host.get_logger().info(
                            f"[WAIT-AT-DOOR] Door reopened during approach! Resuming route to '{target_map}'."
                        )
                        return True, False, ""
                    if self.host._is_low_battery_detour_active():
                        self.host._cancel_nav2_and_wait(nav_handle, res_fut)
                        ok_d, can_d, err_d = self.host._detour_and_charge(status_cb, is_canceled)
                        if not ok_d:
                            return False, can_d, err_d
                        return self.host._should_auto_resume_after_charge(), False, ""
                    time.sleep(0.05)

        while rclpy.ok():
            if is_canceled():
                return False, True, "Canceled"
            wait_res = self.host._wait_for_battery_swap_if_depleted(status_cb, is_canceled, f"door wait -> {target_map}")
            if wait_res == "canceled":
                return False, True, "Canceled"
            if wait_res != "resumed":
                return False, False, "Failed waiting for battery swap."
            if self.host._is_low_battery_detour_active():
                ok_d, can_d, err_d = self.host._detour_and_charge(status_cb, is_canceled)
                if not ok_d:
                    return False, can_d, err_d
                if not self.host._should_auto_resume_after_charge():
                    return False, False, "Docked on low battery while waiting at closed door."
                return True, False, ""
            if has_open_path():
                self.publish_closed_doors_cloud()
                self.host._clear_costmaps()
                time.sleep(0.25)
                self.host.get_logger().info(
                    f"[WAIT-AT-DOOR] Door '{wait_edge.from_map} <-> {wait_edge.to_map}' opened! Resuming route to '{target_map}'."
                )
                return True, False, ""
            if status_cb:
                p = self.host._get_robot_pose()
                px, py = (p[0], p[1]) if p else (0.0, 0.0)
                rem = math.hypot(px - wait_edge.entry_x, py - wait_edge.entry_y)
                status_cb(wait_msg, rem, self.host._current_battery_pct())
            time.sleep(0.2)
        return False, False, "ROS shutting down"
```

### Step 7.1: Add Nav2 Door Barrier Layer (`config/multimap_nav2_params.yaml`)

In **Step 6.0b**, `config/multimap_nav2_params.yaml` used only base costmap layers. For **Milestone 7**, **replace** `~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config/multimap_nav2_params.yaml` *(or edit both `local_costmap` and `global_costmap` to add `door_barrier_layer` subscribing to `/closed_doors_cloud`)* so Nav2 marks shut doorways as hard obstacles.

```bash
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config/multimap_nav2_params.yaml
```

Replace and save:

```yaml
# ==============================================================================
# Nav2 Stack Production Parameter Configuration (Mobile Robot Decoupled Architecture)
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# Tuned for: 4-Wheel Differential Drive Mobile Robot (0.40m x 0.30m)
# Frame Hierarchy: map -> odom -> base_footprint -> base_link -> lidar_link
# Output Topic: /cmd_vel_nav (multiplexed to /cmd_vel via twist_mux)
# ==============================================================================

# ==============================================================================
# 1. AMCL (Adaptive Monte Carlo Localization)
# ==============================================================================
amcl:
  ros__parameters:
    use_sim_time: True
    alpha1: 0.05
    alpha2: 0.05
    alpha3: 0.05
    alpha4: 0.05
    base_frame_id: "base_footprint"
    beam_skip_distance: 0.5
    beam_skip_error_threshold: 0.9
    beam_skip_threshold: 0.3
    do_beamskip: false
    global_frame_id: "map"
    lambda_short: 0.1
    laser_likelihood_max_dist: 2.0
    laser_max_range: 12.0
    laser_min_range: 0.15
    laser_model_type: "likelihood_field"
    max_beams: 120
    max_particles: 3000
    min_particles: 500
    odom_frame_id: "odom"
    pf_err: 0.02
    pf_z: 0.99
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    resample_interval: 1
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    save_pose_rate: 2.0
    sigma_hit: 0.10
    tf_broadcast: true
    transform_tolerance: 3.0
    update_min_a: 0.05
    update_min_d: 0.05
    z_hit: 0.90
    z_max: 0.05
    z_rand: 0.05
    z_short: 0.05
    scan_topic: /scan
    set_initial_pose: true
    always_reset_initial_pose: true
    initial_pose:
      x: 0.0
      y: 0.0
      z: 0.0
      yaw: 0.0

# ==============================================================================
# 2. Behavior Tree (BT) Navigator
# ==============================================================================
bt_navigator:
  ros__parameters:
    use_sim_time: True
    global_frame: map
    robot_base_frame: base_footprint
    odom_topic: /odom
    transform_tolerance: 3.0
    bt_loop_duration: 10
    default_server_timeout: 1000
    wait_for_service_timeout: 1000
    action_server_result_timeout: 900.0
    enable_groot_monitoring: false
    default_nav_to_pose_bt_xml: "/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml"
    default_nav_through_poses_bt_xml: "/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml"
    navigators: ["navigate_to_pose", "navigate_through_poses"]
    navigate_to_pose:
      plugin: "nav2_bt_navigator/NavigateToPoseNavigator"
    navigate_through_poses:
      plugin: "nav2_bt_navigator/NavigateThroughPosesNavigator"
    plugin_lib_names:
      - nav2_compute_path_to_pose_action_bt_node
      - nav2_compute_path_through_poses_action_bt_node
      - nav2_smooth_path_action_bt_node
      - nav2_follow_path_action_bt_node
      - nav2_spin_action_bt_node
      - nav2_wait_action_bt_node
      - nav2_assisted_teleop_action_bt_node
      - nav2_back_up_action_bt_node
      - nav2_drive_on_heading_bt_node
      - nav2_clear_costmap_service_bt_node
      - nav2_is_stuck_condition_bt_node
      - nav2_goal_reached_condition_bt_node
      - nav2_goal_updated_condition_bt_node
      - nav2_globally_updated_goal_condition_bt_node
      - nav2_is_path_valid_condition_bt_node
      - nav2_initial_pose_received_condition_bt_node
      - nav2_reinitialize_global_localization_service_bt_node
      - nav2_rate_controller_bt_node
      - nav2_distance_controller_bt_node
      - nav2_speed_controller_bt_node
      - nav2_truncate_path_action_bt_node
      - nav2_truncate_path_local_action_bt_node
      - nav2_goal_updater_node_bt_node
      - nav2_recovery_node_bt_node
      - nav2_pipeline_sequence_bt_node
      - nav2_round_robin_node_bt_node
      - nav2_transform_available_condition_bt_node
      - nav2_time_expired_condition_bt_node
      - nav2_path_expiring_timer_condition
      - nav2_distance_traveled_condition_bt_node
      - nav2_single_trigger_bt_node
      - nav2_goal_updated_controller_bt_node
      - nav2_is_battery_low_condition_bt_node
      - nav2_navigate_through_poses_action_bt_node
      - nav2_navigate_to_pose_action_bt_node
      - nav2_remove_passed_goals_action_bt_node
      - nav2_planner_selector_bt_node
      - nav2_controller_selector_bt_node
      - nav2_goal_checker_selector_bt_node
      - nav2_controller_cancel_bt_node
      - nav2_path_longer_on_approach_bt_node
      - nav2_wait_cancel_bt_node
      - nav2_spin_cancel_bt_node
      - nav2_back_up_cancel_bt_node
      - nav2_assisted_teleop_cancel_bt_node
      - nav2_drive_on_heading_cancel_bt_node

# ==============================================================================
# 3. Controller Server (Regulated Pure Pursuit Planner - Mobile Robot Standard)
# ==============================================================================
controller_server:
  ros__parameters:
    use_sim_time: True
    controller_frequency: 20.0
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.5
    min_theta_velocity_threshold: 0.001
    failure_tolerance: 0.5
    transform_tolerance: 3.0
    progress_checker_plugin: "progress_checker"
    goal_checker_plugins: ["general_goal_checker"]
    current_goal_checker: "general_goal_checker"
    controller_plugins: ["FollowPath"]

    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.10
      movement_time_allowance: 15.0

    general_goal_checker:
      stateful: True
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.20
      yaw_goal_tolerance: 0.40
      transform_tolerance: 3.0

    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: 0.35
      lookahead_dist: 0.50
      min_lookahead_dist: 0.35
      max_lookahead_dist: 0.90
      lookahead_time: 1.5
      rotate_to_heading_angular_vel: 1.0
      transform_tolerance: 3.0
      use_velocity_scaled_lookahead_dist: true
      min_approach_linear_velocity: 0.05
      approach_velocity_scaling_dist: 0.6
      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 0.6
      use_regulated_linear_velocity_scaling: true
      use_cost_regulated_linear_velocity_scaling: true
      regulated_linear_scaling_min_radius: 0.9
      regulated_linear_scaling_min_speed: 0.10
      use_fixed_curvature_lookahead: false
      curvature_lookahead_dist: 0.8
      use_rotate_to_heading: true
      rotate_to_heading_min_angle: 0.785
      max_angular_accel: 2.5
      max_robot_pose_search_dist: 10.0
      interpolate_curvature_after_goal: false
      cost_scaling_dist: 0.45
      cost_scaling_gain: 1.0
      inflation_cost_scaling_factor: 2.5
      prune_plan: true
      pruning_distance: 0.5

# ==============================================================================
# 4. Planner Server (Global Smac / NavFn Planner)
# ==============================================================================
planner_server:
  ros__parameters:
    expected_planner_frequency: 1.0
    use_sim_time: True
    transform_tolerance: 3.0
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      tolerance: 0.5
      use_astar: true
      allow_unknown: false

# ==============================================================================
# 5. Local Costmap Configuration (Expanded 5x5m with Navigable Inflation)
# ==============================================================================
local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 10.0       # 10.0 Hz obstacle layer computation
      publish_frequency: 5.0       # 5.0 Hz RViz visualizer streaming
      global_frame: odom
      robot_base_frame: base_footprint
      use_sim_time: True
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      robot_radius: 0.22
      track_unknown_space: false
      transform_tolerance: 3.0
      plugins: ["obstacle_layer", "door_barrier_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.5
          raytrace_min_range: 0.0
          obstacle_max_range: 3.0
          obstacle_min_range: 0.0
          observation_persistence: 0.0
          inf_is_valid: true
      door_barrier_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: closed_doors
        closed_doors:
          topic: /closed_doors_cloud
          max_obstacle_height: 2.0
          clearing: False
          marking: True
          data_type: "PointCloud2"
          obstacle_max_range: 20.0
          obstacle_min_range: 0.0
          observation_persistence: 0.0
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.50
      always_send_full_costmap: True

# ==============================================================================
# 6. Global Costmap Configuration
# ==============================================================================
global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 2.0
      publish_frequency: 2.0
      global_frame: map
      robot_base_frame: base_footprint
      use_sim_time: True
      robot_radius: 0.22
      resolution: 0.05
      track_unknown_space: true
      transform_tolerance: 3.0
      transform_timeout: 3.0
      plugins: ["static_layer", "obstacle_layer", "door_barrier_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_topic: /map
        map_subscribe_transient_local: True
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.5
          raytrace_min_range: 0.0
          obstacle_max_range: 3.0
          obstacle_min_range: 0.0
          inf_is_valid: true
      door_barrier_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: closed_doors
        closed_doors:
          topic: /closed_doors_cloud
          max_obstacle_height: 2.0
          clearing: False
          marking: True
          data_type: "PointCloud2"
          obstacle_max_range: 20.0
          obstacle_min_range: 0.0
          observation_persistence: 0.0
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.50
      always_send_full_costmap: True

# ==============================================================================
# 7. Behavior Server (Spin, BackUp, Wait Recoveries)
# ==============================================================================
behavior_server:
  ros__parameters:
    costmap_topic: local_costmap/costmap_raw
    footprint_topic: local_costmap/published_footprint
    cycle_frequency: 10.0
    behavior_plugins: ["spin", "backup", "wait"]
    spin:
      plugin: "nav2_behaviors/Spin"
    backup:
      plugin: "nav2_behaviors/BackUp"
    wait:
      plugin: "nav2_behaviors/Wait"
    global_frame: odom
    robot_base_frame: base_footprint
    transform_tolerance: 3.0
    use_sim_time: True
    simulate_ahead_time: 2.0
    max_rotational_vel: 0.8
    min_rotational_vel: 0.3
    rotational_acc_lim: 1.5

# ==============================================================================
# 8. Waypoint Follower Configuration
# ==============================================================================
waypoint_follower:
  ros__parameters:
    use_sim_time: True
    loop_rate: 1
    stop_on_failure: false
    waypoint_task_executor_plugin: "wait_at_waypoint"
    wait_at_waypoint:
      plugin: "nav2_waypoint_follower::WaitAtWaypoint"
      enabled: True
      waypoint_pause_duration: 200
```

### Step 7.2: Update `CMakeLists.txt` with `src/door_manager.cpp`, Build & Verify Services

**Replace** `~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt` *(or add `src/door_manager.cpp` inside `add_executable(multi_map_navigator ...)`)*:

```bash
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt
```

Paste and save:

```cmake
# ==============================================================================
# Milestone 7 — mobile_robot_multimap CMake Build Configuration
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# Builds wormhole_db_lib, multi_map_navigator (+ DoorManager), multi_map_client,
# wormhole_recorder, Python modules, launch & assets.
# ==============================================================================

cmake_minimum_required(VERSION 3.8)
project(mobile_robot_multimap)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)
find_package(nav2_msgs REQUIRED)
find_package(mobile_robot_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(SQLite3 REQUIRED)

include_directories(include)

add_library(wormhole_db_lib
  src/wormhole_db.cpp
)
target_link_libraries(wormhole_db_lib
  SQLite::SQLite3
)

add_executable(multi_map_navigator
  src/multi_map_navigator.cpp
  src/door_manager.cpp
)
ament_target_dependencies(multi_map_navigator
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  interactive_markers
  nav2_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(multi_map_navigator
  wormhole_db_lib
)
target_compile_definitions(multi_map_navigator PRIVATE
  HAS_DOOR_MANAGER=1
)


add_executable(multi_map_client
  src/multi_map_client.cpp
)
ament_target_dependencies(multi_map_client
  rclcpp
  rclcpp_action
  geometry_msgs
  mobile_robot_msgs
)

add_executable(wormhole_recorder
  src/wormhole_recorder.cpp
)
ament_target_dependencies(wormhole_recorder
  ament_index_cpp
  rclcpp
  geometry_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(wormhole_recorder
  wormhole_db_lib
  SQLite::SQLite3
)

install(TARGETS
  wormhole_db_lib
  multi_map_navigator
  multi_map_client
  wormhole_recorder
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY database launch config rviz maps worlds models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/multi_map_navigator.py
  scripts/send_multimap_goal.py
  scripts/wormhole_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
```

Build and verify Python syntax:
```bash
cd ~/ros2_multimap_navigation_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mobile_robot_msgs mobile_robot_multimap --symlink-install --parallel-workers 2
source install/setup.bash
```
```bash
python3 -m py_compile ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/door_manager.py && echo "Milestone 7 DoorManager Python syntax OK"
```

**Quick Standalone Check (Confirm `DoorManager` Services Before Full Sim):**
```bash
# Terminal 1: Start C++ multi_map_navigator (or multi_map_navigator.py)
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_navigator --ros-args \
  -p database_path:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db \
  -p maps_directory:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/maps
```
```bash
# Terminal 2: Verify DoorManager services and close/re-open a doorway cleanly
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service list -t | grep -E "set_wormhole_state|probe_door"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder set-door hall bedroom_1 closed
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py set-door hall bedroom_1 open
```
*(Press `Ctrl+C` in Terminal 1 before running Step 7.3 full simulation bringup.)*

### Step 7.3: Terminal 1 — Launch Bringup FIRST *(Before Calling Door Services!)*

Always start the full navigation stack in **Terminal 1** first (otherwise `/set_wormhole_state` and `/probe_door` will wait forever for `/multi_map_navigator`):

```bash
# Option A — Gazebo Classic + C++ (default):
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=classic use_cpp:=true
```
```bash
# Option B — Ignition Gazebo Fortress + C++ (or use_py:=true for Python):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_cpp:=true
```
```bash
# Option C — Modern Gazebo (Gz Sim) + Python (or use_cpp:=true for C++):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_py:=true
```

### ⚡ MILESTONE 7 VERIFICATION — All Individual Doorway Close / Open Commands, RViz Sync & LiDAR Auto-Detection

> [!IMPORTANT]
> **How Both Known & Unknown Closed Doors Update RViz, Costmaps, and Feedback:**
> 1. **Known Door Closed via Service (`/set_wormhole_state`) or CLI (`wormhole_recorder set-door`):**
>    - `wormholes.is_open` flips to `0` (`false`) in SQLite.
>    - **RViz Updates Immediately (~100 ms):** A red animated sliding barrier (`ns='closed_doors'`) + `"DOOR CLOSED"` label sweeps shut across that doorway in `/wormhole_markers`. *(Open doors stay hidden; only closed doors appear red!)*
>    - **Nav2 Costmap Wall:** `/closed_doors_cloud` publishes a `1.80 m` wide `PointCloud2` wall directly into Nav2's `door_barrier_layer`, blocking even direct RViz clicks across that threshold.
>    - **Mid-Run Replan:** If the robot is **already driving toward that doorway**, it cancels immediately, updates RViz, re-runs Dijkstra, and detours through an alternate open room (or aborts with `No open wormhole path` if every entrance is shut).
> 2. **Unknown Physically Closed Door (Robot Discovers It Live via LiDAR `auto_door_detect`):**
>    - Suppose **nobody told the robot** (`is_open=1` in DB), you send `bedroom_3`, and a real physical door/obstacle sits closed across `hall <-> bedroom_3` (`-4.0, -4.0`).
>    - As soon as the robot has line-of-sight (`<= 6.0 m`) and `/scan` sees `>= 4` hits (`>= 0.25 m` lateral span inside the doorway threshold) held for `>= 1.5 s`:
>      - `multi_map_navigator` **automatically updates `wormholes.db` to `CLOSED`**,
>      - **RViz automatically turns that doorway RED (`"DOOR CLOSED"`)** within `100 ms` (`ns='closed_doors'`),
>      - **Action feedback immediately notifies your client:** `AUTO-DOOR DETECT: Physical door closed -> replanning!`, and
>      - The robot **automatically detours** via `hall -> dining_room -> bedroom_3` without colliding!
> 3. **Startup Reset:** Relaunching with default `reset_doors_on_startup:=true` re-opens all doors cleanly (`reset_doors_on_startup:=false` preserves closed state across restarts).

#### Click-to-Toggle Doors Directly Inside RViz2 *(No Extra Window!)*

Every doorway renders an interactive colored cube above its frame (`/wormhole_interactive_markers` -> **Green** = OPEN, **Red** = CLOSED):
1. In the **RViz2 top toolbar**, click **`Interact`** (next to `Move Camera`).
2. Each doorway displays a color-coded handle + high-contrast label (**Green cube + `OPEN`** when passable, **Red cube + `CLOSED`** when shut). **Left-Click** any cube directly inside the RViz 3D viewport!
3. The doorway flips `OPEN <-> CLOSED` in `wormholes.db`, slides the red RViz barrier shut/open within `100 ms`, updates `/closed_doors_cloud`, and replans any active robot mission immediately.

#### All 9 Individual Doorways — Close & Open Commands (`is_open: false` / `is_open: true`)
*(Close any single doorway below; replace `is_open: false` with `is_open: true` to re-open that exact door, or set `bidirectional: false` for a one-way door. Quick Re-Open commands follow immediately below.)*

```bash
# 1. Close Doorway: Grand Hall <-> Master Bedroom 1 (-4.0, 4.0) [Isolates bedroom_1!]
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState   "{from_map: 'hall', to_map: 'bedroom_1', is_open: false, bidirectional: true}"
```
```bash
# 2. Close Doorway: Grand Hall <-> Central Bathroom (0.0, 4.0) [Isolates bathroom!]
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState   "{from_map: 'hall', to_map: 'bathroom', is_open: false, bidirectional: true}"
```
```bash
# 3. Close Doorway: Grand Hall <-> Guest Bedroom 2 (4.0, 4.0) [Isolates bedroom_2!]
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState   "{from_map: 'hall', to_map: 'bedroom_2', is_open: false, bidirectional: true}"
```
```bash
# 4. Close Doorway: Grand Hall <-> Home Study (-6.0, 0.0) [Isolates study!]
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState   "{from_map: 'hall', to_map: 'study', is_open: false, bidirectional: true}"
```
```bash
# 5. Close Doorway: Grand Hall <-> Kids Bedroom 3 (-4.0, -4.0) [Auto-detours via dining_room!]
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState   "{from_map: 'hall', to_map: 'bedroom_3', is_open: false, bidirectional: true}"
```
```bash
# 6. Close Doorway: Grand Hall <-> Dining Room (2.0, -4.0) [Auto-detours via bedroom_3 or kitchen!]
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState   "{from_map: 'hall', to_map: 'dining_room', is_open: false, bidirectional: true}"
```
```bash
# 7. Close Doorway: Grand Hall <-> Kitchen (6.0, 0.0) [Auto-detours via dining_room!]
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState   "{from_map: 'hall', to_map: 'kitchen', is_open: false, bidirectional: true}"
```
```bash
# 8. Close Doorway: Kids Bedroom 3 <-> Dining Room (-2.0, -6.5)
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState   "{from_map: 'bedroom_3', to_map: 'dining_room', is_open: false, bidirectional: true}"
```
```bash
# 9. Close Doorway: Dining Room <-> Kitchen (6.0, -6.5)
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState   "{from_map: 'dining_room', to_map: 'kitchen', is_open: false, bidirectional: true}"
```

#### Live Mid-Navigation Detour Test (`hall <-> bedroom_3` Closed Mid-Run)
```bash
# Terminal 2 — Start driving from hall into bedroom_3:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client bedroom_3
```
```bash
# Terminal 3 (2 seconds later) — Slam hall <-> bedroom_3 shut; watch robot replan via dining_room!
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState   "{from_map: 'hall', to_map: 'bedroom_3', is_open: false, bidirectional: true}"
```
#### Re-open ANY Closed Doorway Individually (Separate Terminal Commands)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState "{from_map: 'hall', to_map: 'bedroom_1', is_open: true, bidirectional: true}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState "{from_map: 'hall', to_map: 'bathroom', is_open: true, bidirectional: true}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState "{from_map: 'hall', to_map: 'bedroom_2', is_open: true, bidirectional: true}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState "{from_map: 'hall', to_map: 'study', is_open: true, bidirectional: true}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState "{from_map: 'hall', to_map: 'bedroom_3', is_open: true, bidirectional: true}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState "{from_map: 'hall', to_map: 'dining_room', is_open: true, bidirectional: true}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState "{from_map: 'hall', to_map: 'kitchen', is_open: true, bidirectional: true}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState "{from_map: 'bedroom_3', to_map: 'dining_room', is_open: true, bidirectional: true}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState "{from_map: 'dining_room', to_map: 'kitchen', is_open: true, bidirectional: true}"
```

> [!WARNING]
> **Dead-End Rooms vs. Loops:**
> Rooms `bedroom_1`, `bathroom`, `bedroom_2`, and `study` have **only 1 doorway** (since outer/adjacent partition walls are sealed solid). If their door is closed (before or mid-navigation), the robot **does not give up**—it drives cleanly to `~1.15 m` in front of the closed doorway and **waits politely until you re-open the door** (via RViz `Interact` or `/set_wormhole_state` or physical clearance), **yields immediately if you send a different goal**, or **auto-docks to `charging_dock` if battery drops low**—whereas `bedroom_3`, `dining_room`, and `kitchen` form a south loop that immediately detours through alternate open doors!

#### LiDAR Auto-Detect Physically Closed Doors (Self-Healing Routing) & `/probe_door`

Want to test **real unknown closed-door detection** *without* calling `/set_wormhole_state` beforehand? Spawn a solid door box across **any** of the 9 doorways in Ignition (`sim:=ign`) so the robot still thinks that doorway is OPEN (`is_open=1`), then send a navigation goal through it:
- As soon as the robot has line-of-sight (`<= 6.0 m`) and `/scan` sees `>= 4` hits across the threshold held for `>= 1.5 s`, `multi_map_navigator` **marks the doorway CLOSED in `wormholes.db`**, **renders the red `"DOOR CLOSED"` barrier in RViz**, prints **`AUTO-DOOR DETECT: Physical door closed -> replanning!`**, and **automatically replans** via an alternate open route (or cleanly reports `ABORTED` if it was a single-door room like `bedroom_1`, `bathroom`, `bedroom_2`, or `study`).
- **Automatic Self-Healing Re-Open:** Once an auto-closed doorway (`temp_closed_door_*`) is removed/opened again while visible (`<= 6.5 m`, `>= 3` LiDAR rays shooting cleanly through into the next room for `>= 1.5 s`), `multi_map_navigator` **automatically re-opens it** in `wormholes.db`, clears the red RViz barrier, and clears costmaps (or you can manually re-check any time with `/probe_door`).

##### Spawn a Temporary Physical Closed Door at ANY of the 9 Doorways (Ignition)

```bash
# 1. Block Doorway: hall <-> bedroom_1 (-4.0, 4.0) [North wall]
cat <<'EOF' > /tmp/closed_door_b1.sdf
<sdf version="1.6"><model name="temp_closed_door_b1"><static>true</static><pose>-4.0 4.0 0.5 0 0 0</pose><link name="link"><collision name="c"><geometry><box><size>1.4 0.25 1.0</size></box></geometry></collision><visual name="v"><geometry><box><size>1.4 0.25 1.0</size></box></geometry></visual></link></model></sdf>
EOF
ign service -s /world/big_home_world/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 10000 --req 'sdf_filename: "/tmp/closed_door_b1.sdf"'
```
```bash
# 2. Block Doorway: hall <-> bathroom (0.0, 4.0) [North wall]
cat <<'EOF' > /tmp/closed_door_bath.sdf
<sdf version="1.6"><model name="temp_closed_door_bath"><static>true</static><pose>0.0 4.0 0.5 0 0 0</pose><link name="link"><collision name="c"><geometry><box><size>1.4 0.25 1.0</size></box></geometry></collision><visual name="v"><geometry><box><size>1.4 0.25 1.0</size></box></geometry></visual></link></model></sdf>
EOF
ign service -s /world/big_home_world/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 10000 --req 'sdf_filename: "/tmp/closed_door_bath.sdf"'
```
```bash
# 3. Block Doorway: hall <-> bedroom_2 (4.0, 4.0) [North wall]
cat <<'EOF' > /tmp/closed_door_b2.sdf
<sdf version="1.6"><model name="temp_closed_door_b2"><static>true</static><pose>4.0 4.0 0.5 0 0 0</pose><link name="link"><collision name="c"><geometry><box><size>1.4 0.25 1.0</size></box></geometry></collision><visual name="v"><geometry><box><size>1.4 0.25 1.0</size></box></geometry></visual></link></model></sdf>
EOF
ign service -s /world/big_home_world/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 10000 --req 'sdf_filename: "/tmp/closed_door_b2.sdf"'
```
```bash
# 4. Block Doorway: hall <-> study (-6.0, 0.0) [West wall]
cat <<'EOF' > /tmp/closed_door_study.sdf
<sdf version="1.6"><model name="temp_closed_door_study"><static>true</static><pose>-6.0 0.0 0.5 0 0 0</pose><link name="link"><collision name="c"><geometry><box><size>0.25 1.4 1.0</size></box></geometry></collision><visual name="v"><geometry><box><size>0.25 1.4 1.0</size></box></geometry></visual></link></model></sdf>
EOF
ign service -s /world/big_home_world/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 10000 --req 'sdf_filename: "/tmp/closed_door_study.sdf"'
```
```bash
# 5. Block Doorway: hall <-> bedroom_3 (-4.0, -4.0) [South wall — auto-detours via dining_room!]
cat <<'EOF' > /tmp/closed_door_b3.sdf
<sdf version="1.6"><model name="temp_closed_door_b3"><static>true</static><pose>-4.0 -4.0 0.5 0 0 0</pose><link name="link"><collision name="c"><geometry><box><size>1.4 0.25 1.0</size></box></geometry></collision><visual name="v"><geometry><box><size>1.4 0.25 1.0</size></box></geometry></visual></link></model></sdf>
EOF
ign service -s /world/big_home_world/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 10000 --req 'sdf_filename: "/tmp/closed_door_b3.sdf"'
```
```bash
# 6. Block Doorway: hall <-> dining_room (2.0, -4.0) [South wall — auto-detours via bedroom_3 or kitchen!]
cat <<'EOF' > /tmp/closed_door_dr.sdf
<sdf version="1.6"><model name="temp_closed_door_dr"><static>true</static><pose>2.0 -4.0 0.5 0 0 0</pose><link name="link"><collision name="c"><geometry><box><size>1.4 0.25 1.0</size></box></geometry></collision><visual name="v"><geometry><box><size>1.4 0.25 1.0</size></box></geometry></visual></link></model></sdf>
EOF
ign service -s /world/big_home_world/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 10000 --req 'sdf_filename: "/tmp/closed_door_dr.sdf"'
```
```bash
# 7. Block Doorway: hall <-> kitchen (6.0, 0.0) [East wall — auto-detours via dining_room!]
cat <<'EOF' > /tmp/closed_door_kit.sdf
<sdf version="1.6"><model name="temp_closed_door_kit"><static>true</static><pose>6.0 0.0 0.5 0 0 0</pose><link name="link"><collision name="c"><geometry><box><size>0.25 1.4 1.0</size></box></geometry></collision><visual name="v"><geometry><box><size>0.25 1.4 1.0</size></box></geometry></visual></link></model></sdf>
EOF
ign service -s /world/big_home_world/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 10000 --req 'sdf_filename: "/tmp/closed_door_kit.sdf"'
```
```bash
# 8. Block Doorway: bedroom_3 <-> dining_room (-2.0, -6.5) [South partition]
cat <<'EOF' > /tmp/closed_door_b3dr.sdf
<sdf version="1.6"><model name="temp_closed_door_b3dr"><static>true</static><pose>-2.0 -6.5 0.5 0 0 0</pose><link name="link"><collision name="c"><geometry><box><size>0.25 1.4 1.0</size></box></geometry></collision><visual name="v"><geometry><box><size>0.25 1.4 1.0</size></box></geometry></visual></link></model></sdf>
EOF
ign service -s /world/big_home_world/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 10000 --req 'sdf_filename: "/tmp/closed_door_b3dr.sdf"'
```
```bash
# 9. Block Doorway: dining_room <-> kitchen (6.0, -6.5) [South partition]
cat <<'EOF' > /tmp/closed_door_drkit.sdf
<sdf version="1.6"><model name="temp_closed_door_drkit"><static>true</static><pose>6.0 -6.5 0.5 0 0 0</pose><link name="link"><collision name="c"><geometry><box><size>0.25 1.4 1.0</size></box></geometry></collision><visual name="v"><geometry><box><size>0.25 1.4 1.0</size></box></geometry></visual></link></model></sdf>
EOF
ign service -s /world/big_home_world/create --reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean --timeout 10000 --req 'sdf_filename: "/tmp/closed_door_drkit.sdf"'
```

##### Send Goal -> Watch Auto-Close & Replan -> Remove Door Box -> Auto-Reopen with `/probe_door`

```bash
# Terminal 2 — Send goal toward the blocked room (e.g. bedroom_3, kitchen, or dining_room):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client bedroom_3
```
*(Python client equivalent: `ros2 run mobile_robot_multimap send_multimap_goal.py bedroom_3`.)*

Remove any spawned physical door model (`temp_closed_door_b1`, `temp_closed_door_bath`, `temp_closed_door_b2`, `temp_closed_door_study`, `temp_closed_door_b3`, `temp_closed_door_dr`, `temp_closed_door_kit`, `temp_closed_door_b3dr`, or `temp_closed_door_drkit`):
```bash
ign service -s /world/big_home_world/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 10000 --req 'name: "temp_closed_door_b1" type: MODEL'
```
```bash
ign service -s /world/big_home_world/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 10000 --req 'name: "temp_closed_door_bath" type: MODEL'
```
```bash
ign service -s /world/big_home_world/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 10000 --req 'name: "temp_closed_door_b2" type: MODEL'
```
```bash
ign service -s /world/big_home_world/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 10000 --req 'name: "temp_closed_door_study" type: MODEL'
```
```bash
ign service -s /world/big_home_world/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 10000 --req 'name: "temp_closed_door_b3" type: MODEL'
```
```bash
ign service -s /world/big_home_world/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 10000 --req 'name: "temp_closed_door_dr" type: MODEL'
```
```bash
ign service -s /world/big_home_world/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 10000 --req 'name: "temp_closed_door_kit" type: MODEL'
```
```bash
ign service -s /world/big_home_world/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 10000 --req 'name: "temp_closed_door_b3dr" type: MODEL'
```
```bash
ign service -s /world/big_home_world/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 10000 --req 'name: "temp_closed_door_drkit" type: MODEL'
```

*(Using **Gazebo Classic (`sim:=classic`)** or **Modern Gazebo (`sim:=gz`)**? Use the exact same `/tmp/closed_door_*.sdf` file:)*
```bash
# Gazebo Classic (sim:=classic) — spawn / remove physical closed door:
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run gazebo_ros spawn_entity.py -entity temp_closed_door_b3 -file /tmp/closed_door_b3.sdf
```
```bash
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: 'temp_closed_door_b3'}"
```
```bash
# Modern Gazebo (sim:=gz) — spawn / remove physical closed door:
gz service -s /world/big_home_world/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 --req 'sdf_filename: "/tmp/closed_door_b3.sdf"'
```
```bash
gz service -s /world/big_home_world/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 10000 --req 'name: "temp_closed_door_b3" type: MODEL'
```

Probe a doorway on LiDAR to auto-update `is_open` in `wormholes.db` & clear the RViz red barrier once opened:
```bash
# Terminal 2 — Probe via ROS 2 service (/probe_door):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /probe_door mobile_robot_msgs/srv/ProbeDoor "{from_map: 'hall', to_map: 'bedroom_3'}"
```
```bash
# Equivalent CLI probe command (C++):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder probe-door hall bedroom_3
```
```bash
# Equivalent CLI probe command (Python):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py probe-door hall bedroom_3
```

*(Optional launch parameter `auto_door_detect:=true|false` controls automatic LiDAR door closing during navigation.)*

---

## <a id="milestone-8-per-room-keep-out-no_go--speed-zone-slow_zone-polygons-set_zone"></a>Milestone 8: Per-Room Keep-Out (`NO_GO`) & Speed-Zone (`SLOW_ZONE`) Polygons (`/set_zone`)

* **Package**: `mobile_robot_multimap`
* **Features**: SQLite `zones` polygons via `/set_zone` or `wormhole_recorder add-zone ... auto --click` (automatic room detection from clicked corners), `NO_GO` `/zone_obstacles_cloud` Nav2 keep-out mask, live `SLOW_ZONE` speed throttling, and clean `reset_zones_on_startup` defaults.

```mermaid
flowchart TD
    ZoneCmd["/set_zone OR add-zone auto --click"] --> ZoneCheck{"Zone Type"}
    ZoneCheck -->|"NO_GO"| CostmapMask["/zone_obstacles_cloud -> Nav2 keepout_zones Barrier"]
    ZoneCheck -->|"SLOW_ZONE"| SpeedLimit["Throttle FollowPath.desired_linear_vel on Entry -> Restore on Exit"]
```

In real homes, hospitals, and warehouses, you rarely want the robot blasting full speed through narrow rugs/bathrooms or rolling over freshly mopped floors:
- **`NO_GO` Zones (Nav2 Keep-Out Costmap Mask):** Stored in the SQLite `zones` table (`database/schema.sql`), rendered as **red polygons** (`ns='zones'` on `/wormhole_markers`), and rasterized into **`/zone_obstacles_cloud`** (`sensor_msgs/PointCloud2`) subscribed by `door_barrier_layer` (`keepout_zones`) in `config/multimap_nav2_params.yaml`—forcing both local and global planners to steer cleanly around the hazard.
- **`SLOW_ZONE` Polygons (Live Speed Throttling):** Rendered as **amber/orange polygons** in RViz. Whenever `base_footprint` enters any enabled `SLOW_ZONE` in the active room, `multi_map_navigator` (`C++` & `Python`) automatically throttles `/controller_server` `FollowPath.desired_linear_vel` (and `diff_drive_controller`) down to the zone's `speed_limit` (e.g., `0.18 m/s`), and seamlessly restores your normal `max_speed` (`0.35 m/s` or whatever you set) as soon as the robot exits!

### Step 8.0a: Create C++ `ZoneManager` Header (`include/mobile_robot_multimap/zone_manager.hpp`)

Create `zone_manager.hpp`, `zone_manager.cpp`, and `mobile_robot_multimap/zone_manager.py` to activate `/set_zone`, `/zone_obstacles_cloud`, RViz polygon markers, and live `SLOW_ZONE` speed throttling:

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/zone_manager.hpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/zone_manager.hpp
```

Paste and save:

```cpp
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
```

### Step 8.0b: Create C++ `ZoneManager` Implementation (`src/zone_manager.cpp`)

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/zone_manager.cpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/zone_manager.cpp
```

Paste and save:

```cpp
/*
 * ================================================================================
 * Milestone 8 — C++ ZoneManager Implementation
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Handles /set_zone service requests, rasterizes NO_GO zones into
 * /zone_obstacles_cloud, and dynamically throttles speed in SLOW_ZONE areas.
 * ================================================================================
 */

#include "mobile_robot_multimap/zone_manager.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>

namespace mobile_robot_multimap
{

ZoneManager::ZoneManager(const NavigatorContext & ctx)
: ctx_(ctx)
{
  set_zone_srv_ = ctx_.node->create_service<mobile_robot_msgs::srv::SetZone>(
    "/set_zone",
    std::bind(&ZoneManager::handleSetZone, this,
      std::placeholders::_1, std::placeholders::_2));
  zones_cloud_pub_ = ctx_.node->create_publisher<sensor_msgs::msg::PointCloud2>(
    "/zone_obstacles_cloud", 10);
}

void ZoneManager::handleSetZone(
  const std::shared_ptr<mobile_robot_msgs::srv::SetZone::Request> req,
  std::shared_ptr<mobile_robot_msgs::srv::SetZone::Response> res)
{
  if (req->name.empty()) {
    res->success = false;
    res->message = "Zone name cannot be empty.";
    return;
  }

  bool ok = false;
  bool should_clear_costmap = false;
  std::string msg;
  const std::string cur_map = ctx_.get_current_map();
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    if (req->remove) {
      ok = ctx_.db->removeZone(req->name);
      msg = ok ? ("Removed zone '" + req->name + "'") : ctx_.db->lastError();
      should_clear_costmap = ok;
    } else if (req->vertices.empty()) {
      ok = ctx_.db->setZoneEnabled(req->name, req->enabled);
      msg = ok
        ? ("Updated zone '" + req->name + "' enabled=" + (req->enabled ? "true" : "false"))
        : ctx_.db->lastError();
      should_clear_costmap = ok && !req->enabled;
    } else {
      std::string zt = req->zone_type;
      for (auto & c : zt) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
      }
      if (zt != "NO_GO" && zt != "SLOW_ZONE") {
        res->success = false;
        res->message = "zone_type must be 'NO_GO' or 'SLOW_ZONE'.";
        return;
      }
      if (req->vertices.size() < 3) {
        res->success = false;
        res->message = "Polygon zone requires at least 3 vertices.";
        return;
      }
      ZoneInfo z;
      z.name = req->name;
      z.room_name = req->room_name.empty() ? cur_map : req->room_name;
      z.zone_type = zt;
      for (const auto & pt : req->vertices) {
        z.vertices.push_back({pt.x, pt.y});
      }
      z.speed_limit = (req->speed_limit > 0.05f)
        ? std::clamp(static_cast<double>(req->speed_limit), 0.05, 1.0)
        : 0.18;
      z.enabled = req->enabled;
      ok = ctx_.db->upsertZone(z);
      msg = ok
        ? ("Saved zone '" + z.name + "' (" + z.zone_type + ") in '" + z.room_name + "'")
        : ctx_.db->lastError();
      should_clear_costmap = ok && !z.enabled;
    }
    if (ok) {
      *ctx_.cached_zones = ctx_.db->getAllZones(false);
    }
  }

  res->success = ok;
  res->message = msg;
  if (ok) {
    publishZonesCloud();
    ctx_.publish_markers();
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    if (ctx_.get_robot_pose(rx, ry, ryaw)) {
      updateZoneSpeedThrottle(rx, ry);
    }
    if (should_clear_costmap) {
      ctx_.clear_costmaps_async();
    }
    RCLCPP_INFO(ctx_.node->get_logger(), "[Semantic Zones] %s", msg.c_str());
  } else {
    RCLCPP_WARN(ctx_.node->get_logger(), "[Semantic Zones] %s", msg.c_str());
  }
}

void ZoneManager::publishZonesCloud()
{
  const std::string cur_map = ctx_.get_current_map();
  std::vector<ZoneInfo> zones;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    zones = *ctx_.cached_zones;
  }

  std::vector<float> pts;
  for (const auto & z : zones) {
    if (!z.enabled || z.zone_type != "NO_GO" || z.room_name != cur_map || z.vertices.size() < 3) {
      continue;
    }
    double xmin = z.vertices[0].x, xmax = z.vertices[0].x;
    double ymin = z.vertices[0].y, ymax = z.vertices[0].y;
    for (const auto & v : z.vertices) {
      xmin = std::min(xmin, v.x);
      xmax = std::max(xmax, v.x);
      ymin = std::min(ymin, v.y);
      ymax = std::max(ymax, v.y);
    }
    const size_t n_v = z.vertices.size();
    for (size_t i = 0; i < n_v; ++i) {
      const auto & v0 = z.vertices[i];
      const auto & v1 = z.vertices[(i + 1) % n_v];
      const double seg = std::hypot(v1.x - v0.x, v1.y - v0.y);
      const int steps = std::max(1, static_cast<int>(seg / 0.10));
      for (int k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(steps);
        pts.push_back(static_cast<float>(v0.x + t * (v1.x - v0.x)));
        pts.push_back(static_cast<float>(v0.y + t * (v1.y - v0.y)));
        pts.push_back(0.15f);
      }
    }
    for (double y = ymin; y <= ymax + 1e-6; y += 0.15) {
      for (double x = xmin; x <= xmax + 1e-6; x += 0.15) {
        if (WormholeDatabase::pointInPolygon(x, y, z.vertices)) {
          pts.push_back(static_cast<float>(x));
          pts.push_back(static_cast<float>(y));
          pts.push_back(0.15f);
        }
      }
    }
  }

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "map";
  cloud.header.stamp = ctx_.node->now();
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(pts.size() / 3);
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = 12;
  cloud.row_step = cloud.point_step * cloud.width;
  const char * names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    sensor_msgs::msg::PointField f;
    f.name = names[i];
    f.offset = static_cast<uint32_t>(i * 4);
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    cloud.fields.push_back(f);
  }
  cloud.data.resize(pts.size() * sizeof(float));
  if (!pts.empty()) {
    std::memcpy(cloud.data.data(), pts.data(), cloud.data.size());
  }
  zones_cloud_pub_->publish(cloud);
}

void ZoneManager::appendZoneMarkers(
  visualization_msgs::msg::MarkerArray & arr,
  const std::vector<ZoneInfo> & zones,
  const std::string & current_map,
  const rclcpp::Time & stamp,
  std::string & marker_sig)
{
  int zone_mid = 0;
  for (const auto & z : zones) {
    if (!z.enabled || z.room_name != current_map || z.vertices.size() < 3) {
      continue;
    }
    marker_sig += ";" + z.name + ":" + z.zone_type + ":" + std::to_string(z.vertices.size());
    const bool is_nogo = (z.zone_type == "NO_GO");
    visualization_msgs::msg::Marker poly;
    poly.header.frame_id = "map";
    poly.header.stamp = stamp;
    poly.ns = "zones";
    poly.id = zone_mid++;
    poly.type = visualization_msgs::msg::Marker::LINE_STRIP;
    poly.action = visualization_msgs::msg::Marker::ADD;
    poly.scale.x = 0.08;
    poly.color.r = 0.98f;
    poly.color.g = is_nogo ? 0.16f : 0.72f;
    poly.color.b = is_nogo ? 0.10f : 0.05f;
    poly.color.a = 0.95f;
    double cx = 0.0, cy = 0.0;
    for (const auto & v : z.vertices) {
      geometry_msgs::msg::Point pt;
      pt.x = v.x;
      pt.y = v.y;
      pt.z = 0.05;
      poly.points.push_back(pt);
      cx += v.x;
      cy += v.y;
    }
    geometry_msgs::msg::Point close_pt;
    close_pt.x = z.vertices.front().x;
    close_pt.y = z.vertices.front().y;
    close_pt.z = 0.05;
    poly.points.push_back(close_pt);
    arr.markers.push_back(poly);

    visualization_msgs::msg::Marker lbl;
    lbl.header.frame_id = "map";
    lbl.header.stamp = stamp;
    lbl.ns = "zones";
    lbl.id = zone_mid++;
    lbl.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    lbl.action = visualization_msgs::msg::Marker::ADD;
    lbl.pose.position.x = cx / static_cast<double>(z.vertices.size());
    lbl.pose.position.y = cy / static_cast<double>(z.vertices.size());
    lbl.pose.position.z = 0.45;
    lbl.scale.z = 0.22;
    lbl.color.r = poly.color.r;
    lbl.color.g = poly.color.g;
    lbl.color.b = poly.color.b;
    lbl.color.a = 1.0f;
    lbl.text = is_nogo
      ? ("NO-GO: " + z.name)
      : ("SLOW (" + std::to_string(z.speed_limit).substr(0, 4) + "m/s): " + z.name);
    arr.markers.push_back(lbl);
  }
  for (int stale_id = zone_mid; stale_id < prev_zone_marker_count_; ++stale_id) {
    visualization_msgs::msg::Marker del_z;
    del_z.header.frame_id = "map";
    del_z.header.stamp = stamp;
    del_z.ns = "zones";
    del_z.id = stale_id;
    del_z.action = visualization_msgs::msg::Marker::DELETE;
    arr.markers.push_back(del_z);
  }
  prev_zone_marker_count_ = zone_mid;
}

void ZoneManager::updateZoneSpeedThrottle(double rx, double ry)
{
  const std::string cur_map = ctx_.get_current_map();
  const double user_speed = ctx_.get_user_max_speed();
  const double cur_speed = ctx_.get_max_speed();
  std::vector<ZoneInfo> zones;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    zones = *ctx_.cached_zones;
  }
  std::string matched_name;
  double matched_limit = user_speed;
  for (const auto & z : zones) {
    if (!z.enabled || z.zone_type != "SLOW_ZONE" || z.room_name != cur_map) {
      continue;
    }
    if (WormholeDatabase::pointInPolygon(rx, ry, z.vertices)) {
      if (matched_name.empty() || z.speed_limit < matched_limit) {
        matched_name = z.name;
        matched_limit = std::min(user_speed, z.speed_limit);
      }
    }
  }
  if (!matched_name.empty()) {
    if (active_slow_zone_ != matched_name || std::abs(cur_speed - matched_limit) > 0.01) {
      active_slow_zone_ = matched_name;
      RCLCPP_INFO(ctx_.node->get_logger(),
        "[SLOW_ZONE] Entered '%s' -> throttling max_speed to %.2f m/s",
        matched_name.c_str(), matched_limit);
      ctx_.apply_max_speed(matched_limit, false);
    }
  } else if (!active_slow_zone_.empty()) {
    RCLCPP_INFO(ctx_.node->get_logger(),
      "[SLOW_ZONE] Exited '%s' -> restoring max_speed to %.2f m/s",
      active_slow_zone_.c_str(), user_speed);
    active_slow_zone_.clear();
    ctx_.apply_max_speed(user_speed, false);
  }
}

}  // namespace mobile_robot_multimap
```

### Step 8.0c: Create Python `ZoneManager` Module (`mobile_robot_multimap/zone_manager.py`)

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/zone_manager.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/zone_manager.py
```

Paste and save:

```python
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
```

### Step 8.1: Update Nav2 Keep-Out Layer (`config/multimap_nav2_params.yaml`) & Verify `zones` SQL

For **Milestone 8**:
1. **`ZoneManager` (`zone_manager.hpp` / `zone_manager.cpp` / `zone_manager.py`, Step 8.0)** serves `/set_zone`, publishes `/zone_obstacles_cloud` for `NO_GO` polygons, and runs `ZoneManager::updateZoneSpeedThrottle()` (`FollowPath.desired_linear_vel` throttling inside `SLOW_ZONE` polygons).
2. **`config/multimap_nav2_params.yaml` (`door_barrier_layer`)**: **Replace** `~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config/multimap_nav2_params.yaml` *(or edit `door_barrier_layer` in both `local_costmap` and `global_costmap` to add `keepout_zones` on `/zone_obstacles_cloud`)*:

```bash
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/config/multimap_nav2_params.yaml
```

Replace and save:

```yaml
# ==============================================================================
# Nav2 Stack Production Parameter Configuration (Mobile Robot Decoupled Architecture)
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# Tuned for: 4-Wheel Differential Drive Mobile Robot (0.40m x 0.30m)
# Frame Hierarchy: map -> odom -> base_footprint -> base_link -> lidar_link
# Output Topic: /cmd_vel_nav (multiplexed to /cmd_vel via twist_mux)
# ==============================================================================

# ==============================================================================
# 1. AMCL (Adaptive Monte Carlo Localization)
# ==============================================================================
amcl:
  ros__parameters:
    use_sim_time: True
    alpha1: 0.05
    alpha2: 0.05
    alpha3: 0.05
    alpha4: 0.05
    base_frame_id: "base_footprint"
    beam_skip_distance: 0.5
    beam_skip_error_threshold: 0.9
    beam_skip_threshold: 0.3
    do_beamskip: false
    global_frame_id: "map"
    lambda_short: 0.1
    laser_likelihood_max_dist: 2.0
    laser_max_range: 12.0
    laser_min_range: 0.15
    laser_model_type: "likelihood_field"
    max_beams: 120
    max_particles: 3000
    min_particles: 500
    odom_frame_id: "odom"
    pf_err: 0.02
    pf_z: 0.99
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    resample_interval: 1
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    save_pose_rate: 2.0
    sigma_hit: 0.10
    tf_broadcast: true
    transform_tolerance: 3.0
    update_min_a: 0.05
    update_min_d: 0.05
    z_hit: 0.90
    z_max: 0.05
    z_rand: 0.05
    z_short: 0.05
    scan_topic: /scan
    set_initial_pose: true
    always_reset_initial_pose: true
    initial_pose:
      x: 0.0
      y: 0.0
      z: 0.0
      yaw: 0.0

# ==============================================================================
# 2. Behavior Tree (BT) Navigator
# ==============================================================================
bt_navigator:
  ros__parameters:
    use_sim_time: True
    global_frame: map
    robot_base_frame: base_footprint
    odom_topic: /odom
    transform_tolerance: 3.0
    bt_loop_duration: 10
    default_server_timeout: 1000
    wait_for_service_timeout: 1000
    action_server_result_timeout: 900.0
    enable_groot_monitoring: false
    default_nav_to_pose_bt_xml: "/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml"
    default_nav_through_poses_bt_xml: "/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml"
    navigators: ["navigate_to_pose", "navigate_through_poses"]
    navigate_to_pose:
      plugin: "nav2_bt_navigator/NavigateToPoseNavigator"
    navigate_through_poses:
      plugin: "nav2_bt_navigator/NavigateThroughPosesNavigator"
    plugin_lib_names:
      - nav2_compute_path_to_pose_action_bt_node
      - nav2_compute_path_through_poses_action_bt_node
      - nav2_smooth_path_action_bt_node
      - nav2_follow_path_action_bt_node
      - nav2_spin_action_bt_node
      - nav2_wait_action_bt_node
      - nav2_assisted_teleop_action_bt_node
      - nav2_back_up_action_bt_node
      - nav2_drive_on_heading_bt_node
      - nav2_clear_costmap_service_bt_node
      - nav2_is_stuck_condition_bt_node
      - nav2_goal_reached_condition_bt_node
      - nav2_goal_updated_condition_bt_node
      - nav2_globally_updated_goal_condition_bt_node
      - nav2_is_path_valid_condition_bt_node
      - nav2_initial_pose_received_condition_bt_node
      - nav2_reinitialize_global_localization_service_bt_node
      - nav2_rate_controller_bt_node
      - nav2_distance_controller_bt_node
      - nav2_speed_controller_bt_node
      - nav2_truncate_path_action_bt_node
      - nav2_truncate_path_local_action_bt_node
      - nav2_goal_updater_node_bt_node
      - nav2_recovery_node_bt_node
      - nav2_pipeline_sequence_bt_node
      - nav2_round_robin_node_bt_node
      - nav2_transform_available_condition_bt_node
      - nav2_time_expired_condition_bt_node
      - nav2_path_expiring_timer_condition
      - nav2_distance_traveled_condition_bt_node
      - nav2_single_trigger_bt_node
      - nav2_goal_updated_controller_bt_node
      - nav2_is_battery_low_condition_bt_node
      - nav2_navigate_through_poses_action_bt_node
      - nav2_navigate_to_pose_action_bt_node
      - nav2_remove_passed_goals_action_bt_node
      - nav2_planner_selector_bt_node
      - nav2_controller_selector_bt_node
      - nav2_goal_checker_selector_bt_node
      - nav2_controller_cancel_bt_node
      - nav2_path_longer_on_approach_bt_node
      - nav2_wait_cancel_bt_node
      - nav2_spin_cancel_bt_node
      - nav2_back_up_cancel_bt_node
      - nav2_assisted_teleop_cancel_bt_node
      - nav2_drive_on_heading_cancel_bt_node

# ==============================================================================
# 3. Controller Server (Regulated Pure Pursuit Planner - Mobile Robot Standard)
# ==============================================================================
controller_server:
  ros__parameters:
    use_sim_time: True
    controller_frequency: 20.0
    min_x_velocity_threshold: 0.001
    min_y_velocity_threshold: 0.5
    min_theta_velocity_threshold: 0.001
    failure_tolerance: 0.5
    transform_tolerance: 3.0
    progress_checker_plugin: "progress_checker"
    goal_checker_plugins: ["general_goal_checker"]
    current_goal_checker: "general_goal_checker"
    controller_plugins: ["FollowPath"]

    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.10
      movement_time_allowance: 15.0

    general_goal_checker:
      stateful: True
      plugin: "nav2_controller::SimpleGoalChecker"
      xy_goal_tolerance: 0.20
      yaw_goal_tolerance: 0.40
      transform_tolerance: 3.0

    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: 0.35
      lookahead_dist: 0.50
      min_lookahead_dist: 0.35
      max_lookahead_dist: 0.90
      lookahead_time: 1.5
      rotate_to_heading_angular_vel: 1.0
      transform_tolerance: 3.0
      use_velocity_scaled_lookahead_dist: true
      min_approach_linear_velocity: 0.05
      approach_velocity_scaling_dist: 0.6
      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 0.6
      use_regulated_linear_velocity_scaling: true
      use_cost_regulated_linear_velocity_scaling: true
      regulated_linear_scaling_min_radius: 0.9
      regulated_linear_scaling_min_speed: 0.10
      use_fixed_curvature_lookahead: false
      curvature_lookahead_dist: 0.8
      use_rotate_to_heading: true
      rotate_to_heading_min_angle: 0.785
      max_angular_accel: 2.5
      max_robot_pose_search_dist: 10.0
      interpolate_curvature_after_goal: false
      cost_scaling_dist: 0.45
      cost_scaling_gain: 1.0
      inflation_cost_scaling_factor: 2.5
      prune_plan: true
      pruning_distance: 0.5

# ==============================================================================
# 4. Planner Server (Global Smac / NavFn Planner)
# ==============================================================================
planner_server:
  ros__parameters:
    expected_planner_frequency: 1.0
    use_sim_time: True
    transform_tolerance: 3.0
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      tolerance: 0.5
      use_astar: true
      allow_unknown: false

# ==============================================================================
# 5. Local Costmap Configuration (Expanded 5x5m with Navigable Inflation)
# ==============================================================================
local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 10.0       # 10.0 Hz obstacle layer computation
      publish_frequency: 5.0       # 5.0 Hz RViz visualizer streaming
      global_frame: odom
      robot_base_frame: base_footprint
      use_sim_time: True
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      robot_radius: 0.22
      track_unknown_space: false
      transform_tolerance: 3.0
      plugins: ["obstacle_layer", "door_barrier_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.5
          raytrace_min_range: 0.0
          obstacle_max_range: 3.0
          obstacle_min_range: 0.0
          observation_persistence: 0.0
          inf_is_valid: true
      door_barrier_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: closed_doors keepout_zones
        closed_doors:
          topic: /closed_doors_cloud
          max_obstacle_height: 2.0
          clearing: False
          marking: True
          data_type: "PointCloud2"
          obstacle_max_range: 20.0
          obstacle_min_range: 0.0
          observation_persistence: 0.0
        keepout_zones:
          topic: /zone_obstacles_cloud
          max_obstacle_height: 2.0
          clearing: False
          marking: True
          data_type: "PointCloud2"
          obstacle_max_range: 20.0
          obstacle_min_range: 0.0
          observation_persistence: 0.0
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.50
      always_send_full_costmap: True

# ==============================================================================
# 6. Global Costmap Configuration
# ==============================================================================
global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 2.0
      publish_frequency: 2.0
      global_frame: map
      robot_base_frame: base_footprint
      use_sim_time: True
      robot_radius: 0.22
      resolution: 0.05
      track_unknown_space: true
      transform_tolerance: 3.0
      transform_timeout: 3.0
      plugins: ["static_layer", "obstacle_layer", "door_barrier_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_topic: /map
        map_subscribe_transient_local: True
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          max_obstacle_height: 2.0
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 3.5
          raytrace_min_range: 0.0
          obstacle_max_range: 3.0
          obstacle_min_range: 0.0
          inf_is_valid: true
      door_barrier_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: closed_doors keepout_zones
        closed_doors:
          topic: /closed_doors_cloud
          max_obstacle_height: 2.0
          clearing: False
          marking: True
          data_type: "PointCloud2"
          obstacle_max_range: 20.0
          obstacle_min_range: 0.0
          observation_persistence: 0.0
        keepout_zones:
          topic: /zone_obstacles_cloud
          max_obstacle_height: 2.0
          clearing: False
          marking: True
          data_type: "PointCloud2"
          obstacle_max_range: 20.0
          obstacle_min_range: 0.0
          observation_persistence: 0.0
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.50
      always_send_full_costmap: True

# ==============================================================================
# 7. Behavior Server (Spin, BackUp, Wait Recoveries)
# ==============================================================================
behavior_server:
  ros__parameters:
    costmap_topic: local_costmap/costmap_raw
    footprint_topic: local_costmap/published_footprint
    cycle_frequency: 10.0
    behavior_plugins: ["spin", "backup", "wait"]
    spin:
      plugin: "nav2_behaviors/Spin"
    backup:
      plugin: "nav2_behaviors/BackUp"
    wait:
      plugin: "nav2_behaviors/Wait"
    global_frame: odom
    robot_base_frame: base_footprint
    transform_tolerance: 3.0
    use_sim_time: True
    simulate_ahead_time: 2.0
    max_rotational_vel: 0.8
    min_rotational_vel: 0.3
    rotational_acc_lim: 1.5

# ==============================================================================
# 8. Waypoint Follower Configuration
# ==============================================================================
waypoint_follower:
  ros__parameters:
    use_sim_time: True
    loop_rate: 1
    stop_on_failure: false
    waypoint_task_executor_plugin: "wait_at_waypoint"
    wait_at_waypoint:
      plugin: "nav2_waypoint_follower::WaitAtWaypoint"
      enabled: True
      waypoint_pause_duration: 200
```

3. **Verify / Seed `zones` Table in SQLite (`database/wormholes.db`):**
If you built `wormholes.db` in Step 3.1–3.2, `zones` and disabled seed polygons `hall_wet_floor` & `hall_caution_zone` already exist. Run this command to verify and ensure both seed rows exist:

```bash
python3 - <<'EOF'
import os, sqlite3
db = os.path.expanduser("~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db")
conn = sqlite3.connect(db)
sql = """
CREATE TABLE IF NOT EXISTS zones (
    name TEXT PRIMARY KEY,
    room_name TEXT NOT NULL,
    zone_type TEXT NOT NULL CHECK(zone_type IN ('NO_GO', 'SLOW_ZONE')),
    polygon_json TEXT NOT NULL,
    speed_limit REAL NOT NULL DEFAULT 0.18,
    enabled INTEGER NOT NULL DEFAULT 1,
    FOREIGN KEY (room_name) REFERENCES rooms(name)
);
INSERT OR IGNORE INTO zones (name, room_name, zone_type, polygon_json, speed_limit, enabled)
  VALUES ('hall_wet_floor', 'hall', 'NO_GO', '[[1.2, -2.8], [2.8, -2.8], [2.8, -1.6], [1.2, -1.6]]', 0.0, 0);
INSERT OR IGNORE INTO zones (name, room_name, zone_type, polygon_json, speed_limit, enabled)
  VALUES ('hall_caution_zone', 'hall', 'SLOW_ZONE', '[[-2.8, -2.5], [0.8, -2.5], [0.8, -0.8], [-2.8, -0.8]]', 0.18, 0);
"""
conn.executescript(sql)
conn.commit()
print("Zones in DB:", conn.execute("SELECT name, room_name, zone_type, speed_limit, enabled FROM zones").fetchall())
conn.close()
EOF
```

### Step 8.2: Update `CMakeLists.txt` with `src/zone_manager.cpp`, Build & Verify `/set_zone`

**Replace** `~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt` *(adding `src/zone_manager.cpp` inside `add_executable(multi_map_navigator ...)`)*:

```bash
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt
```

Paste and save:

```cmake
# ==============================================================================
# Milestone 8 — mobile_robot_multimap CMake Build Configuration
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# Builds wormhole_db_lib, multi_map_navigator (+ DoorManager, ZoneManager),
# multi_map_client, wormhole_recorder, Python modules, launch & assets.
# ==============================================================================

cmake_minimum_required(VERSION 3.8)
project(mobile_robot_multimap)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)
find_package(nav2_msgs REQUIRED)
find_package(mobile_robot_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(SQLite3 REQUIRED)

include_directories(include)

add_library(wormhole_db_lib
  src/wormhole_db.cpp
)
target_link_libraries(wormhole_db_lib
  SQLite::SQLite3
)

add_executable(multi_map_navigator
  src/multi_map_navigator.cpp
  src/door_manager.cpp
  src/zone_manager.cpp
)
ament_target_dependencies(multi_map_navigator
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  interactive_markers
  nav2_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(multi_map_navigator
  wormhole_db_lib
)
target_compile_definitions(multi_map_navigator PRIVATE
  HAS_DOOR_MANAGER=1
  HAS_ZONE_MANAGER=1
)


add_executable(multi_map_client
  src/multi_map_client.cpp
)
ament_target_dependencies(multi_map_client
  rclcpp
  rclcpp_action
  geometry_msgs
  mobile_robot_msgs
)

add_executable(wormhole_recorder
  src/wormhole_recorder.cpp
)
ament_target_dependencies(wormhole_recorder
  ament_index_cpp
  rclcpp
  geometry_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(wormhole_recorder
  wormhole_db_lib
  SQLite::SQLite3
)

install(TARGETS
  wormhole_db_lib
  multi_map_navigator
  multi_map_client
  wormhole_recorder
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY database launch config rviz maps worlds models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/multi_map_navigator.py
  scripts/send_multimap_goal.py
  scripts/wormhole_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
```

Rebuild and check Python syntax:
```bash
cd ~/ros2_multimap_navigation_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mobile_robot_msgs mobile_robot_multimap --symlink-install --parallel-workers 2
source install/setup.bash
```
```bash
python3 -m py_compile ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/zone_manager.py && echo "Milestone 8 ZoneManager Python syntax OK"
```

**Quick Standalone Check (Confirm `/set_zone` Service Before Full Sim):**
```bash
# Terminal 1:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_navigator --ros-args \
  -p database_path:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db \
  -p maps_directory:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/maps
```
```bash
# Terminal 2: Verify /set_zone service and toggle hall_wet_floor
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service list -t | grep set_zone
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_zone mobile_robot_msgs/srv/SetZone "{name: hall_wet_floor, enabled: true}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_zone mobile_robot_msgs/srv/SetZone "{name: hall_wet_floor, enabled: false}"
```
*(Press `Ctrl+C` in Terminal 1 before running Step 8.3 full simulation bringup.)*

### Step 8.3: Terminal 1 — Launch Simulator Bringup First

```bash
# Option A — Gazebo Classic + C++:
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=classic use_cpp:=true
```
```bash
# Option B — Ignition Gazebo Fortress + Python (or use_cpp:=true):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_py:=true
```
```bash
# Option C — Modern Gazebo (Gz Sim) + C++ (or use_py:=true):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_cpp:=true
```

### ⚡ MILESTONE 8 VERIFICATION — `NO_GO` Keep-Out Clouds & Live `SLOW_ZONE` Speed Throttling

#### 1. Inspect Existing Semantic Zones (`zones` Table) — C++ & Python
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder list
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py list
```

#### 2. Enable Seeded `NO_GO` Zone (`hall_wet_floor`) Live via `/set_zone` & Check Nav2 Costmap Cloud
*(Watch the red keep-out polygon appear in `hall` in RViz and watch Nav2 route around `(1.2..2.8, -2.8..-1.6)`!)*
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_zone mobile_robot_msgs/srv/SetZone "{name: 'hall_wet_floor', room_name: 'hall', zone_type: 'NO_GO', vertices: [], speed_limit: 0.0, enabled: true, remove: false}"
```
```bash
# Confirm /zone_obstacles_cloud is publishing obstacle cells into Nav2 costmaps:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /zone_obstacles_cloud
```
```bash
# Disable hall_wet_floor again when finished testing:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_zone mobile_robot_msgs/srv/SetZone "{name: 'hall_wet_floor', room_name: 'hall', zone_type: 'NO_GO', vertices: [], speed_limit: 0.0, enabled: false, remove: false}"
```

#### 3. Test Automatic `SLOW_ZONE` Speed Throttling (`0.35 m/s -> 0.18 m/s -> 0.35 m/s`)
```bash
# Create & enable an active SLOW_ZONE covering hall floor (triggers wherever robot is in hall):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_zone mobile_robot_msgs/srv/SetZone "{name: 'origin_caution', room_name: 'hall', zone_type: 'SLOW_ZONE', vertices: [{x: -5.5, y: -3.5, z: 0.0}, {x: 5.5, y: -3.5, z: 0.0}, {x: 5.5, y: 3.5, z: 0.0}, {x: -5.5, y: 3.5, z: 0.0}], speed_limit: 0.18, enabled: true, remove: false}"
```
```bash
# Verify Nav2 controller speed automatically throttled down to 0.18 m/s:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param get /controller_server FollowPath.desired_linear_vel
```
```bash
# Drive to dining_room (exits zone) OR remove origin_caution, then verify speed restores to 0.35 m/s:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_zone mobile_robot_msgs/srv/SetZone "{name: 'origin_caution', room_name: 'hall', zone_type: 'SLOW_ZONE', vertices: [], speed_limit: 0.18, enabled: false, remove: true}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param get /controller_server FollowPath.desired_linear_vel
```

#### 4. Click-to-Draw Zones in RViz2 (`add-zone --click`) & CLI Zone Management (`C++` & `Python`)
> Click anywhere in RViz2 with **Publish Point** — passing `auto` (or even another room name with `--click`) automatically detects which room you clicked in, so you **never** need to type coordinates manually!
```bash
# Click 4 corners in ANY room in RViz using 'Publish Point' — auto-detects room (C++):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder add-zone spill_area auto NO_GO --click --points 4
```
```bash
# Click 4 corners in RViz using 'Publish Point' for a SLOW_ZONE — auto-detects room (Python):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py add-zone rug_slow auto SLOW_ZONE --click --points 4 --speed 0.16
```
```bash
# Add a NO_GO zone (C++):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder add-zone kitchen_spill kitchen NO_GO --poly 7.2 -1.2 9.0 -1.2 9.0 0.4 7.2 0.4
```
```bash
# Add a NO_GO zone (Python):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py add-zone kitchen_spill kitchen NO_GO --poly 7.2 -1.2 9.0 -1.2 9.0 0.4 7.2 0.4
```
```bash
# Enable / disable a zone (C++):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder set-zone kitchen_spill disabled
```
```bash
# Enable / disable a zone (Python):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py set-zone kitchen_spill enabled
```
```bash
# Remove a zone (C++):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder remove-zone kitchen_spill
```
```bash
# Remove a zone (Python):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap wormhole_recorder.py remove-zone kitchen_spill
```

---

## <a id="milestone-9-dynamic-battery-watchdog-hppcpppy-apriltag-precision-docking---force--swap_battery"></a>Milestone 9: Dynamic Battery Watchdog (`.hpp`/`.cpp`/`.py`), AprilTag Precision Docking, `--force` & `/swap_battery`

* **Package**: `mobile_robot_multimap`
* **Features**: Runtime battery discharge simulator (`battery_dock_manager` C++ & Python), automatic low-battery return to `charging_dock` + mission resume after fast recharge, `--force` override + `/swap_battery`, `/set_robot_mode`, and Stage-1 Nav2 + Stage-2 AprilTag `36h11` (with TF2/LiDAR fallback) precision docking.

```mermaid
flowchart TD
    BatteryMon["Battery Watchdog (/battery_state)"] --> CheckBat{"Low Battery <= Threshold?"}
    CheckBat -->|"No or --force"| Mission["Continue Multi-Room Mission"]
    CheckBat -->|"Yes"| DockStage1["Stage 1: Route to charging_dock (4.70, -1.20)"]
    DockStage1 --> DockStage2["Stage 2: AprilTag 36h11 / TF2+LiDAR Alignment -> Recharge -> Auto-Resume"]
```

### Step 9.0a: Create Navigator `BatteryGuard` Header (`include/mobile_robot_multimap/battery_guard.hpp`)

Milestone 9 consists of **two modular halves**:
1. **`BatteryGuard` (`battery_guard.hpp` / `battery_guard.cpp` / `battery_guard.py`)**: Attached inside `multi_map_navigator` for pre-trip round-trip drain checks, low-battery dock detour + resume, Stage-2 `/precision_dock` waiting, `--force`, and `/swap_battery` pause/resume.
2. **`BatteryDockManager` (`battery_dock_manager.hpp` / `battery_dock_manager.cpp` / `battery_dock_manager.py`, Steps 9.1a–9.2)**: Standalone battery discharge/charge simulator node + AprilTag `36h11` precision docking controller.

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/battery_guard.hpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/battery_guard.hpp
```

Paste and save:

```cpp
/*
 * ================================================================================
 * Milestone 9 — C++ BatteryGuard Header
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Navigator-side pre-trip round-trip drain estimator, low-battery dock
 * detour, Stage-2 /precision_dock wait, --force override, and /swap_battery.
 * ================================================================================
 */

#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "mobile_robot_msgs/msg/robot_status.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "mobile_robot_multimap/navigator_types.hpp"

namespace mobile_robot_multimap
{

struct BatteryConfig
{
  double full_runtime_minutes{7.0};
  double charge_time_seconds{30.0};
  double low_battery_threshold{15.0};
  double dock_resume_threshold{95.0};
  double safety_margin_pct{5.0};
  double robot_nominal_speed{0.35};
  bool force_goal{false};
  bool auto_resume_after_charge{true};
};

/**
 * @brief Navigator-side dynamic battery watchdog,
 *        pre-trip round-trip drain calculation, charging dock detour,
 *        Stage-2 /precision_dock alignment wait, --force override & /swap_battery resume.
 */
class BatteryGuard
{
public:
  BatteryGuard(const NavigatorContext & ctx, const BatteryConfig & cfg);

  float currentBatteryPct() const;
  bool isDepleted() const;
  bool isLowBatteryDetourActive() const;
  bool defaultForceGoal() const { return cfg_.force_goal; }
  bool shouldAutoResumeAfterCharge() const { return cfg_.auto_resume_after_charge; }
  void setNominalSpeed(double speed) { cfg_.robot_nominal_speed = speed; }
  void updateParams(const std::vector<rclcpp::Parameter> & params);

  void publishForceOverride(bool enabled);
  void publishDockApproach(bool enabled);

  bool waitForBatterySwapIfDepleted(
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled);

  bool detourAndCharge(
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    std::string & error_msg);

  bool routeAndAlignToDock(
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    std::string & error_msg);

  bool executeNavigationTask(
    const std::string & resolved_map,
    const geometry_msgs::msg::PoseStamped & resolved_pose,
    const std::string & target_label,
    bool skip_battery_check,
    bool force_goal,
    const NavStatusCb & status_cb,
    const NavCancelCheck & is_canceled,
    bool & was_canceled,
    std::string & error_msg);

private:
  void onBatteryState(const sensor_msgs::msg::BatteryState::SharedPtr msg);

  NavigatorContext ctx_;
  BatteryConfig cfg_;

  mutable std::mutex battery_mtx_;
  bool have_battery_msg_{false};
  float battery_pct_{100.0f};
  uint8_t battery_supply_status_{0};
  std::string robot_mode_{"IDLE"};
  bool robot_charging_{false};
  bool active_force_goal_{false};
  bool active_skip_battery_{false};

  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<mobile_robot_msgs::msg::RobotStatus>::SharedPtr robot_status_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr force_override_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr dock_approach_pub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr precision_dock_client_;
};

}  // namespace mobile_robot_multimap
```

### Step 9.0b: Create Navigator `BatteryGuard` Implementation (`src/battery_guard.cpp`)

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/battery_guard.cpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/battery_guard.cpp
```

Paste and save:

```cpp
/*
 * ================================================================================
 * Milestone 9 — C++ BatteryGuard Implementation
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Evaluates round-trip battery margins against SQLite route distances,
 * handles charging_dock detour/resume, and awaits /swap_battery at 0%.
 * ================================================================================
 */

#include "mobile_robot_multimap/battery_guard.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <optional>
#include <thread>

namespace mobile_robot_multimap
{

using namespace std::chrono_literals;

BatteryGuard::BatteryGuard(const NavigatorContext & ctx, const BatteryConfig & cfg)
: ctx_(ctx), cfg_(cfg)
{
  precision_dock_client_ = ctx_.node->create_client<std_srvs::srv::Trigger>("/precision_dock");
  battery_sub_ = ctx_.node->create_subscription<sensor_msgs::msg::BatteryState>(
    "/battery_state", 10,
    std::bind(&BatteryGuard::onBatteryState, this, std::placeholders::_1));
  robot_status_sub_ = ctx_.node->create_subscription<mobile_robot_msgs::msg::RobotStatus>(
    "/robot_status", 10,
    [this](const mobile_robot_msgs::msg::RobotStatus::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(battery_mtx_);
      robot_mode_ = msg->mode;
      robot_charging_ = msg->charging;
    });
  force_override_pub_ = ctx_.node->create_publisher<std_msgs::msg::Bool>("/force_battery_override", 10);
  dock_approach_pub_ = ctx_.node->create_publisher<std_msgs::msg::Bool>("/dock_approach_active", 10);
}

void BatteryGuard::onBatteryState(const sensor_msgs::msg::BatteryState::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(battery_mtx_);
  have_battery_msg_ = true;
  battery_pct_ = msg->percentage;
  battery_supply_status_ = msg->power_supply_status;
}

float BatteryGuard::currentBatteryPct() const
{
  std::lock_guard<std::mutex> lk(battery_mtx_);
  return battery_pct_;
}

bool BatteryGuard::isDepleted() const
{
  std::lock_guard<std::mutex> lk(battery_mtx_);
  return have_battery_msg_ && battery_pct_ <= 0.5f;
}

bool BatteryGuard::isLowBatteryDetourActive() const
{
  std::lock_guard<std::mutex> lk(battery_mtx_);
  return !active_force_goal_ && !active_skip_battery_ && have_battery_msg_ &&
         battery_pct_ <= static_cast<float>(cfg_.low_battery_threshold);
}

void BatteryGuard::updateParams(const std::vector<rclcpp::Parameter> & params)
{
  for (const auto & p : params) {
    if (p.get_name() == "full_runtime_minutes" && p.as_double() > 0.0) {
      cfg_.full_runtime_minutes = p.as_double();
    } else if (p.get_name() == "charge_time_seconds" && p.as_double() > 0.0) {
      cfg_.charge_time_seconds = p.as_double();
    } else if (p.get_name() == "low_battery_threshold") {
      cfg_.low_battery_threshold = p.as_double();
    } else if (p.get_name() == "dock_resume_threshold") {
      cfg_.dock_resume_threshold = p.as_double();
    } else if (p.get_name() == "safety_margin_pct") {
      cfg_.safety_margin_pct = p.as_double();
    } else if (p.get_name() == "force_goal") {
      cfg_.force_goal = p.as_bool();
    } else if (p.get_name() == "robot_nominal_speed" && p.as_double() > 0.0) {
      cfg_.robot_nominal_speed = p.as_double();
    } else if (p.get_name() == "auto_resume_after_charge") {
      cfg_.auto_resume_after_charge = p.as_bool();
    }
  }
}

void BatteryGuard::publishForceOverride(bool enabled)
{
  std_msgs::msg::Bool msg;
  msg.data = enabled;
  force_override_pub_->publish(msg);
}

void BatteryGuard::publishDockApproach(bool enabled)
{
  std_msgs::msg::Bool msg;
  msg.data = enabled;
  dock_approach_pub_->publish(msg);
}

bool BatteryGuard::waitForBatterySwapIfDepleted(
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled)
{
  if (!isDepleted()) {
    return true;
  }
  const std::string cur_map = ctx_.get_current_map();
  RCLCPP_ERROR(ctx_.node->get_logger(),
    "[BATTERY DEPLETED] 0%% battery reached! Robot immobilized in '%s'. Call /swap_battery to restore 100%% and resume!",
    cur_map.c_str());
  while (rclcpp::ok() && currentBatteryPct() < 95.0f) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    if (status_cb) {
      status_cb("BATTERY DEPLETED (0%) -> Call /swap_battery to resume!", 0.0f, currentBatteryPct());
    }
    std::this_thread::sleep_for(500ms);
  }
  RCLCPP_INFO(ctx_.node->get_logger(),
    "[BATTERY SWAP RESUME] Fresh pack active (%.0f%%)! Resuming mission...",
    currentBatteryPct());
  return true;
}

bool BatteryGuard::detourAndCharge(
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
  const float bat = currentBatteryPct();
  RCLCPP_WARN(ctx_.node->get_logger(),
    "[WAIT-AT-DOOR] Low battery %.1f%% while waiting -> detouring to charging_dock!", bat);
  const bool prev_skip = active_skip_battery_;
  active_skip_battery_ = true;
  const bool ok = routeAndAlignToDock(status_cb, is_canceled, was_canceled, error_msg);
  active_skip_battery_ = prev_skip;
  if (!ok) {
    return false;
  }
  while (rclcpp::ok() && currentBatteryPct() < static_cast<float>(cfg_.dock_resume_threshold)) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    if (status_cb) {
      status_cb(
        "Docked & Charging (" + std::to_string(static_cast<int>(currentBatteryPct())) +
        "% -> " + std::to_string(static_cast<int>(cfg_.dock_resume_threshold)) + "%)",
        0.0f, currentBatteryPct());
    }
    std::this_thread::sleep_for(500ms);
  }
  return true;
}

bool BatteryGuard::routeAndAlignToDock(
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
  was_canceled = false;
  std::optional<LocationInfo> dock_loc;
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    dock_loc = ctx_.db->getLocation("charging_dock");
  }
  if (!dock_loc.has_value()) {
    error_msg = "Location 'charging_dock' not found in database.";
    return false;
  }

  const double stage_x = dock_loc->x - 0.55 * std::cos(dock_loc->yaw);
  const double stage_y = dock_loc->y - 0.55 * std::sin(dock_loc->yaw);
  const auto stage_pose = ctx_.make_pose_stamped(stage_x, stage_y, dock_loc->yaw, ctx_.node->now());

  if (status_cb) {
    status_cb("Stage-1 Homing to charging_dock AprilTag Staging Pose", 0.0f, currentBatteryPct());
  }
  RCLCPP_INFO(ctx_.node->get_logger(),
    "[DOCK STAGE 1] Navigating physically to AprilTag staging pose (%.2f, %.2f) facing charging_dock...",
    stage_x, stage_y);

  if (!ctx_.route_and_navigate(dock_loc->room_name, stage_pose, status_cb, is_canceled, was_canceled, error_msg)) {
    return false;
  }

  for (int i = 0; i < 7; ++i) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    std::this_thread::sleep_for(100ms);
  }

  if (!precision_dock_client_->wait_for_service(2s)) {
    RCLCPP_WARN(ctx_.node->get_logger(),
      "[DOCK STAGE 2] /precision_dock service unavailable; dock seated at staging.");
    return true;
  }

  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto fut = precision_dock_client_->async_send_request(req);
  while (rclcpp::ok()) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    if (fut.wait_for(50ms) == std::future_status::ready) {
      break;
    }
  }
  if (!rclcpp::ok() || !fut.get()->success) {
    RCLCPP_WARN(ctx_.node->get_logger(), "[DOCK STAGE 2] /precision_dock call did not engage.");
    return true;
  }

  RCLCPP_INFO(ctx_.node->get_logger(),
    "[DOCK STAGE 2] Engaging AprilTag 36h11 visual servo onto charging_dock contacts...");
  const auto start_t = std::chrono::steady_clock::now();
  bool saw_aligning = false;
  while (rclcpp::ok()) {
    if (is_canceled && is_canceled()) {
      was_canceled = true;
      return false;
    }
    std::string mode_snap;
    bool chg_snap = false;
    {
      std::lock_guard<std::mutex> lk(battery_mtx_);
      mode_snap = robot_mode_;
      chg_snap = robot_charging_;
    }
    if (mode_snap == "PRECISION_ALIGN") {
      saw_aligning = true;
    }
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_t).count();
    if ((saw_aligning && mode_snap != "PRECISION_ALIGN") ||
      (chg_snap && elapsed > 1.5 && mode_snap != "PRECISION_ALIGN") ||
      elapsed > 25.5)
    {
      break;
    }
    if (status_cb) {
      status_cb("Stage-2 AprilTag Visual Servo Docking...", 0.0f, currentBatteryPct());
    }
    std::this_thread::sleep_for(150ms);
  }
  return true;
}

bool BatteryGuard::executeNavigationTask(
  const std::string & resolved_map,
  const geometry_msgs::msg::PoseStamped & resolved_pose,
  const std::string & target_label,
  bool skip_battery_check,
  bool force_goal,
  const NavStatusCb & status_cb,
  const NavCancelCheck & is_canceled,
  bool & was_canceled,
  std::string & error_msg)
{
  was_canceled = false;
  struct ForceGuard
  {
    BatteryGuard * self;
    bool active;
    bool prev_force;
    bool prev_skip;
    ~ForceGuard()
    {
      self->active_force_goal_ = prev_force;
      self->active_skip_battery_ = prev_skip;
      if (active) {
        self->publishForceOverride(false);
      }
    }
  } fguard{this, force_goal, active_force_goal_, active_skip_battery_};

  active_force_goal_ = force_goal;
  active_skip_battery_ = skip_battery_check;
  if (force_goal) {
    publishForceOverride(true);
  }

  if (!waitForBatterySwapIfDepleted(status_cb, is_canceled, was_canceled)) {
    return false;
  }

  bool have_bat = false;
  {
    std::lock_guard<std::mutex> lk(battery_mtx_);
    have_bat = have_battery_msg_;
  }
  if (!skip_battery_check && have_bat) {
    std::optional<LocationInfo> dock_loc;
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    ctx_.get_robot_pose(rx, ry, ryaw);
    const std::string cur_map = ctx_.get_current_map();

    double d_to_goal = 0.0;
    double d_to_dock = 0.0;
    {
      std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
      dock_loc = ctx_.db->getLocation("charging_dock");
      d_to_goal = ctx_.db->findShortestPath(
        cur_map, resolved_map,
        rx, ry, resolved_pose.pose.position.x, resolved_pose.pose.position.y).second;
      if (dock_loc.has_value()) {
        d_to_dock = ctx_.db->findShortestPath(
          resolved_map, dock_loc->room_name,
          resolved_pose.pose.position.x, resolved_pose.pose.position.y,
          dock_loc->x, dock_loc->y).second;
      }
    }

    if (std::isfinite(d_to_goal)) {
      const double return_dist = std::isfinite(d_to_dock) ? d_to_dock : 0.0;
      const double total_dist = d_to_goal + return_dist;
      const double drain_per_sec = 100.0 / (std::max(0.1, cfg_.full_runtime_minutes) * 60.0);
      const double est_time_sec = total_dist / std::max(0.05, cfg_.robot_nominal_speed);
      const double trip_only_pct = est_time_sec * drain_per_sec;
      const float bat = currentBatteryPct();
      const double projected_after = static_cast<double>(bat) - trip_only_pct;

      if (bat <= static_cast<float>(cfg_.low_battery_threshold) ||
        projected_after < cfg_.low_battery_threshold ||
        projected_after < cfg_.safety_margin_pct)
      {
        if (force_goal) {
          RCLCPP_WARN(ctx_.node->get_logger(),
            "[FORCE GOAL] Battery %.1f%% low for '%s' (round-trip ~%.1f%%). Overriding detour and driving directly!",
            bat, target_label.c_str(), trip_only_pct);
          if (status_cb) {
            status_cb(
              "FORCE GOAL: Driving on low battery (will stop at 0% for /swap_battery)", 0.0f, bat);
          }
        } else {
          RCLCPP_WARN(ctx_.node->get_logger(),
            "[BATTERY WARNING] Battery %.1f%% insufficient for '%s': outbound %.1fm + return %.1fm (%.1fm round-trip) "
            "drains ~%.1f%% (would drop to %.1f%%, below %.1f%% reserve). Routing to charging_dock (or call /swap_battery / --force)!",
            bat, target_label.c_str(), d_to_goal, return_dist, total_dist,
            trip_only_pct, projected_after, cfg_.low_battery_threshold);

          if (dock_loc.has_value()) {
            if (status_cb) {
              status_cb("LOW BATTERY WARNING -> Detouring to charging_dock", 0.0f, bat);
            }
            if (!routeAndAlignToDock(status_cb, is_canceled, was_canceled, error_msg)) {
              if (!was_canceled) {
                error_msg = "Failed detouring to charging_dock: " + error_msg;
              }
              return false;
            }

            while (rclcpp::ok() && currentBatteryPct() < static_cast<float>(cfg_.dock_resume_threshold)) {
              if (is_canceled && is_canceled()) {
                was_canceled = true;
                return false;
              }
              if (status_cb) {
                status_cb(
                  "Docked & Charging (" + std::to_string(static_cast<int>(currentBatteryPct())) +
                  "% -> " + std::to_string(static_cast<int>(cfg_.dock_resume_threshold)) + "%)",
                  0.0f, currentBatteryPct());
              }
              std::this_thread::sleep_for(500ms);
            }

            if (!cfg_.auto_resume_after_charge) {
              return true;
            }
            RCLCPP_INFO(ctx_.node->get_logger(),
              "[BATTERY] Charged to %.1f%%! Resuming mission to '%s'.",
              currentBatteryPct(), target_label.c_str());
          }
        }
      }
    }
  }

  if (skip_battery_check) {
    return routeAndAlignToDock(status_cb, is_canceled, was_canceled, error_msg);
  }
  return ctx_.route_and_navigate(
    resolved_map, resolved_pose, status_cb, is_canceled, was_canceled, error_msg);
}

}  // namespace mobile_robot_multimap
```

### Step 9.0c: Create Python `BatteryGuard` Module (`mobile_robot_multimap/battery_guard.py`)

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/battery_guard.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/battery_guard.py
```

Paste and save:

```python
"""
================================================================================
Milestone 9 — Python BatteryGuard Module
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Navigator-side round-trip battery check, charging_dock detour & recharge
wait, Stage-2 /precision_dock coordination, --force, and /swap_battery.
================================================================================
"""

import math
import threading
import time
from typing import Tuple

import rclpy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from mobile_robot_msgs.msg import RobotStatus


class BatteryGuard:
    """Handles battery monitoring, round-trip energy checks, dock detour/alignment, and --force/swap."""

    def __init__(self, host):
        self.host = host
        self._battery_lock = threading.Lock()
        self.have_battery_msg = False
        self.battery_pct = 100.0
        self.robot_mode = "IDLE"
        self.robot_charging = False
        self.active_force_goal = False
        self.active_skip_battery = False

        self.precision_dock_client = host.create_client(
            Trigger, "/precision_dock", callback_group=host.cb_group
        )
        host.create_subscription(
            BatteryState, "/battery_state", self._on_battery_state, 10, callback_group=host.cb_group
        )
        host.create_subscription(
            RobotStatus, "/robot_status", self._on_robot_status, 10, callback_group=host.cb_group
        )
        self.force_override_pub = host.create_publisher(Bool, "/force_battery_override", 10)
        self.dock_approach_pub = host.create_publisher(Bool, "/dock_approach_active", 10)

    def _on_battery_state(self, msg: BatteryState) -> None:
        with self._battery_lock:
            self.have_battery_msg = True
            self.battery_pct = float(msg.percentage)

    def _on_robot_status(self, msg: RobotStatus) -> None:
        with self._battery_lock:
            self.robot_mode = msg.mode
            self.robot_charging = bool(msg.charging)

    def current_battery_pct(self) -> float:
        with self._battery_lock:
            return self.battery_pct

    def is_depleted(self) -> bool:
        with self._battery_lock:
            return self.have_battery_msg and self.battery_pct <= 0.5

    def is_low_battery_detour_active(self) -> bool:
        with self._battery_lock:
            return (
                not self.active_force_goal
                and not self.active_skip_battery
                and self.have_battery_msg
                and self.battery_pct <= self.host.low_battery_threshold
            )

    def publish_force_override(self, enabled: bool) -> None:
        self.force_override_pub.publish(Bool(data=bool(enabled)))

    def publish_dock_approach(self, enabled: bool) -> None:
        self.dock_approach_pub.publish(Bool(data=bool(enabled)))

    def wait_for_battery_swap_if_depleted(self, status_cb, is_canceled, phase_label: str) -> str:
        if not self.is_depleted():
            return "resumed"
        self.host.get_logger().error(
            f"[BATTERY DEPLETED] 0% battery reached during {phase_label}! "
            f"Robot immobilized in '{self.host.current_map}'. Call /swap_battery to resume!"
        )
        while rclpy.ok() and self.current_battery_pct() < 95.0:
            if is_canceled():
                return "canceled"
            if status_cb:
                status_cb(
                    "BATTERY DEPLETED (0%) -> Call /swap_battery to resume!",
                    0.0, self.current_battery_pct(),
                )
            time.sleep(0.5)
        self.host.get_logger().info(
            f"[BATTERY SWAP RESUME] Fresh pack active ({self.current_battery_pct():.0f}%)! Resuming {phase_label}..."
        )
        return "resumed"

    def detour_and_charge(self, status_cb, is_canceled) -> Tuple[bool, bool, str]:
        self.host.get_logger().warn(
            f"[WAIT-AT-DOOR] Low battery {self.current_battery_pct():.1f}% while waiting -> detouring to charging_dock!"
        )
        prev_skip = self.active_skip_battery
        self.active_skip_battery = True
        ok, canceled, err = self.route_and_align_to_dock(status_cb, is_canceled)
        self.active_skip_battery = prev_skip
        if not ok:
            return False, canceled, err
        while rclpy.ok() and self.current_battery_pct() < self.host.dock_resume_threshold:
            if is_canceled():
                return False, True, "Canceled while charging."
            if status_cb:
                status_cb(
                    f"Docked & Charging ({self.current_battery_pct():.0f}% -> {self.host.dock_resume_threshold:.0f}%)",
                    0.0, self.current_battery_pct(),
                )
            time.sleep(0.5)
        return True, False, ""

    def route_and_align_to_dock(self, status_cb, is_canceled) -> Tuple[bool, bool, str]:
        with self.host._db_lock:
            dock_loc = self.host.db.get_location("charging_dock")
        if not dock_loc:
            return False, False, "Location 'charging_dock' not found in database."

        stage_x = dock_loc.x - 0.55 * math.cos(dock_loc.yaw)
        stage_y = dock_loc.y - 0.55 * math.sin(dock_loc.yaw)
        stage_pose = self.host._make_pose_stamped(stage_x, stage_y, dock_loc.yaw)
        if status_cb:
            status_cb(
                "Stage-1 Homing to charging_dock AprilTag Staging Pose",
                0.0, self.current_battery_pct(),
            )
        self.host.get_logger().info(
            f"[DOCK STAGE 1] Navigating physically to AprilTag staging pose ({stage_x:.2f}, {stage_y:.2f})..."
        )
        ok, canceled, err = self.host._route_and_navigate(
            dock_loc.room_name, stage_pose, status_cb, is_canceled
        )
        if not ok:
            return False, canceled, err

        for _ in range(7):
            if is_canceled():
                return False, True, "Canceled"
            time.sleep(0.1)

        if not self.precision_dock_client.wait_for_service(timeout_sec=2.0):
            self.host.get_logger().warn("[DOCK STAGE 2] /precision_dock service unavailable; seated at staging.")
            return True, False, ""

        fut = self.precision_dock_client.call_async(Trigger.Request())
        while rclpy.ok() and not fut.done():
            if is_canceled():
                return False, True, "Canceled"
            time.sleep(0.05)
        res = fut.result() if fut.done() else None
        if not res or not res.success:
            self.host.get_logger().warn("[DOCK STAGE 2] /precision_dock did not engage.")
            return True, False, ""

        self.host.get_logger().info(
            "[DOCK STAGE 2] Engaging AprilTag 36h11 visual servo onto charging_dock contacts..."
        )
        t0 = time.monotonic()
        saw_align = False
        while rclpy.ok():
            if is_canceled():
                return False, True, "Canceled"
            with self._battery_lock:
                mode_snap = self.robot_mode
                chg_snap = self.robot_charging
            if mode_snap == "PRECISION_ALIGN":
                saw_align = True
            elapsed = time.monotonic() - t0
            if (
                (saw_align and mode_snap != "PRECISION_ALIGN")
                or (chg_snap and elapsed > 1.5 and mode_snap != "PRECISION_ALIGN")
                or elapsed > 25.5
            ):
                break
            if status_cb:
                status_cb("Stage-2 AprilTag Visual Servo Docking...", 0.0, self.current_battery_pct())
            time.sleep(0.15)
        return True, False, ""

    def execute_navigation_task(
        self,
        resolved_map: str,
        resolved_pose,
        target_label: str,
        skip_battery: bool,
        force_goal: bool,
        status_cb,
        is_canceled,
    ) -> Tuple[bool, bool, str]:
        prev_force = self.active_force_goal
        prev_skip = self.active_skip_battery
        self.active_force_goal = force_goal
        self.active_skip_battery = skip_battery
        try:
            if force_goal:
                self.publish_force_override(True)

            if self.is_depleted():
                wait_res = self.wait_for_battery_swap_if_depleted(status_cb, is_canceled, target_label)
                if wait_res == "canceled":
                    return False, True, "Canceled while waiting for battery swap."
                if wait_res != "resumed":
                    return False, False, "Failed waiting for battery swap."

            with self._battery_lock:
                have_bat = self.have_battery_msg

            if not skip_battery and have_bat:
                pose = self.host._get_robot_pose()
                rx, ry = (pose[0], pose[1]) if pose else (0.0, 0.0)
                with self.host._db_lock:
                    dock_loc = self.host.db.get_location("charging_dock")
                    _, d_goal = self.host.db.find_shortest_path(
                        self.host.current_map, resolved_map, rx, ry,
                        resolved_pose.pose.position.x, resolved_pose.pose.position.y,
                    )
                    d_dock = 0.0
                    if dock_loc:
                        _, d_dock = self.host.db.find_shortest_path(
                            resolved_map, dock_loc.room_name,
                            resolved_pose.pose.position.x, resolved_pose.pose.position.y,
                            dock_loc.x, dock_loc.y,
                        )

                if math.isfinite(d_goal):
                    return_dist = d_dock if math.isfinite(d_dock) else 0.0
                    total_dist = d_goal + return_dist
                    drain_per_sec = 100.0 / (max(0.1, self.host.full_runtime_minutes) * 60.0)
                    trip_only_pct = (total_dist / max(0.05, self.host.robot_nominal_speed)) * drain_per_sec
                    bat = self.current_battery_pct()
                    projected_after = float(bat) - trip_only_pct
                    if (
                        bat <= self.host.low_battery_threshold
                        or projected_after < self.host.low_battery_threshold
                        or projected_after < self.host.safety_margin_pct
                    ):
                        if force_goal:
                            self.host.get_logger().warn(
                                f"[BATTERY FORCE OVERRIDE] Battery {bat:.1f}% (projected {projected_after:.1f}%) "
                                f"for '{target_label}' ({total_dist:.1f}m), forcing navigation anyway!"
                            )
                        else:
                            self.host.get_logger().warn(
                                f"[BATTERY WARNING] Battery {bat:.1f}% insufficient for '{target_label}': "
                                f"outbound {d_goal:.1f}m + return {return_dist:.1f}m ({total_dist:.1f}m round-trip) "
                                f"drains ~{trip_only_pct:.1f}% (would drop to {projected_after:.1f}%, below {self.host.low_battery_threshold:.1f}% reserve). "
                                f"Routing to charging_dock (or call /swap_battery)!"
                            )
                            if dock_loc:
                                if status_cb:
                                    status_cb("LOW BATTERY WARNING -> Detouring to charging_dock", 0.0, bat)

                                ok, canceled, err = self.route_and_align_to_dock(status_cb, is_canceled)
                                if not ok:
                                    return False, canceled, err if canceled else f"Failed battery dock detour: {err}"

                                while rclpy.ok() and self.current_battery_pct() < self.host.dock_resume_threshold:
                                    if is_canceled():
                                        return False, True, "Canceled while charging."
                                    if status_cb:
                                        status_cb(
                                            f"Docked & Charging ({self.current_battery_pct():.0f}% -> {self.host.dock_resume_threshold:.0f}%)",
                                            0.0, self.current_battery_pct(),
                                        )
                                    time.sleep(0.5)

                                if not self.host.auto_resume_after_charge:
                                    return True, False, ""
                                self.host.get_logger().info(
                                    f"[BATTERY] Charged to {self.current_battery_pct():.1f}%! Resuming '{target_label}'."
                                )

            if skip_battery:
                return self.route_and_align_to_dock(status_cb, is_canceled)
            return self.host._route_and_navigate(resolved_map, resolved_pose, status_cb, is_canceled)
        finally:
            self.active_force_goal = prev_force
            self.active_skip_battery = prev_skip
            if force_goal:
                self.publish_force_override(False)
```

### Step 9.1a: Create C++ `BatteryDockManager` Header (`include/mobile_robot_multimap/battery_dock_manager.hpp`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/battery_dock_manager.hpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/battery_dock_manager.hpp
```

Paste and save:

```cpp
/*
 * =============================================================================
 * Workshop 4 C++ Battery Watchdog, Stage-2 AprilTag Precision Dock Header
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

#ifndef MOBILE_ROBOT_MULTIMAP__BATTERY_DOCK_MANAGER_HPP_
#define MOBILE_ROBOT_MULTIMAP__BATTERY_DOCK_MANAGER_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mobile_robot_msgs/action/multi_map_navigate.hpp"
#include "mobile_robot_msgs/msg/robot_status.hpp"
#include "mobile_robot_msgs/srv/set_battery.hpp"
#include "mobile_robot_msgs/srv/set_robot_mode.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "opencv2/aruco.hpp"
#include "opencv2/core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"

namespace mobile_robot_multimap
{

class BatteryDockManager : public rclcpp::Node
{
public:
  using MultiMapNavigate = mobile_robot_msgs::action::MultiMapNavigate;

  explicit BatteryDockManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  rcl_interfaces::msg::SetParametersResult onParamChange(
    const std::vector<rclcpp::Parameter> & params);
  void publishDockStaticTransform();
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void onCameraImage(const sensor_msgs::msg::Image::SharedPtr msg);
  void onTick();
  void onPrecisionServoTick();
  void publishZeroCmdVel();
  void publishBatteryMarker(double pct, bool charging, bool aligning, bool estop);
  void triggerAutoDock(const std::string & reason);

  double full_runtime_minutes_{7.0};
  double charge_time_seconds_{30.0};
  double low_battery_threshold_{15.0};
  double idle_drain_factor_{0.15};
  double battery_pct_{100.0};
  double dock_x_{5.25};
  double dock_y_{-1.20};
  double dock_yaw_{0.0};
  double dock_radius_{0.50};
  double precision_engage_radius_{0.68};
  double apriltag_size_{0.1406};
  int apriltag_id_{0};
  double robot_speed_{0.0};
  double front_scan_min_{10.0};
  bool apriltag_detected_{false};
  double apriltag_tx_{0.0};
  double apriltag_ty_{0.0};
  double apriltag_tz_{0.0};
  std::chrono::steady_clock::time_point last_apriltag_seen_{};
  bool have_camera_info_{false};
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;
  cv::Ptr<cv::aruco::Dictionary> apriltag_dict_;
  cv::Ptr<cv::aruco::DetectorParameters> apriltag_params_;
  std::string current_map_{"hall"};
  std::string current_mode_{"IDLE"};
  bool dock_dispatched_{false};
  bool dock_approach_active_{false};
  bool precision_aligning_{false};
  bool precision_backing_out_{false};
  bool emergency_stop_{false};
  bool force_override_{false};
  std::mutex mtx_;
  std::chrono::steady_clock::time_point last_tick_;
  std::chrono::steady_clock::time_point precision_start_;

  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<mobile_robot_msgs::msg::RobotStatus>::SharedPtr robot_status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr apriltag_det_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr apriltag_pose_pub_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr cam_img_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr force_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr dock_approach_sub_;

  rclcpp::Service<mobile_robot_msgs::srv::SetBattery>::SharedPtr set_battery_srv_;
  rclcpp::Service<mobile_robot_msgs::srv::SetRobotMode>::SharedPtr set_mode_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr dock_now_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr precision_dock_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr swap_battery_srv_;

  rclcpp_action::Client<MultiMapNavigate>::SharedPtr multimap_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr precision_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_pub_;
};

}  // namespace mobile_robot_multimap

#endif  // MOBILE_ROBOT_MULTIMAP__BATTERY_DOCK_MANAGER_HPP_
```

### Step 9.1b: Create C++ `BatteryDockManager` Implementation (`src/battery_dock_manager.cpp`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/battery_dock_manager.cpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/battery_dock_manager.cpp
```

Paste and save:

```cpp
/*
 * =============================================================================
 * Workshop 4 C++ Battery Watchdog & Stage-2 AprilTag Precision Dock Node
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

#include "mobile_robot_multimap/battery_dock_manager.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

#include "cv_bridge/cv_bridge.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "opencv2/calib3d.hpp"
#include "opencv2/imgproc.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"

using namespace std::chrono_literals;

namespace mobile_robot_multimap
{

namespace
{
double normalizeAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}
}  // namespace

BatteryDockManager::BatteryDockManager(const rclcpp::NodeOptions & options)
: Node("battery_dock_manager", options)
{
  full_runtime_minutes_ = this->declare_parameter<double>("full_runtime_minutes", 7.0);
  charge_time_seconds_ = this->declare_parameter<double>("charge_time_seconds", 30.0);
  low_battery_threshold_ = this->declare_parameter<double>("low_battery_threshold", 15.0);
  idle_drain_factor_ = this->declare_parameter<double>("idle_drain_factor", 0.15);
  battery_pct_ = this->declare_parameter<double>("battery_percentage", 100.0);
  dock_x_ = this->declare_parameter<double>("dock_x", 5.25);
  dock_y_ = this->declare_parameter<double>("dock_y", -1.20);
  dock_yaw_ = this->declare_parameter<double>("dock_yaw", 0.0);
  dock_radius_ = this->declare_parameter<double>("dock_radius", 0.50);
  precision_engage_radius_ = this->declare_parameter<double>("precision_engage_radius", 0.68);
  apriltag_size_ = this->declare_parameter<double>("apriltag_size", 0.1406);
  apriltag_id_ = this->declare_parameter<int>("apriltag_id", 0);

  camera_matrix_ = (cv::Mat_<double>(3, 3) <<
    529.0, 0.0, 320.0,
    0.0, 529.0, 240.0,
    0.0, 0.0, 1.0);
  dist_coeffs_ = cv::Mat::zeros(1, 5, CV_64F);
  apriltag_dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  apriltag_params_ = cv::aruco::DetectorParameters::create();
  apriltag_params_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;

  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&BatteryDockManager::onParamChange, this, std::placeholders::_1));

  battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("/battery_state", 10);
  status_pub_ = this->create_publisher<std_msgs::msg::String>("/battery_status_text", 10);
  robot_status_pub_ = this->create_publisher<mobile_robot_msgs::msg::RobotStatus>("/robot_status", 10);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/battery_marker", 10);
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  apriltag_det_pub_ = this->create_publisher<std_msgs::msg::Bool>("/apriltag_dock_detected", 10);
  apriltag_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/apriltag_dock_pose", 10);

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", 10,
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
      double spd = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y) +
        0.2 * std::abs(msg->twist.twist.angular.z);
      if (spd < 1e-4) {
        spd = 0.0;
      }
      std::lock_guard<std::mutex> lk(mtx_);
      robot_speed_ = spd;
    });
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", 10,
    std::bind(&BatteryDockManager::onScan, this, std::placeholders::_1));
  cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    "/camera/camera_info", 10,
    std::bind(&BatteryDockManager::onCameraInfo, this, std::placeholders::_1));
  cam_img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    "/camera/image_raw", rclcpp::SensorDataQoS(),
    std::bind(&BatteryDockManager::onCameraImage, this, std::placeholders::_1));
  map_sub_ = this->create_subscription<std_msgs::msg::String>(
    "/current_map", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(mtx_);
      current_map_ = msg->data;
    });
  force_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    "/force_battery_override", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(mtx_);
      force_override_ = msg->data;
      if (force_override_) {
        dock_approach_active_ = false;
        precision_aligning_ = false;
        precision_backing_out_ = false;
      }
    });
  dock_approach_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    "/dock_approach_active", 10,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(mtx_);
      dock_approach_active_ = msg->data;
    });

  set_battery_srv_ = this->create_service<mobile_robot_msgs::srv::SetBattery>(
    "/set_battery",
    [this](
      const std::shared_ptr<mobile_robot_msgs::srv::SetBattery::Request> req,
      std::shared_ptr<mobile_robot_msgs::srv::SetBattery::Response> res)
    {
      const double clamped = std::clamp(static_cast<double>(req->percentage), 0.0, 100.0);
      {
        std::lock_guard<std::mutex> lk(mtx_);
        battery_pct_ = clamped;
        if (clamped > low_battery_threshold_) {
          dock_dispatched_ = false;
        }
      }
      res->success = true;
      res->message = "Battery percentage set to " + std::to_string(clamped) + "%";
      RCLCPP_INFO(this->get_logger(), "[Battery] %s", res->message.c_str());
    });

  set_mode_srv_ = this->create_service<mobile_robot_msgs::srv::SetRobotMode>(
    "/set_robot_mode",
    [this](
      const std::shared_ptr<mobile_robot_msgs::srv::SetRobotMode::Request> req,
      std::shared_ptr<mobile_robot_msgs::srv::SetRobotMode::Response> res)
    {
      std::string mode = req->mode;
      for (auto & c : mode) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
      if (mode == "EMERGENCY_STOP") {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          emergency_stop_ = true;
          dock_approach_active_ = false;
          precision_aligning_ = false;
          precision_backing_out_ = false;
          current_mode_ = "EMERGENCY_STOP";
        }
        publishZeroCmdVel();
        res->success = true;
        res->message = "EMERGENCY_STOP latched; motion halted.";
        RCLCPP_ERROR(this->get_logger(), "[MODE] EMERGENCY_STOP activated!");
      } else if (mode == "CLEAR_ESTOP" || mode == "IDLE" || mode == "AUTONOMOUS") {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          emergency_stop_ = false;
          current_mode_ = (mode == "CLEAR_ESTOP") ? "IDLE" : mode;
        }
        res->success = true;
        res->message = "Mode set cleanly -> " + mode;
        RCLCPP_INFO(this->get_logger(), "[MODE] %s", res->message.c_str());
      } else if (mode == "DOCKING") {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          emergency_stop_ = false;
          current_mode_ = "DOCKING";
        }
        triggerAutoDock("Mode service DOCKING");
        res->success = true;
        res->message = "Triggered auto-docking mode.";
      } else {
        res->success = false;
        res->message = "Unsupported mode '" + req->mode + "'. Use IDLE, AUTONOMOUS, DOCKING, EMERGENCY_STOP, or CLEAR_ESTOP.";
      }
    });

  dock_now_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/dock_now",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res)
    {
      triggerAutoDock("Manual /dock_now request");
      res->success = true;
      res->message = "Triggered return to charging_dock (coarse Nav2 + Stage-2 precision servo).";
    });

  precision_dock_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/precision_dock",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res)
    {
      {
        std::lock_guard<std::mutex> lk(mtx_);
        if (emergency_stop_) {
          res->success = false;
          res->message = "Cannot precision dock while EMERGENCY_STOP is active.";
          return;
        }
        dock_approach_active_ = true;
        precision_aligning_ = true;
        precision_backing_out_ = false;
        precision_start_ = std::chrono::steady_clock::now();
      }
      res->success = true;
      res->message = "Started Stage-2 charging_dock TF2 + LiDAR precision servo alignment.";
      RCLCPP_INFO(this->get_logger(), "[PRECISION DOCK] Stage-2 alignment engaged.");
    });

  swap_battery_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/swap_battery",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res)
    {
      {
        std::lock_guard<std::mutex> lk(mtx_);
        battery_pct_ = 100.0;
        dock_dispatched_ = false;
        dock_approach_active_ = false;
        precision_aligning_ = false;
        precision_backing_out_ = false;
      }
      std_msgs::msg::String txt;
      txt.data = "SWAPPED | 100% fresh pack installed";
      status_pub_->publish(txt);
      res->success = true;
      res->message = "Battery swapped cleanly -> 100.0% fresh pack active.";
      RCLCPP_INFO(this->get_logger(),
        "[BATTERY SWAP] Physical battery swap detected -> Battery restored to 100.0%%!");
    });

  multimap_client_ = rclcpp_action::create_client<MultiMapNavigate>(this, "multi_map_navigate");
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  static_tf_pub_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  publishDockStaticTransform();

  last_tick_ = std::chrono::steady_clock::now();
  timer_ = this->create_wall_timer(500ms, std::bind(&BatteryDockManager::onTick, this));
  precision_timer_ = this->create_wall_timer(
    100ms, std::bind(&BatteryDockManager::onPrecisionServoTick, this));

  RCLCPP_INFO(this->get_logger(),
    "BatteryDockManager (C++ AprilTag 36h11 + TF2 + LiDAR Precision Dock) online | pack=%.1fmin | dock=(%.2f, %.2f)",
    full_runtime_minutes_, dock_x_, dock_y_);
}

void BatteryDockManager::publishDockStaticTransform()
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = this->now();
  t.header.frame_id = "map";
  t.child_frame_id = "charging_dock";
  t.transform.translation.x = dock_x_;
  t.transform.translation.y = dock_y_;
  t.transform.translation.z = 0.0;
  t.transform.rotation.z = std::sin(dock_yaw_ * 0.5);
  t.transform.rotation.w = std::cos(dock_yaw_ * 0.5);
  static_tf_pub_->sendTransform(t);
}

void BatteryDockManager::onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  double min_r = 10.0;
  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    const double ang = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
    if (std::abs(normalizeAngle(ang)) <= 0.28) {
      const float r = msg->ranges[i];
      if (std::isfinite(r) && r >= msg->range_min && r <= msg->range_max) {
        min_r = std::min(min_r, static_cast<double>(r));
      }
    }
  }
  std::lock_guard<std::mutex> lk(mtx_);
  front_scan_min_ = min_r;
}

void BatteryDockManager::onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  if (msg->k.size() == 9 && msg->k[0] > 1.0 && msg->k[4] > 1.0) {
    cv::Mat K = (cv::Mat_<double>(3, 3) <<
      msg->k[0], msg->k[1], msg->k[2],
      msg->k[3], msg->k[4], msg->k[5],
      msg->k[6], msg->k[7], msg->k[8]);
    cv::Mat D = cv::Mat::zeros(1, std::max<int>(5, static_cast<int>(msg->d.size())), CV_64F);
    for (size_t i = 0; i < msg->d.size() && i < static_cast<size_t>(D.cols); ++i) {
      D.at<double>(0, static_cast<int>(i)) = msg->d[i];
    }
    std::lock_guard<std::mutex> lk(mtx_);
    camera_matrix_ = K;
    dist_coeffs_ = D;
    have_camera_info_ = true;
  }
}

void BatteryDockManager::onCameraImage(const sensor_msgs::msg::Image::SharedPtr msg)
{
  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
  } catch (const cv_bridge::Exception &) {
    return;
  }

  cv::Mat gray;
  cv::cvtColor(cv_ptr->image, gray, cv::COLOR_BGR2GRAY);

  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  cv::aruco::detectMarkers(gray, apriltag_dict_, corners, ids, apriltag_params_);

  int match_idx = -1;
  for (size_t i = 0; i < ids.size(); ++i) {
    if (ids[i] == apriltag_id_) {
      match_idx = static_cast<int>(i);
      break;
    }
  }

  std_msgs::msg::Bool det_msg;
  det_msg.data = (match_idx >= 0);
  apriltag_det_pub_->publish(det_msg);

  if (match_idx < 0) {
    return;
  }

  cv::Mat K, D;
  double tag_len = 0.1406;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    K = camera_matrix_.clone();
    D = dist_coeffs_.clone();
    tag_len = apriltag_size_;
  }

  std::vector<std::vector<cv::Point2f>> single_corner{corners[static_cast<size_t>(match_idx)]};
  std::vector<cv::Vec3d> rvecs, tvecs;
  cv::aruco::estimatePoseSingleMarkers(single_corner, static_cast<float>(tag_len), K, D, rvecs, tvecs);
  if (tvecs.empty()) {
    return;
  }

  const double tx = tvecs[0][0];
  const double ty = tvecs[0][1];
  const double tz = tvecs[0][2];
  {
    std::lock_guard<std::mutex> lk(mtx_);
    apriltag_detected_ = true;
    apriltag_tx_ = tx;
    apriltag_ty_ = ty;
    apriltag_tz_ = tz;
    last_apriltag_seen_ = std::chrono::steady_clock::now();
  }

  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header = msg->header;
  if (pose_msg.header.frame_id.empty()) {
    pose_msg.header.frame_id = "camera_optical_link";
  }
  pose_msg.pose.position.x = tx;
  pose_msg.pose.position.y = ty;
  pose_msg.pose.position.z = tz;
  cv::Mat R;
  cv::Rodrigues(rvecs[0], R);
  tf2::Matrix3x3 tf_rot(
    R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
    R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
    R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
  tf2::Quaternion q_tag;
  tf_rot.getRotation(q_tag);
  pose_msg.pose.orientation.x = q_tag.x();
  pose_msg.pose.orientation.y = q_tag.y();
  pose_msg.pose.orientation.z = q_tag.z();
  pose_msg.pose.orientation.w = q_tag.w();
  apriltag_pose_pub_->publish(pose_msg);
}

rcl_interfaces::msg::SetParametersResult BatteryDockManager::onParamChange(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  std::lock_guard<std::mutex> lk(mtx_);
  for (const auto & p : params) {
    const auto & n = p.get_name();
    if (n == "full_runtime_minutes") {
      if (p.as_double() <= 0.0) { res.successful = false; res.reason = "Must be > 0"; return res; }
      full_runtime_minutes_ = p.as_double();
    } else if (n == "charge_time_seconds") {
      if (p.as_double() <= 0.0) { res.successful = false; res.reason = "Must be > 0"; return res; }
      charge_time_seconds_ = p.as_double();
    } else if (n == "low_battery_threshold") {
      low_battery_threshold_ = std::clamp(p.as_double(), 1.0, 95.0);
    } else if (n == "idle_drain_factor") {
      idle_drain_factor_ = std::clamp(p.as_double(), 0.0, 1.0);
    } else if (n == "battery_percentage") {
      battery_pct_ = std::clamp(p.as_double(), 0.0, 100.0);
      if (battery_pct_ > low_battery_threshold_) {
        dock_dispatched_ = false;
      }
    }
  }
  RCLCPP_INFO(this->get_logger(),
    "[Dynamic Config] runtime=%.1fmin | charge=%.1fs | low_thresh=%.1f%% | battery=%.1f%%",
    full_runtime_minutes_, charge_time_seconds_, low_battery_threshold_, battery_pct_);
  return res;
}

void BatteryDockManager::publishZeroCmdVel()
{
  geometry_msgs::msg::Twist stop;
  cmd_vel_pub_->publish(stop);
}

void BatteryDockManager::onPrecisionServoTick()
{
  bool active = false;
  bool estop = false;
  double front_min = 10.0;
  std::string room;
  bool tag_fresh = false;
  double tag_tx = 0.0;
  double tag_tz = 0.0;
  bool backing_out = false;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    estop = emergency_stop_;
    active = precision_aligning_;
    front_min = front_scan_min_;
    room = current_map_;
    backing_out = precision_backing_out_;
    if (apriltag_detected_) {
      const double age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_apriltag_seen_).count();
      if (age <= 0.50) {
        tag_fresh = true;
        tag_tx = apriltag_tx_;
        tag_tz = apriltag_tz_;
      }
    }
  }
  if (estop) {
    publishZeroCmdVel();
    return;
  }
  if (!active || room != "hall") {
    return;
  }

  const double elapsed = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - precision_start_).count();
  if (elapsed > 25.0) {
    publishZeroCmdVel();
    std::lock_guard<std::mutex> lk(mtx_);
    precision_aligning_ = false;
    precision_backing_out_ = false;
    dock_approach_active_ = false;
    RCLCPP_INFO(this->get_logger(), "[PRECISION DOCK] Servo alignment timeout complete; seated at dock.");
    return;
  }

  bool have_tf = false;
  double rx = 0.0, ry = 0.0, ryaw = 0.0;
  double along = 0.0, lat = 0.0, yaw_err = 0.0;
  const double c_dock = std::cos(dock_yaw_);
  const double s_dock = std::sin(dock_yaw_);
  try {
    const auto tf = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
    rx = tf.transform.translation.x;
    ry = tf.transform.translation.y;
    const auto & q = tf.transform.rotation;
    ryaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double ex = rx - dock_x_;
    const double ey = ry - dock_y_;
    along = ex * c_dock + ey * s_dock;
    lat = -ex * s_dock + ey * c_dock;
    yaw_err = normalizeAngle(dock_yaw_ - ryaw);
    have_tf = true;
  } catch (const tf2::TransformException &) {
  }

  // Hard collision guard against the dock tower
  if (front_min <= 0.22) {
    publishZeroCmdVel();
    std::lock_guard<std::mutex> lk(mtx_);
    precision_aligning_ = false;
    precision_backing_out_ = false;
    dock_approach_active_ = false;
    RCLCPP_INFO(this->get_logger(),
      "[PRECISION DOCK] Stopped at LiDAR safety guard (scan=%.2fm, lat=%.3fm, dyaw=%.3frad).",
      front_min, lat, yaw_err);
    return;
  }

  if (have_tf) {
    const bool pose_aligned =
      (std::abs(yaw_err) <= 0.045) &&
      (std::abs(lat) <= 0.035) &&
      (along >= -0.05 && along <= 0.06);
    const bool tag_seated = tag_fresh &&
      (tag_tz <= 0.325) &&
      (std::abs(tag_tx) <= 0.025) &&
      (std::abs(yaw_err) <= 0.045) &&
      (std::abs(lat) <= 0.045);

    if (tag_seated || (!tag_fresh && pose_aligned)) {
      publishZeroCmdVel();
      std::lock_guard<std::mutex> lk(mtx_);
      precision_aligning_ = false;
      precision_backing_out_ = false;
      dock_approach_active_ = false;
      RCLCPP_INFO(this->get_logger(),
        "[%s] Seated cleanly (along=%.3fm, lat=%.3fm, dyaw=%.3frad, tag_tz=%.3fm, tag_tx=%.3fm, scan=%.2fm).",
        tag_fresh ? "APRILTAG PRECISION DOCK" : "PRECISION DOCK",
        along, lat, yaw_err, tag_tz, tag_tx, front_min);
      return;
    }

    // Hysteresis back-out when too close to tower with lateral offset
    if (!backing_out && along > -0.28 && std::abs(lat) > 0.04) {
      std::lock_guard<std::mutex> lk(mtx_);
      precision_backing_out_ = true;
      backing_out = true;
      RCLCPP_INFO(this->get_logger(),
        "[PRECISION DOCK] Lateral offset %.3fm at along=%.3fm -> backing out to centerline.",
        lat, along);
    } else if (backing_out && along <= -0.45) {
      std::lock_guard<std::mutex> lk(mtx_);
      precision_backing_out_ = false;
      backing_out = false;
    }

    geometry_msgs::msg::Twist cmd;
    if (backing_out) {
      cmd.linear.x = -0.09;
      cmd.angular.z = std::clamp(0.7 * yaw_err, -0.25, 0.25);
      cmd_vel_pub_->publish(cmd);
      return;
    }

    if (along < -0.03) {
      const double carrot_along = std::min(0.0, along + 0.28);
      const double target_x = dock_x_ + carrot_along * c_dock;
      const double target_y = dock_y_ + carrot_along * s_dock;
      const double heading_to_carrot = normalizeAngle(std::atan2(target_y - ry, target_x - rx) - ryaw);

      if (along > -0.22 && std::abs(lat) <= 0.045) {
        const double tag_bearing = tag_fresh
          ? -std::atan2(tag_tx, std::max(0.10, tag_tz))
          : heading_to_carrot;
        const double steer = tag_fresh
          ? (0.55 * yaw_err + 0.45 * tag_bearing)
          : (0.60 * yaw_err + 0.40 * heading_to_carrot);
        cmd.angular.z = std::clamp(1.6 * steer, -0.40, 0.40);
        cmd.linear.x = (std::abs(steer) < 0.30)
          ? std::clamp(0.32 * (-along), 0.04, 0.11)
          : 0.0;
      } else {
        const double d_carrot = std::hypot(target_x - rx, target_y - ry);
        cmd.angular.z = std::clamp(1.4 * heading_to_carrot, -0.42, 0.42);
        cmd.linear.x = (std::abs(heading_to_carrot) < 0.35)
          ? std::clamp(0.32 * d_carrot, 0.04, 0.12)
          : 0.0;
      }
      cmd_vel_pub_->publish(cmd);
      return;
    }

    // At or slightly past longitudinal seat: trim overshoot, yaw, and tag range
    if (along > 0.06) {
      cmd.linear.x = -0.06;
      cmd.angular.z = std::clamp(1.2 * yaw_err, -0.30, 0.30);
    } else if (std::abs(yaw_err) > 0.045 || (tag_fresh && std::abs(tag_tx) > 0.025)) {
      const double steer = tag_fresh
        ? (0.65 * yaw_err + 0.35 * (-std::atan2(tag_tx, std::max(0.10, tag_tz))))
        : yaw_err;
      cmd.angular.z = std::clamp(1.5 * steer, -0.38, 0.38);
      cmd.linear.x = 0.0;
    } else if (tag_fresh && tag_tz > 0.325) {
      cmd.angular.z = std::clamp(1.2 * yaw_err, -0.30, 0.30);
      cmd.linear.x = 0.04;
    }
    cmd_vel_pub_->publish(cmd);
    return;
  }

  // Fallback if TF2 map->base_footprint is unavailable but AprilTag is visible
  if (tag_fresh) {
    if (tag_tz <= 0.325 && std::abs(tag_tx) <= 0.025) {
      publishZeroCmdVel();
      std::lock_guard<std::mutex> lk(mtx_);
      precision_aligning_ = false;
      precision_backing_out_ = false;
      dock_approach_active_ = false;
      RCLCPP_INFO(this->get_logger(),
        "[APRILTAG PRECISION DOCK] Seated via AprilTag 36h11 ID=%d (range=%.3fm, lateral=%.3fm, scan=%.2fm).",
        apriltag_id_, tag_tz, tag_tx, front_min);
      return;
    }
    const double bearing = -std::atan2(tag_tx, std::max(0.05, tag_tz));
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = std::clamp(1.8 * bearing, -0.42, 0.42);
    cmd.linear.x = (std::abs(bearing) < 0.35)
      ? std::clamp(0.32 * (tag_tz - 0.30), 0.04, 0.12)
      : 0.0;
    cmd_vel_pub_->publish(cmd);
  }
}

void BatteryDockManager::onTick()
{
  const auto now = std::chrono::steady_clock::now();
  const double dt = std::chrono::duration<double>(now - last_tick_).count();
  last_tick_ = now;

  bool at_dock = false;
  try {
    const auto tf = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
    const double dist = std::hypot(
      tf.transform.translation.x - dock_x_,
      tf.transform.translation.y - dock_y_);
    std::lock_guard<std::mutex> lk(mtx_);
    at_dock = (current_map_ == "hall" && dist <= dock_radius_);
  } catch (const tf2::TransformException &) {
    at_dock = false;
  }

  double pct_snapshot = 100.0;
  double low_thresh_snapshot = 15.0;
  double runtime_min = 7.0;
  double charge_sec = 30.0;
  double speed_snap = 0.0;
  bool should_auto_dock = false;
  bool aligning_snap = false;
  bool estop_snap = false;
  std::string room_snap;
  std::string mode_snap;
  uint8_t supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;

  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (at_dock) {
      const double charge_rate = 100.0 / std::max(1.0, charge_time_seconds_);
      battery_pct_ = std::min(100.0, battery_pct_ + charge_rate * dt);
      supply_status = (battery_pct_ >= 99.9)
        ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL
        : sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING;
      if (battery_pct_ >= 95.0) {
        dock_dispatched_ = false;
      }
      if (!emergency_stop_) {
        current_mode_ = precision_aligning_ ? "PRECISION_ALIGN" : "CHARGING";
      }
    } else {
      const double active_drain = 100.0 / (std::max(0.1, full_runtime_minutes_) * 60.0);
      const double rate = (robot_speed_ > 0.03) ? active_drain : (active_drain * idle_drain_factor_);
      battery_pct_ = std::max(0.0, battery_pct_ - rate * dt);
      supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
      if (battery_pct_ <= low_battery_threshold_ && !dock_dispatched_ &&
          !force_override_ && !emergency_stop_ && battery_pct_ > 0.5)
      {
        dock_dispatched_ = true;
        should_auto_dock = true;
      }
      if (!emergency_stop_) {
        if (battery_pct_ <= 0.5) current_mode_ = "DEPLETED";
        else if (precision_aligning_) current_mode_ = "PRECISION_ALIGN";
        else if (dock_approach_active_) current_mode_ = "DOCKING";
        else if (robot_speed_ > 0.03) current_mode_ = "AUTONOMOUS";
        else current_mode_ = "IDLE";
      }
    }
    pct_snapshot = battery_pct_;
    low_thresh_snapshot = low_battery_threshold_;
    runtime_min = full_runtime_minutes_;
    charge_sec = charge_time_seconds_;
    speed_snap = robot_speed_;
    aligning_snap = precision_aligning_;
    estop_snap = emergency_stop_;
    room_snap = current_map_;
    mode_snap = current_mode_;
  }

  sensor_msgs::msg::BatteryState bmsg;
  bmsg.header.stamp = this->now();
  bmsg.header.frame_id = "base_footprint";
  bmsg.voltage = static_cast<float>(21.0 + 4.2 * (pct_snapshot / 100.0));
  bmsg.percentage = static_cast<float>(pct_snapshot);
  bmsg.power_supply_status = supply_status;
  bmsg.present = true;
  battery_pub_->publish(bmsg);

  mobile_robot_msgs::msg::RobotStatus rs;
  rs.robot_name = "four_wheel_robot";
  rs.current_map = room_snap;
  rs.battery_percentage = static_cast<float>(pct_snapshot);
  rs.max_speed = static_cast<float>(speed_snap);
  rs.mode = mode_snap;
  rs.emergency_stop = estop_snap;
  rs.charging = at_dock;
  rs.open_doors = 0;
  rs.total_doors = 18;
  robot_status_pub_->publish(rs);

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(1)
      << "[" << mode_snap << "] "
      << pct_snapshot << "% | pack=" << runtime_min << "min | charge=" << charge_sec
      << "s | low_thresh=" << low_thresh_snapshot << "%";
  std_msgs::msg::String smsg;
  smsg.data = oss.str();
  status_pub_->publish(smsg);

  publishBatteryMarker(pct_snapshot, at_dock, aligning_snap, estop_snap);

  if (should_auto_dock) {
    triggerAutoDock("Battery dropped below threshold (" + std::to_string(low_thresh_snapshot) + "%)");
  }
}

void BatteryDockManager::publishBatteryMarker(double pct, bool charging, bool aligning, bool estop)
{
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "base_footprint";
  m.header.stamp = this->now();
  m.ns = "robot_battery";
  m.id = 0;
  m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.position.z = 0.75;
  m.scale.z = 0.28;
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(0);
  if (estop) {
    m.color.r = 0.95f; m.color.g = 0.05f; m.color.b = 0.05f;
    oss << "[ESTOP] BAT " << pct << "%";
  } else if (aligning) {
    m.color.r = 0.10f; m.color.g = 0.85f; m.color.b = 0.90f;
    oss << "ALIGNING " << pct << "%";
  } else if (charging) {
    m.color.r = 0.05f; m.color.g = 0.65f; m.color.b = 0.15f;
    oss << "CHG " << pct << "%";
  } else if (pct <= low_battery_threshold_) {
    m.color.r = 0.90f; m.color.g = 0.08f; m.color.b = 0.08f;
    oss << "BAT " << pct << "%";
  } else {
    m.color.r = 0.95f; m.color.g = 0.42f; m.color.b = 0.02f;
    oss << "BAT " << pct << "%";
  }
  m.color.a = 1.0f;
  m.text = oss.str();
  marker_pub_->publish(m);
}

void BatteryDockManager::triggerAutoDock(const std::string & reason)
{
  {
    std::lock_guard<std::mutex> lk(mtx_);
    dock_approach_active_ = true;
  }
  RCLCPP_WARN(this->get_logger(),
    "[BATTERY WATCHDOG] %s -> Sending robot to 'charging_dock'!", reason.c_str());
  if (!multimap_client_->wait_for_action_server(1s)) {
    RCLCPP_WARN(this->get_logger(), "multi_map_navigate action server not ready for auto-dock.");
    std::lock_guard<std::mutex> lk(mtx_);
    dock_dispatched_ = false;
    return;
  }
  MultiMapNavigate::Goal g;
  g.target_location = "charging_dock";
  multimap_client_->async_send_goal(g);
}

}  // namespace mobile_robot_multimap

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mobile_robot_multimap::BatteryDockManager>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

### Step 9.2: Create Python `BatteryDockManager` Node (`scripts/battery_dock_manager.py`)

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/battery_dock_manager.py
chmod +x ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/battery_dock_manager.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/battery_dock_manager.py
```

Paste and save:

```python
#!/usr/bin/env python3
"""
================================================================================
Workshop 4: Python (rclpy) Battery Watchdog & AprilTag Precision Dock Manager
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Exact 1-to-1 companion to battery_dock_manager.{hpp,cpp}:
  - Dynamic parameters (changeable live via `ros2 param set`)
  - Broadcasts static TF2 frame `map -> charging_dock`
  - Stage-2 precision servo alignment on `/cmd_vel` when homing onto `charging_dock`
  - Services: /set_battery, /set_robot_mode, /dock_now, /precision_dock, /swap_battery
  - Topics: /battery_state, /battery_status_text, /robot_status, /battery_marker
================================================================================
"""

import math
import threading
import time

import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from mobile_robot_msgs.action import MultiMapNavigate
from mobile_robot_msgs.msg import RobotStatus
from mobile_robot_msgs.srv import SetBattery, SetRobotMode
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState, CameraInfo, Image, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import Marker


def _norm_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class BatteryDockManagerPy(Node):
    def __init__(self):
        super().__init__("battery_dock_manager")

        self.full_runtime_minutes = float(self.declare_parameter("full_runtime_minutes", 7.0).value)
        self.charge_time_seconds = float(self.declare_parameter("charge_time_seconds", 30.0).value)
        self.low_battery_threshold = float(self.declare_parameter("low_battery_threshold", 15.0).value)
        self.idle_drain_factor = float(self.declare_parameter("idle_drain_factor", 0.15).value)
        self.battery_pct = float(self.declare_parameter("battery_percentage", 100.0).value)
        self.dock_x = float(self.declare_parameter("dock_x", 5.25).value)
        self.dock_y = float(self.declare_parameter("dock_y", -1.20).value)
        self.dock_yaw = float(self.declare_parameter("dock_yaw", 0.0).value)
        self.dock_radius = float(self.declare_parameter("dock_radius", 0.50).value)
        self.precision_engage_radius = float(self.declare_parameter("precision_engage_radius", 0.68).value)
        self.apriltag_size = float(self.declare_parameter("apriltag_size", 0.1406).value)
        self.apriltag_id = int(self.declare_parameter("apriltag_id", 0).value)

        self._bridge = CvBridge()
        self._cam_k = np.array([[529.0, 0.0, 320.0], [0.0, 529.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        self._cam_dist = np.zeros((1, 5), dtype=np.float64)
        self._aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, "ArucoDetector") and hasattr(cv2.aruco, "DetectorParameters"):
            det_params = cv2.aruco.DetectorParameters()
            det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
            self._apriltag_detector = cv2.aruco.ArucoDetector(self._aruco_dict, det_params)
            self._aruco_params = None
        else:
            det_params = cv2.aruco.DetectorParameters_create()
            det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
            self._apriltag_detector = None
            self._aruco_params = det_params
        self._apriltag_detected = False
        self._apriltag_tx = 0.0
        self._apriltag_ty = 0.0
        self._apriltag_tz = 0.0
        self._last_apriltag_seen = 0.0

        self._lock = threading.Lock()
        self._robot_speed = 0.0
        self._front_scan_min = 10.0
        self._current_map = "hall"
        self._current_mode = "IDLE"
        self._dock_dispatched = False
        self._dock_approach_active = False
        self._precision_aligning = False
        self._precision_backing_out = False
        self._emergency_stop = False
        self._force_override = False
        self._last_tick = time.monotonic()
        self._precision_start = self._last_tick

        self.add_on_set_parameters_callback(self._on_param_change)

        self.battery_pub = self.create_publisher(BatteryState, "/battery_state", 10)
        self.status_pub = self.create_publisher(String, "/battery_status_text", 10)
        self.robot_status_pub = self.create_publisher(RobotStatus, "/robot_status", 10)
        self.marker_pub = self.create_publisher(Marker, "/battery_marker", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.apriltag_det_pub = self.create_publisher(Bool, "/apriltag_dock_detected", 10)
        self.apriltag_pose_pub = self.create_publisher(PoseStamped, "/apriltag_dock_pose", 10)

        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(CameraInfo, "/camera/camera_info", self._on_camera_info, 10)
        self.create_subscription(Image, "/camera/image_raw", self._on_camera_image, qos_profile_sensor_data)
        self.create_subscription(String, "/current_map", self._on_map, 10)
        self.create_subscription(Bool, "/force_battery_override", self._on_force_override, 10)
        self.create_subscription(Bool, "/dock_approach_active", self._on_dock_approach_active, 10)

        self.create_service(SetBattery, "/set_battery", self._handle_set_battery)
        self.create_service(SetRobotMode, "/set_robot_mode", self._handle_set_mode)
        self.create_service(Trigger, "/dock_now", self._handle_dock_now)
        self.create_service(Trigger, "/precision_dock", self._handle_precision_dock)
        self.create_service(Trigger, "/swap_battery", self._handle_swap_battery)

        self.multimap_client = ActionClient(self, MultiMapNavigate, "multi_map_navigate")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.static_tf_pub = StaticTransformBroadcaster(self)
        self._publish_dock_static_tf()

        self.create_timer(0.5, self._on_tick)
        self.create_timer(0.1, self._on_precision_servo_tick)
        self.get_logger().info(
            f"BatteryDockManager (Python AprilTag 36h11 + TF2 + LiDAR Precision Dock) online | "
            f"pack={self.full_runtime_minutes:.1f}min | dock=({self.dock_x:.2f}, {self.dock_y:.2f})"
        )

    def _publish_dock_static_tf(self) -> None:
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map"
        t.child_frame_id = "charging_dock"
        t.transform.translation.x = self.dock_x
        t.transform.translation.y = self.dock_y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(self.dock_yaw * 0.5)
        t.transform.rotation.w = math.cos(self.dock_yaw * 0.5)
        self.static_tf_pub.sendTransform(t)

    def _on_odom(self, msg: Odometry) -> None:
        spd = (
            math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
            + 0.2 * abs(msg.twist.twist.angular.z)
        )
        with self._lock:
            self._robot_speed = 0.0 if spd < 1e-4 else spd

    def _on_scan(self, msg: LaserScan) -> None:
        min_r = 10.0
        for i, r in enumerate(msg.ranges):
            ang = msg.angle_min + i * msg.angle_increment
            if abs(_norm_angle(ang)) <= 0.28 and math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                min_r = min(min_r, float(r))
        with self._lock:
            self._front_scan_min = min_r

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if len(msg.k) == 9 and msg.k[0] > 1.0 and msg.k[4] > 1.0:
            k_mat = np.array(msg.k, dtype=np.float64).reshape((3, 3))
            d_mat = np.array(msg.d if len(msg.d) >= 5 else [0.0] * 5, dtype=np.float64).reshape((1, -1))
            with self._lock:
                self._cam_k = k_mat
                self._cam_dist = d_mat

    def _on_camera_image(self, msg: Image) -> None:
        try:
            cv_img = self._bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return
        gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
        if self._apriltag_detector is not None:
            corners, ids, _ = self._apriltag_detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self._aruco_dict, parameters=self._aruco_params
            )
        match_idx = -1
        if ids is not None:
            for i, tid in enumerate(ids.flatten()):
                if int(tid) == self.apriltag_id:
                    match_idx = i
                    break

        self.apriltag_det_pub.publish(Bool(data=(match_idx >= 0)))
        if match_idx < 0:
            return

        with self._lock:
            cam_k = self._cam_k.copy()
            cam_dist = self._cam_dist.copy()
            half = self.apriltag_size * 0.5
        obj_pts = np.array(
            [[-half, -half, 0.0], [half, -half, 0.0], [half, half, 0.0], [-half, half, 0.0]],
            dtype=np.float32,
        )
        img_pts = corners[match_idx].reshape(4, 2).astype(np.float32)
        ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, cam_k, cam_dist)
        if not ok:
            return
        tx, ty, tz = float(tvec[0, 0]), float(tvec[1, 0]), float(tvec[2, 0])
        rmat, _ = cv2.Rodrigues(rvec)
        trace = rmat[0, 0] + rmat[1, 1] + rmat[2, 2]
        if trace > 0.0:
            s = 0.5 / math.sqrt(trace + 1.0)
            qw = 0.25 / s
            qx = (rmat[2, 1] - rmat[1, 2]) * s
            qy = (rmat[0, 2] - rmat[2, 0]) * s
            qz = (rmat[1, 0] - rmat[0, 1]) * s
        elif rmat[0, 0] > rmat[1, 1] and rmat[0, 0] > rmat[2, 2]:
            s = 2.0 * math.sqrt(1.0 + rmat[0, 0] - rmat[1, 1] - rmat[2, 2])
            qw = (rmat[2, 1] - rmat[1, 2]) / s
            qx = 0.25 * s
            qy = (rmat[0, 1] + rmat[1, 0]) / s
            qz = (rmat[0, 2] + rmat[2, 0]) / s
        elif rmat[1, 1] > rmat[2, 2]:
            s = 2.0 * math.sqrt(1.0 + rmat[1, 1] - rmat[0, 0] - rmat[2, 2])
            qw = (rmat[0, 2] - rmat[2, 0]) / s
            qx = (rmat[0, 1] + rmat[1, 0]) / s
            qy = 0.25 * s
            qz = (rmat[1, 2] + rmat[2, 1]) / s
        else:
            s = 2.0 * math.sqrt(1.0 + rmat[2, 2] - rmat[0, 0] - rmat[1, 1])
            qw = (rmat[1, 0] - rmat[0, 1]) / s
            qx = (rmat[0, 2] + rmat[2, 0]) / s
            qy = (rmat[1, 2] + rmat[2, 1]) / s
            qz = 0.25 * s
        now_t = time.monotonic()
        with self._lock:
            self._apriltag_detected = True
            self._apriltag_tx = tx
            self._apriltag_ty = ty
            self._apriltag_tz = tz
            self._last_apriltag_seen = now_t

        pmsg = PoseStamped()
        pmsg.header = msg.header
        if not pmsg.header.frame_id:
            pmsg.header.frame_id = "camera_optical_link"
        pmsg.pose.position.x = tx
        pmsg.pose.position.y = ty
        pmsg.pose.position.z = tz
        pmsg.pose.orientation.x = float(qx)
        pmsg.pose.orientation.y = float(qy)
        pmsg.pose.orientation.z = float(qz)
        pmsg.pose.orientation.w = float(qw)
        self.apriltag_pose_pub.publish(pmsg)

    def _on_dock_approach_active(self, msg: Bool) -> None:
        with self._lock:
            self._dock_approach_active = bool(msg.data)

    def _on_map(self, msg: String) -> None:
        with self._lock:
            self._current_map = msg.data

    def _on_force_override(self, msg: Bool) -> None:
        with self._lock:
            self._force_override = bool(msg.data)
            if self._force_override:
                self._dock_approach_active = False
                self._precision_aligning = False
                self._precision_backing_out = False

    def _on_param_change(self, params) -> SetParametersResult:
        with self._lock:
            for p in params:
                if p.name == "full_runtime_minutes":
                    if p.value <= 0.0:
                        return SetParametersResult(successful=False, reason="Must be > 0")
                    self.full_runtime_minutes = float(p.value)
                elif p.name == "charge_time_seconds":
                    if p.value <= 0.0:
                        return SetParametersResult(successful=False, reason="Must be > 0")
                    self.charge_time_seconds = float(p.value)
                elif p.name == "low_battery_threshold":
                    self.low_battery_threshold = max(1.0, min(95.0, float(p.value)))
                elif p.name == "idle_drain_factor":
                    self.idle_drain_factor = max(0.0, min(1.0, float(p.value)))
                elif p.name == "battery_percentage":
                    self.battery_pct = max(0.0, min(100.0, float(p.value)))
                    if self.battery_pct > self.low_battery_threshold:
                        self._dock_dispatched = False
        return SetParametersResult(successful=True)

    def _handle_set_battery(self, req, res):
        clamped = max(0.0, min(100.0, float(req.percentage)))
        with self._lock:
            self.battery_pct = clamped
            if clamped > self.low_battery_threshold:
                self._dock_dispatched = False
        res.success = True
        res.message = f"Battery percentage set to {clamped:.1f}%"
        self.get_logger().info(f"[Battery] {res.message}")
        return res

    def _handle_set_mode(self, req, res):
        mode = req.mode.strip().upper()
        if mode == "EMERGENCY_STOP":
            with self._lock:
                self._emergency_stop = True
                self._dock_approach_active = False
                self._precision_aligning = False
                self._precision_backing_out = False
                self._current_mode = "EMERGENCY_STOP"
            self.cmd_vel_pub.publish(Twist())
            res.success = True
            res.message = "EMERGENCY_STOP latched; motion halted."
            self.get_logger().error("[MODE] EMERGENCY_STOP activated!")
        elif mode in ("CLEAR_ESTOP", "IDLE", "AUTONOMOUS"):
            with self._lock:
                self._emergency_stop = False
                self._current_mode = "IDLE" if mode == "CLEAR_ESTOP" else mode
            res.success = True
            res.message = f"Mode set cleanly -> {mode}"
            self.get_logger().info(f"[MODE] {res.message}")
        elif mode == "DOCKING":
            with self._lock:
                self._emergency_stop = False
                self._current_mode = "DOCKING"
            self._trigger_auto_dock("Mode service DOCKING")
            res.success = True
            res.message = "Triggered auto-docking mode."
        else:
            res.success = False
            res.message = f"Unsupported mode '{req.mode}'. Use IDLE, AUTONOMOUS, DOCKING, EMERGENCY_STOP, or CLEAR_ESTOP."
        return res

    def _handle_dock_now(self, _req, res):
        self._trigger_auto_dock("Manual /dock_now request")
        res.success = True
        res.message = "Triggered return to charging_dock (coarse Nav2 + Stage-2 precision servo)."
        return res

    def _handle_precision_dock(self, _req, res):
        with self._lock:
            if self._emergency_stop:
                res.success = False
                res.message = "Cannot precision dock while EMERGENCY_STOP is active."
                return res
            self._dock_approach_active = True
            self._precision_aligning = True
            self._precision_backing_out = False
            self._precision_start = time.monotonic()
        res.success = True
        res.message = "Started Stage-2 charging_dock TF2 + LiDAR precision servo alignment."
        self.get_logger().info("[PRECISION DOCK] Stage-2 alignment engaged.")
        return res

    def _handle_swap_battery(self, _req, res):
        with self._lock:
            self.battery_pct = 100.0
            self._dock_dispatched = False
            self._dock_approach_active = False
            self._precision_aligning = False
            self._precision_backing_out = False
        txt = String()
        txt.data = "SWAPPED | 100% fresh pack installed"
        self.status_pub.publish(txt)
        res.success = True
        res.message = "Battery swapped cleanly -> 100.0% fresh pack active."
        self.get_logger().info("[BATTERY SWAP] Physical battery swap detected -> Battery restored to 100.0%!")
        return res

    def _on_precision_servo_tick(self) -> None:
        with self._lock:
            estop = self._emergency_stop
            active = self._precision_aligning
            front_min = self._front_scan_min
            room = self._current_map
            start_t = self._precision_start
            backing_out = self._precision_backing_out
            tag_fresh = self._apriltag_detected and ((time.monotonic() - self._last_apriltag_seen) <= 0.50)
            tag_tx = self._apriltag_tx
            tag_tz = self._apriltag_tz

        if estop:
            self.cmd_vel_pub.publish(Twist())
            return
        if not active or room != "hall":
            return

        if time.monotonic() - start_t > 25.0:
            self.cmd_vel_pub.publish(Twist())
            with self._lock:
                self._precision_aligning = False
                self._precision_backing_out = False
                self._dock_approach_active = False
            self.get_logger().info("[PRECISION DOCK] Servo alignment timeout complete; seated at dock.")
            return

        have_tf = False
        rx = ry = ryaw = 0.0
        along = lat = yaw_err = 0.0
        c_dock = math.cos(self.dock_yaw)
        s_dock = math.sin(self.dock_yaw)
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            rx = tf.transform.translation.x
            ry = tf.transform.translation.y
            q = tf.transform.rotation
            ryaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            ex = rx - self.dock_x
            ey = ry - self.dock_y
            along = ex * c_dock + ey * s_dock
            lat = -ex * s_dock + ey * c_dock
            yaw_err = _norm_angle(self.dock_yaw - ryaw)
            have_tf = True
        except TransformException:
            pass

        if front_min <= 0.22:
            self.cmd_vel_pub.publish(Twist())
            with self._lock:
                self._precision_aligning = False
                self._precision_backing_out = False
                self._dock_approach_active = False
            self.get_logger().info(
                f"[PRECISION DOCK] Stopped at LiDAR safety guard (scan={front_min:.2f}m, lat={lat:.3f}m, dyaw={yaw_err:.3f}rad)."
            )
            return

        if have_tf:
            pose_aligned = (abs(yaw_err) <= 0.045) and (abs(lat) <= 0.035) and (-0.05 <= along <= 0.06)
            tag_seated = (
                tag_fresh
                and (tag_tz <= 0.325)
                and (abs(tag_tx) <= 0.025)
                and (abs(yaw_err) <= 0.045)
                and (abs(lat) <= 0.045)
            )
            if tag_seated or (not tag_fresh and pose_aligned):
                self.cmd_vel_pub.publish(Twist())
                with self._lock:
                    self._precision_aligning = False
                    self._precision_backing_out = False
                    self._dock_approach_active = False
                tag_lbl = "APRILTAG PRECISION DOCK" if tag_fresh else "PRECISION DOCK"
                self.get_logger().info(
                    f"[{tag_lbl}] Seated cleanly (along={along:.3f}m, lat={lat:.3f}m, dyaw={yaw_err:.3f}rad, "
                    f"tag_tz={tag_tz:.3f}m, tag_tx={tag_tx:.3f}m, scan={front_min:.2f}m)."
                )
                return

            if not backing_out and along > -0.28 and abs(lat) > 0.04:
                with self._lock:
                    self._precision_backing_out = True
                backing_out = True
                self.get_logger().info(
                    f"[PRECISION DOCK] Lateral offset {lat:.3f}m at along={along:.3f}m -> backing out to centerline."
                )
            elif backing_out and along <= -0.45:
                with self._lock:
                    self._precision_backing_out = False
                backing_out = False

            cmd = Twist()
            if backing_out:
                cmd.linear.x = -0.09
                cmd.angular.z = max(-0.25, min(0.25, 0.7 * yaw_err))
                self.cmd_vel_pub.publish(cmd)
                return

            if along < -0.03:
                carrot_along = min(0.0, along + 0.28)
                target_x = self.dock_x + carrot_along * c_dock
                target_y = self.dock_y + carrot_along * s_dock
                heading_to_carrot = _norm_angle(math.atan2(target_y - ry, target_x - rx) - ryaw)

                if along > -0.22 and abs(lat) <= 0.045:
                    tag_bearing = -math.atan2(tag_tx, max(0.10, tag_tz)) if tag_fresh else heading_to_carrot
                    steer = (0.55 * yaw_err + 0.45 * tag_bearing) if tag_fresh else (0.60 * yaw_err + 0.40 * heading_to_carrot)
                    cmd.angular.z = max(-0.40, min(0.40, 1.6 * steer))
                    cmd.linear.x = max(0.04, min(0.11, 0.32 * (-along))) if abs(steer) < 0.30 else 0.0
                else:
                    d_carrot = math.hypot(target_x - rx, target_y - ry)
                    cmd.angular.z = max(-0.42, min(0.42, 1.4 * heading_to_carrot))
                    cmd.linear.x = max(0.04, min(0.12, 0.32 * d_carrot)) if abs(heading_to_carrot) < 0.35 else 0.0
                self.cmd_vel_pub.publish(cmd)
                return

            if along > 0.06:
                cmd.linear.x = -0.06
                cmd.angular.z = max(-0.30, min(0.30, 1.2 * yaw_err))
            elif abs(yaw_err) > 0.045 or (tag_fresh and abs(tag_tx) > 0.025):
                steer = (0.65 * yaw_err + 0.35 * (-math.atan2(tag_tx, max(0.10, tag_tz)))) if tag_fresh else yaw_err
                cmd.angular.z = max(-0.38, min(0.38, 1.5 * steer))
                cmd.linear.x = 0.0
            elif tag_fresh and tag_tz > 0.325:
                cmd.angular.z = max(-0.30, min(0.30, 1.2 * yaw_err))
                cmd.linear.x = 0.04
            self.cmd_vel_pub.publish(cmd)
            return

        if tag_fresh:
            if tag_tz <= 0.325 and abs(tag_tx) <= 0.025:
                self.cmd_vel_pub.publish(Twist())
                with self._lock:
                    self._precision_aligning = False
                    self._precision_backing_out = False
                    self._dock_approach_active = False
                self.get_logger().info(
                    f"[APRILTAG PRECISION DOCK] Seated via AprilTag 36h11 ID={self.apriltag_id} "
                    f"(range={tag_tz:.3f}m, lateral={tag_tx:.3f}m, scan={front_min:.2f}m)."
                )
                return
            bearing = -math.atan2(tag_tx, max(0.05, tag_tz))
            cmd = Twist()
            cmd.angular.z = max(-0.42, min(0.42, 1.8 * bearing))
            cmd.linear.x = max(0.04, min(0.12, 0.32 * (tag_tz - 0.30))) if abs(bearing) < 0.35 else 0.0
            self.cmd_vel_pub.publish(cmd)

    def _on_tick(self) -> None:
        now = time.monotonic()
        dt = now - self._last_tick
        self._last_tick = now

        at_dock = False
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            dist = math.hypot(tf.transform.translation.x - self.dock_x, tf.transform.translation.y - self.dock_y)
            with self._lock:
                at_dock = (self._current_map == "hall" and dist <= self.dock_radius)
        except TransformException:
            at_dock = False

        should_auto_dock = False
        with self._lock:
            if at_dock:
                charge_rate = 100.0 / max(1.0, self.charge_time_seconds)
                self.battery_pct = min(100.0, self.battery_pct + charge_rate * dt)
                supply_status = (
                    BatteryState.POWER_SUPPLY_STATUS_FULL
                    if self.battery_pct >= 99.9
                    else BatteryState.POWER_SUPPLY_STATUS_CHARGING
                )
                if self.battery_pct >= 95.0:
                    self._dock_dispatched = False
                if not self._emergency_stop:
                    self._current_mode = "PRECISION_ALIGN" if self._precision_aligning else "CHARGING"
            else:
                active_drain = 100.0 / (max(0.1, self.full_runtime_minutes) * 60.0)
                rate = active_drain if self._robot_speed > 0.03 else active_drain * self.idle_drain_factor
                self.battery_pct = max(0.0, self.battery_pct - rate * dt)
                supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
                if (
                    self.battery_pct <= self.low_battery_threshold
                    and not self._dock_dispatched
                    and not self._force_override
                    and not self._emergency_stop
                    and self.battery_pct > 0.5
                ):
                    self._dock_dispatched = True
                    should_auto_dock = True
                if not self._emergency_stop:
                    if self.battery_pct <= 0.5:
                        self._current_mode = "DEPLETED"
                    elif self._precision_aligning:
                        self._current_mode = "PRECISION_ALIGN"
                    elif self._dock_approach_active:
                        self._current_mode = "DOCKING"
                    elif self._robot_speed > 0.03:
                        self._current_mode = "AUTONOMOUS"
                    else:
                        self._current_mode = "IDLE"
            pct = self.battery_pct
            low_t = self.low_battery_threshold
            runtime_m = self.full_runtime_minutes
            charge_s = self.charge_time_seconds
            speed_snap = self._robot_speed
            aligning_snap = self._precision_aligning
            estop_snap = self._emergency_stop
            room_snap = self._current_map
            mode_snap = self._current_mode

        bmsg = BatteryState()
        bmsg.header.stamp = self.get_clock().now().to_msg()
        bmsg.header.frame_id = "base_footprint"
        bmsg.voltage = float(21.0 + 4.2 * (pct / 100.0))
        bmsg.percentage = float(pct)
        bmsg.power_supply_status = supply_status
        bmsg.present = True
        self.battery_pub.publish(bmsg)

        rs = RobotStatus()
        rs.robot_name = "four_wheel_robot"
        rs.current_map = room_snap
        rs.battery_percentage = float(pct)
        rs.max_speed = float(speed_snap)
        rs.mode = mode_snap
        rs.emergency_stop = estop_snap
        rs.charging = at_dock
        rs.open_doors = 0
        rs.total_doors = 18
        self.robot_status_pub.publish(rs)

        smsg = String()
        smsg.data = (
            f"[{mode_snap}] {pct:.1f}% | pack={runtime_m:.1f}min | "
            f"charge={charge_s:.1f}s | low_thresh={low_t:.1f}%"
        )
        self.status_pub.publish(smsg)

        self._publish_battery_marker(pct, at_dock, aligning_snap, estop_snap)
        if should_auto_dock:
            self._trigger_auto_dock(f"Battery dropped below threshold ({low_t:.1f}%)")

    def _publish_battery_marker(self, pct: float, charging: bool, aligning: bool, estop: bool) -> None:
        m = Marker()
        m.header.frame_id = "base_footprint"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "robot_battery"
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.z = 0.75
        m.scale.z = 0.28
        if estop:
            m.color.r, m.color.g, m.color.b = 0.95, 0.05, 0.05
            m.text = f"[ESTOP] BAT {pct:.0f}%"
        elif aligning:
            m.color.r, m.color.g, m.color.b = 0.10, 0.85, 0.90
            m.text = f"ALIGNING {pct:.0f}%"
        elif charging:
            m.color.r, m.color.g, m.color.b = 0.05, 0.65, 0.15
            m.text = f"CHG {pct:.0f}%"
        elif pct <= self.low_battery_threshold:
            m.color.r, m.color.g, m.color.b = 0.90, 0.08, 0.08
            m.text = f"BAT {pct:.0f}%"
        else:
            m.color.r, m.color.g, m.color.b = 0.95, 0.42, 0.02
            m.text = f"BAT {pct:.0f}%"
        m.color.a = 1.0
        self.marker_pub.publish(m)

    def _trigger_auto_dock(self, reason: str) -> None:
        with self._lock:
            self._dock_approach_active = True
        self.get_logger().warn(f"[BATTERY WATCHDOG] {reason} -> Sending robot to 'charging_dock'!")
        if not self.multimap_client.wait_for_server(timeout_sec=1.0):
            with self._lock:
                self._dock_dispatched = False
            return
        g = MultiMapNavigate.Goal()
        g.target_location = "charging_dock"
        self.multimap_client.send_goal_async(g)


def main():
    rclpy.init()
    node = BatteryDockManagerPy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
```

### Step 9.3: Update `CMakeLists.txt` with `battery_guard.cpp` & `battery_dock_manager`, Build & Verify

**Replace** `~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt` *(adding `src/battery_guard.cpp` to `multi_map_navigator`, plus `battery_dock_manager` C++ & Python executables)*:

```bash
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt
```

Paste and save:

```cmake
# ==============================================================================
# Milestone 9 — mobile_robot_multimap CMake Build Configuration
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# Builds wormhole_db_lib, multi_map_navigator (+ Door, Zone & BatteryGuard),
# battery_dock_manager, multi_map_client, wormhole_recorder, Python modules & assets.
# ==============================================================================

cmake_minimum_required(VERSION 3.8)
project(mobile_robot_multimap)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)
find_package(nav2_msgs REQUIRED)
find_package(mobile_robot_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(SQLite3 REQUIRED)

include_directories(include)

add_library(wormhole_db_lib
  src/wormhole_db.cpp
)
target_link_libraries(wormhole_db_lib
  SQLite::SQLite3
)

add_executable(multi_map_navigator
  src/multi_map_navigator.cpp
  src/door_manager.cpp
  src/zone_manager.cpp
  src/battery_guard.cpp
)
ament_target_dependencies(multi_map_navigator
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  interactive_markers
  nav2_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(multi_map_navigator
  wormhole_db_lib
)
target_compile_definitions(multi_map_navigator PRIVATE
  HAS_DOOR_MANAGER=1
  HAS_ZONE_MANAGER=1
  HAS_BATTERY_GUARD=1
)

add_executable(battery_dock_manager
  src/battery_dock_manager.cpp
)
ament_target_dependencies(battery_dock_manager
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  interactive_markers
  cv_bridge
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(battery_dock_manager
  ${OpenCV_LIBRARIES}
)

add_executable(multi_map_client
  src/multi_map_client.cpp
)
ament_target_dependencies(multi_map_client
  rclcpp
  rclcpp_action
  geometry_msgs
  mobile_robot_msgs
)

add_executable(wormhole_recorder
  src/wormhole_recorder.cpp
)
ament_target_dependencies(wormhole_recorder
  ament_index_cpp
  rclcpp
  geometry_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(wormhole_recorder
  wormhole_db_lib
  SQLite::SQLite3
)

install(TARGETS
  wormhole_db_lib
  multi_map_navigator
  battery_dock_manager
  multi_map_client
  wormhole_recorder
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY database launch config rviz maps worlds models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/multi_map_navigator.py
  scripts/battery_dock_manager.py
  scripts/send_multimap_goal.py
  scripts/wormhole_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
```

Build and verify Milestone 9 executables & services:
```bash
chmod +x ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/battery_dock_manager.py
python3 -m py_compile \
  ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/battery_guard.py \
  ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/scripts/battery_dock_manager.py && echo "Milestone 9 Python syntax OK"
```
```bash
cd ~/ros2_multimap_navigation_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mobile_robot_multimap --symlink-install --parallel-workers 2
source install/setup.bash
```
```bash
ls -1 ~/ros2_multimap_navigation_ws/install/mobile_robot_multimap/lib/mobile_robot_multimap/ | grep battery_dock_manager
```

**Quick Standalone Check (Confirm `battery_dock_manager` Services Before Full Sim):**
```bash
# Terminal 1: Start C++ battery_dock_manager (or battery_dock_manager.py)
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap battery_dock_manager
```
```bash
# Terminal 2: Verify battery services and telemetry topic
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service list -t | grep -E "set_battery|swap_battery|set_robot_mode|dock_now|precision_dock"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /battery_state
```
*(Press `Ctrl+C` in Terminal 1 before running full simulation bringup below.)*

### ⚡ MILESTONE 9 VERIFICATION — Battery Backup, Charging Report, AprilTag Docking & Force/Swap

#### 📊 Battery Pack Capacity, Drain Rates & Charging Timing Report (Default `100%` Pack)

| Parameter | Default Value | Exact Per-`100%` Math & Behavior |
| :--- | :---: | :--- |
| **`full_runtime_minutes`** *(active driving)* | **`7.0 min`** (`420 s`) | `100% / 420 s` = **`0.2381 %/s` (`14.29 %/min`)** whenever `robot_speed > 0.03 m/s`. At default `0.35 m/s`, one full `100%` charge gives **`147.0 m`** total driving range (or **`231.0 m`** at `0.55 m/s`). |
| **`idle_drain_factor`** *(standby)* | **`0.15`** (`15%` of active) | `0.2381 * 0.15` = **`0.0357 %/s` (`2.14 %/min`)** while stationary (`speed <= 0.03 m/s`) -> **`46.7 min`** full idle backup (`100% -> 0%`). |
| **`charge_time_seconds`** *(docking charge)* | **`30.0 s`** | `100% / 30 s` = **`3.333 %/s`** while seated inside `dock_radius` (`0.50 m`) at `charging_dock` (`5.25, -1.20` in `hall`) -> **`0% -> 100%` in 30 s**. |
| **`low_battery_threshold`** | **`15.0 %`** | At `<= 15.0%` (~`63 s` active runtime left), watchdog auto-dispatches return to `charging_dock` (unless `--force` is active). |
| **`dock_resume_threshold`** | **`95.0 %`** | After an automatic pre-trip/mid-trip battery detour, paused missions auto-resume at `>= 95.0%` (~`28.5 s` from `0%`, or `~24 s` from `15%`). |
| **`safety_margin_pct`** | **`5.0 %`** | Pre-trip planner estimates `(outbound_dist + return_to_dock_dist) / nominal_speed * drain_rate`: warns & detours if projected end battery `< 15%` or `< 5%`. |
| **Critical Depletion Cutoff** | **`<= 0.5 %`** | Mode becomes `DEPLETED`; `multi_map_navigator` pauses safely in place until `/swap_battery` (`100%`) or `/set_battery` restores power. |

> [!TIP]
> **All Parameters Above Are Dynamically Changeable at Launch OR Live While Running!**
> Example: Launch with a faster `2.0 min` test pack & `12.0 s` charge (`full_runtime_minutes:=2.0 charge_time_seconds:=12.0 initial_battery:=25.0`), OR tune both `multi_map_navigator` & `battery_dock_manager` live with `ros2 param set`:
> ```bash
> source /opt/ros/humble/setup.bash
> source ~/ros2_multimap_navigation_ws/install/setup.bash
> ros2 param set /battery_dock_manager full_runtime_minutes 3.0
> ros2 param set /battery_dock_manager charge_time_seconds 15.0
> ros2 param set /battery_dock_manager low_battery_threshold 20.0
> ros2 param set /multi_map_navigator full_runtime_minutes 3.0
> ros2 param set /multi_map_navigator charge_time_seconds 15.0
> ros2 param set /multi_map_navigator low_battery_threshold 20.0
> ros2 param set /multi_map_navigator dock_resume_threshold 90.0
> ```

#### Terminal 1 — Option A: Launch Gazebo Classic + C++ (default `use_cpp:=true`, normal `0.35 m/s` speed)
```bash
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=classic use_cpp:=true
```

#### Terminal 1 — Option B: Launch Ignition Gazebo + Python (`use_py:=true`, normal `0.35 m/s` speed)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_py:=true
```

#### Terminal 1 — Option C: Launch Modern Gazebo (Gz Sim) + C++ or Python
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_cpp:=true
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_py:=true
```

#### Terminal 2 — Send Semantic Location Goal (`master_bed`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client master_bed
```

#### Terminal 2 (Preempt Mid-Run Using Python Client) — Send Room Goal (`kitchen`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap send_multimap_goal.py kitchen
```

#### Terminal 3 — Live Tune `max_speed` Dynamic Parameter (`0.05..1.0 m/s`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param set /multi_map_navigator max_speed 0.55
```

#### Terminal 3 — Live Tune Battery Pack Runtime & Charge Speed Parameters
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param set /battery_dock_manager full_runtime_minutes 2.0
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param set /battery_dock_manager charge_time_seconds 15.0
```

#### Terminal 2 — Inject Low Battery (`10%`) & Force Long Goal (`--force`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_battery mobile_robot_msgs/srv/SetBattery "{percentage: 10.0}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client master_bed --force
```
```bash
# Python equivalent with --force:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap send_multimap_goal.py master_bed --force
```

#### Terminal 3 — Simulate `0%` Depletion (Robot Stops in Place) & Swap Battery to `100%` (Resumes!)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_battery mobile_robot_msgs/srv/SetBattery "{percentage: 0.0}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /swap_battery std_srvs/srv/Trigger "{}"
```

#### Terminal 3 — Trigger Precision Auto-Docking (`/dock_now` & Stage-2 `/precision_dock`)

**How Docking Works (Two-Stage + AprilTag 36h11 Vision Servo):**
1. **Stage 1 (Physical Cross-Room Nav2 Homing — Zero Teleporting):** Low battery (`<= 15%`), pre-trip drain warning, `/dock_now`, `/set_robot_mode "DOCKING"`, `multi_map_client charging_dock`, OR clicking the emerald `CHARGING DOCK` pad in RViz (**Nav2 Goal** OR **2D Goal Pose** from *any* room!) physically drives the robot across rooms to the AprilTag staging pose **`(4.70, -1.20, yaw=0.0)`** (`~1.04 m` straight in front of the dock tag).
2. **Stage 2 (Exclusive AprilTag `36h11` ID=0 Optical Visual Servo + TF2/LiDAR Alignment):** Once Stage-1 Nav2 stops (`twist_mux` releases `/cmd_vel_nav`), `multi_map_navigator` automatically calls `/precision_dock`. `battery_dock_manager` (`C++` & `Python`) locks onto `apriltag_36h11_id0.png` on `/camera/image_raw` (`cv_bridge` + OpenCV `DICT_APRILTAG_36h11`) together with `map -> base_footprint` TF2 centerline & yaw alignment (automatically backing out to `~0.45 m` if laterally misaligned near the tower, aligning `y = -1.20` and `yaw = 0.0`, and driving flush to `tx -> 0`, `tz -> 0.325 m`), with full TF2 + `/scan` fallback when occluded—turning the overhead marker `CYAN` (`ALIGNING XX%`) -> `GREEN` (`CHG XX%`) before reporting `Goal succeeded`!

> [!WARNING]
> **Never Teleport the Robot (`ign service ... set_pose`) While Navigation/AMCL Is Active:**
> Teleporting moves the Gazebo model without turning the wheels, so `/odom` stays at the old pose and causes RViz/AMCL to jump unpredictably! Always command the robot to drive physically (`RViz Nav2 Goal`, `multi_map_client charging_dock`, or `/dock_now`).

**RViz Cross-Room Clicking (`Nav2 Goal` & `2D Goal Pose`):**
- `bt_navigator` is remapped to `/bt_navigator/navigate_to_pose`, while `multi_map_navigator` (`C++` & `Python`) serves `/navigate_to_pose` + `/goal_pose`. Clicking **Nav2 Goal** anywhere in another room (or clicking `charging_dock` from `bedroom_3`!) automatically switches room maps through wormholes, drives there cleanly, and finishes with **`Goal succeeded`** in RViz.

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /dock_now std_srvs/srv/Trigger "{}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /precision_dock std_srvs/srv/Trigger "{}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_robot_mode mobile_robot_msgs/srv/SetRobotMode "{mode: 'EMERGENCY_STOP'}"
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service call /set_robot_mode mobile_robot_msgs/srv/SetRobotMode "{mode: 'CLEAR_ESTOP'}"
```

---

## <a id="milestone-10-multi-waypoint-patrol-tours-patrolrooms-schedules--diagnostic-commands"></a>Milestone 10: Multi-Waypoint Patrol Tours (`PatrolRooms`), Schedules & Diagnostic Commands

* **Package**: `mobile_robot_multimap`
* **Features**: `PatrolRooms` action server executing multi-room/location tours (`--patrol`) with configurable `--loops`, `--dwell`, `--return-dock`, `--schedule` repeating intervals, `--force` support, and full system inspection commands.

```mermaid
flowchart TD
    PatrolCLI["--patrol stop1 stop2 ... --loops N --dwell S --return-dock --schedule T"] --> PatrolSrv["PatrolRooms Action Server"]
    PatrolSrv --> WaypointLoop["Route Stop i -> Dwell S sec -> Battery Check"]
    WaypointLoop --> DockReturn["Optional Dock Return -> Wait Schedule Interval T"]
```

### Step 10.1a: Milestone 10 Patrol Architecture (`PatrolRooms` & `PatrolManager`)

`PatrolManager` (`patrol_manager.hpp` / `patrol_manager.cpp` / `mobile_robot_multimap/patrol_manager.py`) hosts the `/patrol_rooms` action server (`mobile_robot_msgs/action/PatrolRooms`), chaining multi-room stops across `loops`, `dwell_seconds`, `return_to_dock`, and `force_goal` (plus `--schedule <sec>` repeating patrols in `multi_map_client` and `send_multimap_goal.py`).

### Step 10.1b: Create C++ `PatrolManager` Header (`include/mobile_robot_multimap/patrol_manager.hpp`)

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/patrol_manager.hpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/include/mobile_robot_multimap/patrol_manager.hpp
```

Paste and save:

```cpp
/*
 * ================================================================================
 * Milestone 10 — C++ PatrolManager Header
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Multi-waypoint PatrolRooms action server supporting repeating loops,
 * per-stop dwell timers, --return-dock chaining, and goal preemption.
 * ================================================================================
 */

#pragma once

#include <memory>

#include "mobile_robot_msgs/action/patrol_rooms.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "mobile_robot_multimap/navigator_types.hpp"

namespace mobile_robot_multimap
{

/**
 * @brief Multi-waypoint PatrolRooms action server
 *        supporting loops, per-stop dwell time, --return-dock & preemption.
 */
class PatrolManager
{
public:
  using PatrolRooms = mobile_robot_msgs::action::PatrolRooms;
  using GoalHandlePatrol = rclcpp_action::ServerGoalHandle<PatrolRooms>;

  explicit PatrolManager(const NavigatorContext & ctx);

private:
  rclcpp_action::GoalResponse handlePatrolGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const PatrolRooms::Goal> goal);
  rclcpp_action::CancelResponse handlePatrolCancel(
    const std::shared_ptr<GoalHandlePatrol> goal_handle);
  void handlePatrolAccepted(const std::shared_ptr<GoalHandlePatrol> goal_handle);
  void executePatrol(const std::shared_ptr<GoalHandlePatrol> goal_handle);

  NavigatorContext ctx_;
  rclcpp_action::Server<PatrolRooms>::SharedPtr patrol_server_;
};

}  // namespace mobile_robot_multimap
```

### Step 10.1c: Create C++ `PatrolManager` Implementation (`src/patrol_manager.cpp`)

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/patrol_manager.cpp
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/src/patrol_manager.cpp
```

Paste and save:

```cpp
/*
 * ================================================================================
 * Milestone 10 — C++ PatrolManager Implementation
 * --------------------------------------------------------------------------------
 * Author & Maintainer: Rahul Ramasamy
 * GitHub: https://github.com/rahul-r-joshua
 * Portfolio: https://rahul-r-joshua.github.io/portfolio/
 * LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
 * Email: rahul.r.joshua123@gmail.com
 *
 * Workshop Edition for ROS 2 Mobile Robotics Workshop.
 * Executes multi-room PatrolRooms tours with configurable loops,
 * dwell_seconds delays, return_to_dock chaining, and clean cancellation.
 * ================================================================================
 */

#include "mobile_robot_multimap/patrol_manager.hpp"

#include <algorithm>
#include <chrono>
#include <thread>
#include <vector>

namespace mobile_robot_multimap
{

using namespace std::chrono_literals;

PatrolManager::PatrolManager(const NavigatorContext & ctx)
: ctx_(ctx)
{
  patrol_server_ = rclcpp_action::create_server<PatrolRooms>(
    ctx_.node,
    "patrol_rooms",
    std::bind(&PatrolManager::handlePatrolGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&PatrolManager::handlePatrolCancel, this, std::placeholders::_1),
    std::bind(&PatrolManager::handlePatrolAccepted, this, std::placeholders::_1));
}

rclcpp_action::GoalResponse PatrolManager::handlePatrolGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const PatrolRooms::Goal> goal)
{
  if (goal->targets.empty()) {
    RCLCPP_WARN(ctx_.node->get_logger(), "Rejecting PatrolRooms goal: empty targets list.");
    return rclcpp_action::GoalResponse::REJECT;
  }
  {
    std::lock_guard<std::mutex> lk(*ctx_.db_mtx);
    for (const auto & t : goal->targets) {
      if (!ctx_.db->getLocation(t).has_value() && !ctx_.db->getRoomInfo(t).has_value()) {
        RCLCPP_WARN(ctx_.node->get_logger(),
          "Rejecting PatrolRooms goal: unknown stop '%s'.", t.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
  }
  if (ctx_.is_goal_active()) {
    RCLCPP_INFO(ctx_.node->get_logger(),
      "[Preempt] New PatrolRooms goal received -> preempting active mission.");
    ctx_.set_preempt_requested(true);
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse PatrolManager::handlePatrolCancel(
  const std::shared_ptr<GoalHandlePatrol>)
{
  RCLCPP_INFO(ctx_.node->get_logger(), "Cancellation requested for PatrolRooms tour.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void PatrolManager::handlePatrolAccepted(const std::shared_ptr<GoalHandlePatrol> goal_handle)
{
  std::thread{std::bind(&PatrolManager::executePatrol, this, goal_handle)}.detach();
}

void PatrolManager::executePatrol(const std::shared_ptr<GoalHandlePatrol> goal_handle)
{
  std::lock_guard<std::mutex> worker_lk(ctx_.worker_mutex());
  ctx_.set_preempt_requested(false);

  struct ActiveGuard
  {
    NavigatorContext & ctx;
    explicit ActiveGuard(NavigatorContext & c) : ctx(c) { ctx.set_goal_active(true); }
    ~ActiveGuard() { ctx.set_goal_active(false); }
  } guard{ctx_};

  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<PatrolRooms::Result>();

  std::vector<std::string> sequence = goal->targets;
  if (goal->return_to_dock && (sequence.empty() || sequence.back() != "charging_dock")) {
    sequence.push_back("charging_dock");
  }

  bool force_param = false;
  ctx_.node->get_parameter("force_goal", force_param);
  const bool force_mode = goal->force_goal || force_param;
  const int total_loops = std::max(1, static_cast<int>(goal->loops));
  const int total_stops = static_cast<int>(sequence.size());
  int completed = 0;

  for (int loop_idx = 1; loop_idx <= total_loops; ++loop_idx) {
    for (int i = 0; i < total_stops; ++i) {
      const std::string & stop_name = sequence[i];
      std::string resolved_map, target_label, err;
      geometry_msgs::msg::PoseStamped resolved_pose;
      if (!ctx_.resolve_target(
          stop_name, "", geometry_msgs::msg::PoseStamped(),
          resolved_map, resolved_pose, target_label, err))
      {
        result->success = false;
        result->stops_completed = completed;
        result->final_map = ctx_.get_current_map();
        result->message = err;
        goal_handle->abort(result);
        return;
      }

      const bool skip_battery_check = (stop_name == "charging_dock");
      NavStatusCb status_cb =
        [this, goal_handle, i, total_stops, loop_idx, &stop_name](
        const std::string & st, float, float bat)
        {
          auto fb = std::make_shared<PatrolRooms::Feedback>();
          fb->current_index = i;
          fb->total_stops = total_stops;
          fb->current_loop = loop_idx;
          fb->current_target = stop_name;
          fb->current_map = ctx_.get_current_map();
          fb->status = st;
          fb->battery_percentage = bat;
          goal_handle->publish_feedback(fb);
        };
      NavCancelCheck is_canceled = [this, goal_handle]() {
        return goal_handle->is_canceling() || ctx_.is_preempt_requested();
      };

      RCLCPP_INFO(ctx_.node->get_logger(),
        "[PATROL] Loop %d/%d | Stop %d/%d: '%s'",
        loop_idx, total_loops, i + 1, total_stops, target_label.c_str());

      bool was_canceled = false;
      if (!ctx_.execute_navigation_task(
          resolved_map, resolved_pose, target_label, skip_battery_check, force_mode,
          status_cb, is_canceled, was_canceled, err))
      {
        result->success = false;
        result->stops_completed = completed;
        result->final_map = ctx_.get_current_map();
        if (goal_handle->is_canceling()) {
          result->message = "Patrol canceled.";
          goal_handle->canceled(result);
        } else if (was_canceled) {
          result->message = "Patrol preempted by new goal.";
          goal_handle->abort(result);
        } else {
          result->message = err;
          RCLCPP_ERROR(ctx_.node->get_logger(),
            "[PATROL] Failed at '%s': %s", stop_name.c_str(), err.c_str());
          goal_handle->abort(result);
        }
        return;
      }

      ++completed;
      if (goal->dwell_seconds > 0.0f && (i + 1 < total_stops || loop_idx < total_loops)) {
        const auto end_wait = std::chrono::steady_clock::now() +
          std::chrono::milliseconds(static_cast<int>(goal->dwell_seconds * 1000.0f));
        while (rclcpp::ok() && std::chrono::steady_clock::now() < end_wait) {
          if (is_canceled()) {
            result->success = false;
            result->stops_completed = completed;
            result->final_map = ctx_.get_current_map();
            if (goal_handle->is_canceling()) {
              result->message = "Patrol canceled during dwell.";
              goal_handle->canceled(result);
            } else {
              result->message = "Patrol preempted during dwell.";
              goal_handle->abort(result);
            }
            return;
          }
          status_cb("Dwelling at '" + stop_name + "'", 0.0f, ctx_.get_battery_pct());
          std::this_thread::sleep_for(100ms);
        }
      }
    }
  }

  result->success = true;
  result->stops_completed = completed;
  result->final_map = ctx_.get_current_map();
  result->message = "Completed patrol tour (" + std::to_string(completed) + " stops across " +
    std::to_string(total_loops) + " loop(s)).";
  RCLCPP_INFO(ctx_.node->get_logger(), "[PATROL] %s", result->message.c_str());
  goal_handle->succeed(result);
}

}  // namespace mobile_robot_multimap
```

### Step 10.1d: Create Python `PatrolManager` Module (`mobile_robot_multimap/patrol_manager.py`)

```bash
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/patrol_manager.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/patrol_manager.py
```

Paste and save:

```python
"""
================================================================================
Milestone 10 — Python PatrolManager Module
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Multi-waypoint PatrolRooms action server supporting loops,
per-stop dwell timers, return_to_dock chaining, and preemption.
================================================================================
"""

import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse

from mobile_robot_msgs.action import PatrolRooms


class PatrolManager:
    """Hosts the /patrol_rooms action server supporting loops, dwell & --return-dock."""

    def __init__(self, host):
        self.host = host
        self.patrol_server = ActionServer(
            host,
            PatrolRooms,
            "patrol_rooms",
            execute_callback=self.execute_patrol,
            goal_callback=self.handle_patrol_goal,
            cancel_callback=self.handle_patrol_cancel,
            callback_group=host.cb_group,
        )

    def handle_patrol_goal(self, goal_request: PatrolRooms.Goal) -> GoalResponse:
        if not goal_request.targets:
            self.host.get_logger().warn("Rejecting PatrolRooms goal: empty targets.")
            return GoalResponse.REJECT
        with self.host._db_lock:
            for t in goal_request.targets:
                if not self.host.db.get_location(t) and not self.host.db.get_room_info(t):
                    self.host.get_logger().warn(f"Rejecting PatrolRooms goal: unknown stop '{t}'.")
                    return GoalResponse.REJECT
        with self.host._state_lock:
            if self.host._goal_active:
                self.host._preempt_requested = True
                self.host.get_logger().warn("Preempting active navigation task for incoming PatrolRooms goal.")
        return GoalResponse.ACCEPT

    def handle_patrol_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def execute_patrol(self, goal_handle) -> PatrolRooms.Result:
        with self.host._worker_lock:
            with self.host._state_lock:
                self.host._goal_active = True
                self.host._preempt_requested = False
            try:
                return self._execute_patrol_impl(goal_handle)
            finally:
                if self.host.battery_guard is not None:
                    self.host.battery_guard.publish_force_override(False)
                with self.host._state_lock:
                    self.host._goal_active = False

    def _execute_patrol_impl(self, goal_handle) -> PatrolRooms.Result:
        goal = goal_handle.request
        result = PatrolRooms.Result()
        force_goal = bool(getattr(goal, "force_goal", False) or self.host.force_goal_param)
        if self.host.battery_guard is not None:
            self.host.battery_guard.publish_force_override(force_goal)
        sequence = list(goal.targets)
        if self.host.battery_guard is not None:
            self.host.battery_guard.publish_dock_approach(
                bool(len(sequence) > 0 and sequence[-1] == "charging_dock")
            )
        if goal.return_to_dock and (not sequence or sequence[-1] != "charging_dock"):
            sequence.append("charging_dock")

        total_loops = max(1, int(goal.loops))
        total_stops = len(sequence)
        completed = 0

        for loop_idx in range(1, total_loops + 1):
            for idx, stop_name in enumerate(sequence):
                ok, resolved_map, resolved_pose, target_label, err = self.host._resolve_target(
                    stop_name, "", PoseStamped()
                )
                if not ok:
                    result.success = False
                    result.stops_completed = completed
                    result.final_map = self.host.current_map
                    result.message = err
                    goal_handle.abort()
                    return result

                def status_cb(status_str: str, _dist: float, bat_pct: float, i=idx, lp=loop_idx, nm=stop_name):
                    fb = PatrolRooms.Feedback()
                    fb.current_index = i
                    fb.total_stops = total_stops
                    fb.current_loop = lp
                    fb.current_target = nm
                    fb.current_map = self.host.current_map
                    fb.status = status_str
                    fb.battery_percentage = float(bat_pct)
                    goal_handle.publish_feedback(fb)

                self.host.get_logger().info(
                    f"[PATROL] Loop {loop_idx}/{total_loops} | Stop {idx + 1}/{total_stops}: '{target_label}'"
                )
                ok, canceled, err = self.host._execute_navigation_task(
                    resolved_map, resolved_pose, target_label, (stop_name == "charging_dock"),
                    force_goal, status_cb, lambda: goal_handle.is_cancel_requested or self.host._preempt_requested
                )
                if not ok:
                    result.success = False
                    result.stops_completed = completed
                    result.final_map = self.host.current_map
                    if canceled:
                        if goal_handle.is_cancel_requested:
                            result.message = "Patrol canceled."
                            goal_handle.canceled()
                        else:
                            result.message = "Patrol preempted by new goal."
                            goal_handle.abort()
                    else:
                        result.message = err
                        self.host.get_logger().error(f"[PATROL] Failed at '{stop_name}': {err}")
                        goal_handle.abort()
                    return result

                completed += 1
                if goal.dwell_seconds > 0.0 and (idx + 1 < total_stops or loop_idx < total_loops):
                    end_wait = time.monotonic() + float(goal.dwell_seconds)
                    while rclpy.ok() and time.monotonic() < end_wait:
                        if goal_handle.is_cancel_requested or self.host._preempt_requested:
                            result.success = False
                            result.stops_completed = completed
                            result.final_map = self.host.current_map
                            if goal_handle.is_cancel_requested:
                                result.message = "Patrol canceled during dwell."
                                goal_handle.canceled()
                            else:
                                result.message = "Patrol preempted during dwell."
                                goal_handle.abort()
                            return result
                        status_cb(f"Dwelling at '{stop_name}'", 0.0, self.host._current_battery_pct())
                        time.sleep(0.1)

        result.success = True
        result.stops_completed = completed
        result.final_map = self.host.current_map
        result.message = f"Completed patrol tour ({completed} stops across {total_loops} loop(s))."
        self.host.get_logger().info(f"[PATROL] {result.message}")
        goal_handle.succeed()
        return result
```

### Step 10.2: Update `CMakeLists.txt` with `src/patrol_manager.cpp`, Build & Verify `/patrol_rooms`

**Replace** `~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt` *(adding `src/patrol_manager.cpp` inside `add_executable(multi_map_navigator ...)` — complete final package `CMakeLists.txt`)*:

```bash
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/CMakeLists.txt
```

Paste and save:

```cmake
# ==============================================================================
# Milestone 10 (Final) — mobile_robot_multimap CMake Build Configuration
# ------------------------------------------------------------------------------
# Author & Maintainer: Rahul Ramasamy
# GitHub: https://github.com/rahul-r-joshua
# Portfolio: https://rahul-r-joshua.github.io/portfolio/
# LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
# Email: rahul.r.joshua123@gmail.com
#
# Workshop Edition for ROS 2 Mobile Robotics Workshop.
# Builds wormhole_db_lib, multi_map_navigator (Door, Zone, BatteryGuard & Patrol),
# battery_dock_manager, multi_map_client, wormhole_recorder, Python modules & assets.
# ==============================================================================

cmake_minimum_required(VERSION 3.8)
project(mobile_robot_multimap)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)
find_package(nav2_msgs REQUIRED)
find_package(mobile_robot_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(SQLite3 REQUIRED)

include_directories(include)

add_library(wormhole_db_lib
  src/wormhole_db.cpp
)
target_link_libraries(wormhole_db_lib
  SQLite::SQLite3
)

add_executable(multi_map_navigator
  src/multi_map_navigator.cpp
  src/door_manager.cpp
  src/zone_manager.cpp
  src/battery_guard.cpp
  src/patrol_manager.cpp
)
ament_target_dependencies(multi_map_navigator
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  interactive_markers
  nav2_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(multi_map_navigator
  wormhole_db_lib
)
target_compile_definitions(multi_map_navigator PRIVATE
  HAS_DOOR_MANAGER=1
  HAS_ZONE_MANAGER=1
  HAS_BATTERY_GUARD=1
  HAS_PATROL_MANAGER=1
)

add_executable(battery_dock_manager
  src/battery_dock_manager.cpp
)
ament_target_dependencies(battery_dock_manager
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  interactive_markers
  cv_bridge
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(battery_dock_manager
  ${OpenCV_LIBRARIES}
)

add_executable(multi_map_client
  src/multi_map_client.cpp
)
ament_target_dependencies(multi_map_client
  rclcpp
  rclcpp_action
  geometry_msgs
  mobile_robot_msgs
)

add_executable(wormhole_recorder
  src/wormhole_recorder.cpp
)
ament_target_dependencies(wormhole_recorder
  ament_index_cpp
  rclcpp
  geometry_msgs
  mobile_robot_msgs
  tf2
  tf2_ros
)
target_link_libraries(wormhole_recorder
  wormhole_db_lib
  SQLite::SQLite3
)

install(TARGETS
  wormhole_db_lib
  multi_map_navigator
  battery_dock_manager
  multi_map_client
  wormhole_recorder
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY database launch config rviz maps worlds models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/multi_map_navigator.py
  scripts/battery_dock_manager.py
  scripts/send_multimap_goal.py
  scripts/wormhole_recorder.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
```

Build and verify Python syntax:
```bash
cd ~/ros2_multimap_navigation_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select mobile_robot_msgs mobile_robot_multimap --symlink-install --parallel-workers 2
source install/setup.bash
```
```bash
python3 -m py_compile ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/mobile_robot_multimap/patrol_manager.py && echo "Milestone 10 PatrolManager Python syntax OK"
```

**Quick Standalone Check (Confirm `/patrol_rooms` Action Server Before Full Sim):**
```bash
# Terminal 1: Start C++ multi_map_navigator (or multi_map_navigator.py)
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_navigator --ros-args \
  -p database_path:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db \
  -p maps_directory:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/maps
```
```bash
# Terminal 2: Verify /patrol_rooms action server and goal validation
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 action list -t | grep patrol_rooms
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client --patrol unknown_room
```
*(Expect `Goal rejected` on `unknown_room`. Press `Ctrl+C` in Terminal 1 before running Step 10.3 full simulation bringup.)*

### Step 10.3: Terminal 1 — Launch Simulator Bringup First

```bash
# Option A — Gazebo Classic + C++:
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=classic use_cpp:=true
```
```bash
# Option B — Ignition Gazebo Fortress + Python:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_py:=true
```
```bash
# Option C — Modern Gazebo (Gz Sim) + C++:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_cpp:=true
```

### ⚡ MILESTONE 10 VERIFICATION — Terminal 2 Patrol Runs & Diagnostics

#### Terminal 2 — C++ Sequential Patrol Tour (Returns to Dock)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client --patrol hall kitchen dining_room bedroom_3 bedroom_2 --return-dock
```

#### Terminal 2 (Alternative) — Python Scheduled Patrol Tour (2 Loops, 2s Dwell, Every 60s)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap send_multimap_goal.py --patrol hall bathroom bedroom_1 --loops 2 --dwell 2.0 --return-dock --schedule 60
```

### 🔍 System Inspection & Diagnostic Commands (All Available Checks)

#### Check AprilTag 36h11 Detection & RViz Cross-Room Nav2 Goal
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /apriltag_dock_detected
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /apriltag_dock_pose
```

#### Check Active ROS 2 Nodes, Actions & Services
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 node list
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 action list -t
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 service list -t | grep -E "wormhole|probe_door|zone|battery|dock|load_map|set_parameters"
```

#### Monitor Live Active Room, Battery State, Speed Parameters & Door PointCloud
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo /current_map
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /battery_state
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /battery_status_text
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param get /controller_server FollowPath.desired_linear_vel
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 param get /diff_drive_controller linear.x.max_velocity
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /robot_status
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /closed_doors_cloud
```
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /zone_obstacles_cloud
```
```bash
# Steady-state /wormhole_markers publishes at 1 Hz (10 Hz while doors animate):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 topic echo --once /wormhole_markers | head -n 20
```

#### Emergency Clean Cleanup of Gazebo & ROS 2 Processes (If a Session Stalls)
```bash
for proc in gzserver gzclient ign ruby rviz2 multi_map_navigator multi_map_navigator.py battery_dock_manager battery_dock_manager.py controller_server planner_server bt_navigator amcl map_server parameter_bridge twist_relay twist_mux joy_node teleop_node safety_zone_controller; do pkill -KILL -f "$proc" 2>/dev/null || true; done
```

---

## <a id="milestone-11-real-physical-robot-hardware-deployment-raspberry-pi-rplidar-usb-camera--remote-rviz2"></a>Milestone 11: Real Physical Robot Hardware Deployment (Raspberry Pi, RPLiDAR, USB Camera & Remote RViz2)

* **Package**: `mobile_robot_multimap` & `mobile_robot_bringup`
* **Features**: Dedicated headless `hardware_multimap_navigation.launch.py` (`use_sim_time:=false`) with `real_robot.launch.py` base drivers, udev USB rules, optional single-command sensor flags (`launch_lidar`, `lidar_model:=rplidar|ydlidar`, `launch_camera`), and Wi-Fi `ROS_DOMAIN_ID=42` remote PC RViz2 + teleop.

```mermaid
flowchart TD
    PiNode["Raspberry Pi 4/5 (hardware_multimap_navigation.launch.py)"] --> Sensors["MCU (/dev/robot_mcu) + LiDAR + USB Camera"]
    PiNode --> NavCore["AMCL + Nav2 + multi_map_navigator (use_sim_time:=false)"]
    NavCore <-->|"Wi-Fi DDS (ROS_DOMAIN_ID=42)"| RemotePC["Remote Laptop (rviz2 + CLI Goal Clients)"]
```

Once your simulated stack is validated in **Milestones 1–10**, deploy the **exact same Workshop 4 architecture** onto your **physical onboard Raspberry Pi 4/5** (Arduino/ESP32 motor+IMU controller + 2D RPLiDAR/YDLidar + USB Camera).

> [!IMPORTANT]
> **Critical Concept: Renaming Room Labels (`--label`) vs. Mapping Your Real House!**
> - Changing a room's `--label` in `wormholes.db` **only renames the floating text banner in RViz** — the robot still expects the wall geometry saved in `maps/<room>_map.yaml`!
> - **For Simulation Testing / Bench Demo:** Keeping the 8 room names works out of the box with `maps/*.yaml`.
> - **For Driving in Your Real Physical House / Lab:**
>   1. Map each real room with `slam.launch.py use_sim_time:=false` (**Step 2.3**) and save your real `<room>_map.yaml` + `.pgm` files into `mobile_robot_multimap/maps/`.
>   2. Record your real rooms, doorway wormholes, semantic locations, and `NO_GO`/`SLOW_ZONE` polygons in `wormholes.db` using `wormhole_recorder` (**Milestone 3 & Milestone 8**).

```mermaid
graph LR
    PI["🍓 Raspberry Pi 4/5 (On Robot)\nhardware_multimap_navigation.launch.py\n(serial_bridge + diff_drive + RPLiDAR + AMCL + Nav2 + multi_map_navigator)"] <-->|"DDS / Wi-Fi\nROS_DOMAIN_ID=42"| PC["💻 Workstation Laptop\nrviz2 + multi_map_client\n/probe_door & /set_zone"]
```

### Step 11.1: Raspberry Pi 4/5 Onboard Computer Hardware & OS Setup

1. **Operating System & ROS 2:** Flash **Ubuntu Server 22.04 LTS (64-bit ARM64)** via Raspberry Pi Imager and install **ROS 2 Humble** (`ros-humble-ros-base` or `ros-humble-desktop`).
2. **Enable Hardware UART, I2C, SPI & Camera (`/boot/firmware/config.txt`):**
```bash
sudo nano /boot/firmware/config.txt
```
Add at the bottom of `/boot/firmware/config.txt` (save with `Ctrl+O`, `Enter`, `Ctrl+X`):
```ini
# Enable Hardware UART, I2C, and High-Speed SPI
enable_uart=1
dtparam=i2c_arm=on
dtparam=spi=on

# Increase USB Bus Current Output for LiDAR and Microcontrollers (Pi 4/5)
max_usb_current=1

# Enable Camera Interface (legacy Pi 4 CSI ribbon camera only; omit start_x/gpu_mem for USB v4l2_camera or Pi 5)
camera_auto_detect=1
start_x=1
gpu_mem=128
```
Disable Linux serial console login so hardware UART is free for your microcontroller:
```bash
sudo systemctl stop serial-getty@ttyS0.service && sudo systemctl disable serial-getty@ttyS0.service
```
3. **Create Persistent USB Device Symlinks (`/etc/udev/rules.d/99-robot-hardware.rules`):**
   Prevents Linux from swapping `/dev/ttyUSB0` and `/dev/ttyUSB1` on reboot:
> [!WARNING]
> **CP210x Collision Warning (`10c4:ea60`):** Both ESP32 boards and RPLiDAR A1/A2/C1 often use Silicon Labs CP210x (`10c4:ea60`). Without `ATTRS{serial}` on the MCU `10c4:ea60` rule, plugging in a CP210x RPLiDAR matches **both** rules and binds `/dev/robot_mcu` AND `/dev/rplidar` to the same LiDAR! Check each device's serial with `udevadm info -a -n /dev/ttyUSB0 | grep -m1 '{serial}'` and set `ATTRS{serial}=="<your_serial>"` on both `10c4:ea60` rules (or keep the MCU `10c4:ea60` line commented out if your MCU uses CH340 `1a86:7523` / Arduino `2341:0043`).
```bash
sudo nano /etc/udev/rules.d/99-robot-hardware.rules
```
```udev
# Arduino Uno / Nano / ESP32 (CH340 / FTDI / CP210x) -> /dev/robot_mcu
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE="0666", SYMLINK+="robot_mcu"
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="0043", MODE="0666", SYMLINK+="robot_mcu"
# Uncomment and set your ESP32's exact serial ONLY if both MCU and LiDAR use CP210x (10c4:ea60):
# SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="YOUR_MCU_SERIAL", MODE="0666", SYMLINK+="robot_mcu"

# RPLiDAR A1 / A2 / C1 -> /dev/rplidar
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0001", MODE="0666", SYMLINK+="rplidar"
SUBSYSTEM=="tty", KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", MODE="0666", SYMLINK+="rplidar"
```
```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```
4. **USB Serial `1 ms` Low-Latency Optimization (`/etc/udev/rules.d/99-usb-low-latency.rules`):**
```bash
sudo nano /etc/udev/rules.d/99-usb-low-latency.rules
```
```udev
ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"
ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="cp210x", ATTR{latency_timer}="1"
ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ch341", ATTR{latency_timer}="1"
```
```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```
5. **Grant Serial Group Permissions (`dialout`) & Optional AprilTag Printout + BMS Feed:**
```bash
sudo usermod -a -G dialout $USER
```
*(Log out and log back in once after `usermod`. Optionally mount a printed **AprilTag `36h11` ID=0** `14.06 cm` black border on your physical dock tower, and publish real pack voltage `%` into `/set_battery` at `~1 Hz`.)*

### Step 11.2: Create Dedicated Hardware Bringup Launcher (`launch/hardware_multimap_navigation.launch.py`)

Uses `use_sim_time:=false`, includes `mobile_robot_bringup/launch/real_robot.launch.py` (`serial_hardware_bridge.py`, `diff_drive_controller_cpp`, `twist_mux`, `safety_zone_controller`), starts `map_server` + `AMCL` + `Nav2` (`door_barrier_layer` + `keepout_zones`), and launches `multi_map_navigator` & `battery_dock_manager` (`use_cpp:=true` or `use_py:=true`):

```bash
mkdir -p ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/launch
touch ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/launch/hardware_multimap_navigation.launch.py
gedit ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/launch/hardware_multimap_navigation.launch.py
```

Paste and save:

```python
#!/usr/bin/env python3
"""
================================================================================
Workshop 4 Hardware Master Launch File: Real Robot Multi-Map Navigation (Pi / Edge)
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Runs the Workshop 4 stack with use_sim_time:=false on physical hardware:
  - Optional mobile_robot_bringup real_robot.launch.py (serial bridge, diff_drive, URDF, twist_mux)
  - map_server + AMCL (multimap_amcl.yaml)
  - Nav2 (multimap_nav2_params.yaml with door_barrier_layer & keepout_zones)
  - multi_map_navigator + battery_dock_manager (C++ default or Python)
================================================================================
"""

import os
import sqlite3
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _lookup_room_map(db_path: str, room_name: str) -> str:
    conn = sqlite3.connect(db_path)
    cur = conn.cursor()
    cur.execute("SELECT map_yaml FROM rooms WHERE name = ? LIMIT 1;", (room_name,))
    row = cur.fetchone()
    conn.close()
    return row[0] if row else f"{room_name}_map.yaml"


def launch_setup(context, *args, **kwargs):
    pkg_loc = get_package_share_directory('mobile_robot_localization')
    pkg_nav = get_package_share_directory('mobile_robot_navigation')
    pkg_bringup = get_package_share_directory('mobile_robot_bringup')
    pkg_multimap = get_package_share_directory('mobile_robot_multimap')

    initial_map = context.perform_substitution(LaunchConfiguration('initial_map')).strip()
    include_base = context.perform_substitution(LaunchConfiguration('include_base')).strip().lower() in ('true', '1', 'yes')
    launch_lidar = context.perform_substitution(LaunchConfiguration('launch_lidar')).strip().lower() in ('true', '1', 'yes')
    lidar_model = context.perform_substitution(LaunchConfiguration('lidar_model')).strip().lower()
    lidar_port = context.perform_substitution(LaunchConfiguration('lidar_port')).strip()
    launch_camera = context.perform_substitution(LaunchConfiguration('launch_camera')).strip().lower() in ('true', '1', 'yes')
    video_device = context.perform_substitution(LaunchConfiguration('video_device')).strip()
    use_rviz = context.perform_substitution(LaunchConfiguration('use_rviz')).strip().lower() in ('true', '1', 'yes')
    port = context.perform_substitution(LaunchConfiguration('port')).strip()
    baudrate = context.perform_substitution(LaunchConfiguration('baudrate')).strip()

    use_py = context.perform_substitution(LaunchConfiguration('use_py')).strip().lower()
    use_cpp = context.perform_substitution(LaunchConfiguration('use_cpp')).strip().lower()
    lang = context.perform_substitution(LaunchConfiguration('lang')).strip().lower()
    run_python = (use_py in ('true', '1', 'yes')) or (use_cpp in ('false', '0', 'no')) or (lang in ('py', 'python'))

    nav_exec = 'multi_map_navigator.py' if run_python else 'multi_map_navigator'
    bat_exec = 'battery_dock_manager.py' if run_python else 'battery_dock_manager'

    full_runtime_minutes = float(context.perform_substitution(LaunchConfiguration('full_runtime_minutes')))
    charge_time_seconds = float(context.perform_substitution(LaunchConfiguration('charge_time_seconds')))
    low_battery_threshold = float(context.perform_substitution(LaunchConfiguration('low_battery_threshold')))
    dock_resume_threshold = float(context.perform_substitution(LaunchConfiguration('dock_resume_threshold')))
    initial_battery = float(context.perform_substitution(LaunchConfiguration('initial_battery')))
    max_speed = float(context.perform_substitution(LaunchConfiguration('max_speed')))
    reset_doors = context.perform_substitution(LaunchConfiguration('reset_doors_on_startup')).strip().lower() in ('true', '1', 'yes')
    reset_zones = context.perform_substitution(LaunchConfiguration('reset_zones_on_startup')).strip().lower() in ('true', '1', 'yes')

    db_path = os.path.join(pkg_multimap, 'database', 'wormholes.db')
    maps_dir = os.path.join(pkg_multimap, 'maps')
    full_map_yaml = os.path.join(maps_dir, _lookup_room_map(db_path, initial_map))

    nav_params_path = os.path.join(pkg_multimap, 'config', 'multimap_nav2_params.yaml')
    amcl_config_path = os.path.join(pkg_multimap, 'config', 'multimap_amcl.yaml')
    rviz_config_path = os.path.join(pkg_multimap, 'rviz', 'multimap_navigation.rviz')
    bt_xml_path = os.path.join(pkg_nav, 'behavior_tree', 'simple_navigation_w_replanning_and_recoveries.xml')
    if not os.path.exists(bt_xml_path):
        bt_xml_path = '/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml'

    configured_params = RewrittenYaml(
        source_file=nav_params_path,
        root_key='',
        param_rewrites={
            'use_sim_time': 'false',
            'autostart': 'true',
            'default_nav_to_pose_bt_xml': bt_xml_path,
            'default_bt_xml_filename': bt_xml_path,
        },
        convert_types=True,
    )

    actions = [SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1')]

    if include_base:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_bringup, 'launch', 'real_robot.launch.py')),
                launch_arguments={
                    'port': port,
                    'baudrate': baudrate,
                    'use_cpp': 'false' if run_python else 'true',
                    'launch_rviz': 'false',
                }.items(),
            )
        )

    if launch_lidar:
        if lidar_model == 'ydlidar':
            pkg_lidar = get_package_share_directory('ydlidar_ros2_driver')
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_lidar, 'launch', 'ydlidar_launch.py'))
                )
            )
        else:
            pkg_lidar = get_package_share_directory('rplidar_ros')
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_lidar, 'launch', 'rplidar_a1_launch.py')),
                    launch_arguments={
                        'serial_port': lidar_port,
                        'frame_id': 'lidar_link',
                    }.items(),
                )
            )

    if launch_camera:
        actions.append(
            Node(
                package='v4l2_camera',
                executable='v4l2_camera_node',
                name='v4l2_camera',
                output='screen',
                parameters=[{
                    'video_device': video_device,
                    'camera_frame_id': 'camera_optical_link',
                }],
                remappings=[
                    ('/image_raw', '/camera/image_raw'),
                    ('/camera_info', '/camera/camera_info'),
                ],
            )
        )

    actions.append(
        TimerAction(
            period=2.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_loc, 'launch', 'global_localization.launch.py')),
                    launch_arguments={
                        'use_sim_time': 'false',
                        'map': full_map_yaml,
                        'amcl_config': amcl_config_path,
                        'autostart': 'true',
                    }.items(),
                )
            ],
        )
    )

    nav_remaps = [('/cmd_vel', '/cmd_vel_nav')]
    actions.append(
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='nav2_controller', executable='controller_server', name='controller_server',
                    output='screen', parameters=[configured_params], remappings=nav_remaps,
                ),
                Node(
                    package='nav2_planner', executable='planner_server', name='planner_server',
                    output='screen', parameters=[configured_params], remappings=nav_remaps,
                ),
                Node(
                    package='nav2_behaviors', executable='behavior_server', name='behavior_server',
                    output='screen', parameters=[configured_params], remappings=nav_remaps,
                ),
                Node(
                    package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
                    output='screen', parameters=[configured_params],
                    remappings=nav_remaps + [
                        ('/goal_pose', '/bt_navigator/goal_pose_unused'),
                        ('/navigate_to_pose/_action/send_goal', '/bt_navigator/navigate_to_pose/_action/send_goal'),
                        ('/navigate_to_pose/_action/cancel_goal', '/bt_navigator/navigate_to_pose/_action/cancel_goal'),
                        ('/navigate_to_pose/_action/get_result', '/bt_navigator/navigate_to_pose/_action/get_result'),
                        ('/navigate_to_pose/_action/feedback', '/bt_navigator/navigate_to_pose/_action/feedback'),
                        ('/navigate_to_pose/_action/status', '/bt_navigator/navigate_to_pose/_action/status'),
                    ],
                ),
                Node(
                    package='nav2_waypoint_follower', executable='waypoint_follower', name='waypoint_follower',
                    output='screen', parameters=[configured_params], remappings=nav_remaps,
                ),
                Node(
                    package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                    output='screen',
                    parameters=[
                        {'use_sim_time': False},
                        {'autostart': True},
                        {'node_names': ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower']},
                        {'bond_timeout': 10.0},
                        {'attempt_respawn_reconnection': True},
                    ],
                ),
            ],
        )
    )

    actions.append(
        TimerAction(
            period=4.0,
            actions=[
                Node(
                    package='mobile_robot_multimap', executable=nav_exec, name='multi_map_navigator',
                    output='screen',
                    parameters=[{
                        'use_sim_time': False,
                        'database_path': db_path,
                        'maps_directory': maps_dir,
                        'initial_map': initial_map,
                        'full_runtime_minutes': full_runtime_minutes,
                        'charge_time_seconds': charge_time_seconds,
                        'low_battery_threshold': low_battery_threshold,
                        'dock_resume_threshold': dock_resume_threshold,
                        'max_speed': max_speed,
                        'reset_doors_on_startup': reset_doors,
                        'reset_zones_on_startup': reset_zones,
                        'bt_nav_action_name': '/bt_navigator/navigate_to_pose',
                    }],
                ),
                Node(
                    package='mobile_robot_multimap', executable=bat_exec, name='battery_dock_manager',
                    output='screen',
                    parameters=[{
                        'use_sim_time': False,
                        'full_runtime_minutes': full_runtime_minutes,
                        'charge_time_seconds': charge_time_seconds,
                        'low_battery_threshold': low_battery_threshold,
                        'battery_percentage': initial_battery,
                    }],
                ),
            ],
        )
    )

    if use_rviz:
        actions.append(
            TimerAction(
                period=5.0,
                actions=[
                    Node(
                        package='rviz2', executable='rviz2', name='rviz2',
                        output='screen', arguments=['-d', rviz_config_path],
                        parameters=[{'use_sim_time': False}],
                        additional_env={'QT_QPA_PLATFORM': 'xcb'},
                        respawn=True,
                        respawn_delay=2.0,
                    )
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('initial_map', default_value='hall', description='Starting room name in wormholes.db'),
        DeclareLaunchArgument('include_base', default_value='true', description='Include real_robot.launch.py base drivers'),
        DeclareLaunchArgument('launch_lidar', default_value='false', description='Optionally start 2D LiDAR driver node'),
        DeclareLaunchArgument('lidar_model', default_value='rplidar', description='LiDAR driver model: rplidar or ydlidar'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar', description='LiDAR serial port (/dev/rplidar or /dev/ttyUSB1)'),
        DeclareLaunchArgument('launch_camera', default_value='false', description='Optionally start v4l2_camera node for AprilTag docking'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0', description='USB/CSI camera video device path'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0', description='Arduino/ESP32 serial port'),
        DeclareLaunchArgument('baudrate', default_value='115200', description='Serial baud rate'),
        DeclareLaunchArgument('use_rviz', default_value='false', description='Launch RViz2 (false on headless Raspberry Pi)'),
        DeclareLaunchArgument('use_cpp', default_value='true', description='Use C++ multi_map_navigator & battery_dock_manager'),
        DeclareLaunchArgument('use_py', default_value='false', description='Set true to use Python rclpy implementations'),
        DeclareLaunchArgument('lang', default_value='', description='Optional alias: cpp or py'),
        DeclareLaunchArgument('full_runtime_minutes', default_value='7.0'),
        DeclareLaunchArgument('charge_time_seconds', default_value='30.0'),
        DeclareLaunchArgument('low_battery_threshold', default_value='15.0'),
        DeclareLaunchArgument('dock_resume_threshold', default_value='95.0'),
        DeclareLaunchArgument('initial_battery', default_value='100.0'),
        DeclareLaunchArgument('max_speed', default_value='0.35'),
        DeclareLaunchArgument('reset_doors_on_startup', default_value='true'),
        DeclareLaunchArgument('reset_zones_on_startup', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
```

**Install the new launch file locally before testing or deploying:**
```bash
cd ~/ros2_multimap_navigation_ws && source /opt/ros/humble/setup.bash && colcon build --packages-select mobile_robot_multimap --symlink-install --parallel-workers 2
source ~/ros2_multimap_navigation_ws/install/setup.bash
```
*(Run this `colcon build` right after creating `hardware_multimap_navigation.launch.py` so `ros2 launch mobile_robot_multimap hardware_multimap_navigation.launch.py ...` finds it on your local PC as well as on the Pi.)*

### Step 11.3: Deploy Workspace Code from Development PC to Raspberry Pi (`scp` / `rsync` + Build)

1. **Find Raspberry Pi IP on the same Wi-Fi network:**
```bash
# Run on the Raspberry Pi:
hostname -I
```
*(Or test from your PC: `ping raspberrypi.local` — replace `192.168.1.150` below with your Pi's IP.)*

2. **Create workspace directory on the Raspberry Pi & sync `src/` cleanly:**
```bash
ssh ubuntu@192.168.1.150 "mkdir -p ~/ros2_multimap_navigation_ws/src"
```
```bash
# Transfer source packages cleanly (skips build/install/log folders):
rsync -avz --delete --exclude 'build' --exclude 'install' --exclude 'log' ~/ros2_multimap_navigation_ws/ ubuntu@192.168.1.150:~/ros2_multimap_navigation_ws/
```

3. **SSH into the Raspberry Pi, Install Dependencies & Build (`colcon build`):**
```bash
ssh ubuntu@192.168.1.150
```
```bash
cd ~/ros2_multimap_navigation_ws && source /opt/ros/humble/setup.bash && rosdep install --from-paths src --ignore-src -r -y
```
```bash
cd ~/ros2_multimap_navigation_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install --parallel-workers 2
```

4. **Match `ROS_DOMAIN_ID=42` on BOTH Raspberry Pi and Remote Workstation PC:**
```bash
echo "export ROS_DOMAIN_ID=42" >> ~/.bashrc && source ~/.bashrc
```
*(Ensure NTP time sync is enabled on both machines via `timedatectl` so TF frames match without clock skew.)*

### ⚡ MILESTONE 11 VERIFICATION — Running on the Physical Robot

> [!IMPORTANT]
> **Beginner Rule:** In **every new terminal tab** (Raspberry Pi SSH or Remote PC), always source both setups before running commands:
> `source /opt/ros/humble/setup.bash && source ~/ros2_multimap_navigation_ws/install/setup.bash`

#### Raspberry Pi Terminal 1 — Launch Multi-Map Hardware Stack (`C++` or `Python`)
*(Option A starts base drivers + AMCL + Nav2 + `multi_map_navigator` + `battery_dock_manager` together; use `port:=/dev/robot_mcu` or `port:=/dev/ttyUSB0`, and `initial_map:=<your_room>`.)*
```bash
# Hardware + C++ navigator/dock manager (default):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap hardware_multimap_navigation.launch.py use_cpp:=true port:=/dev/ttyUSB0 baudrate:=115200 use_rviz:=false
```
```bash
# Hardware + Python navigator/dock manager:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap hardware_multimap_navigation.launch.py use_py:=true port:=/dev/ttyUSB0 baudrate:=115200 use_rviz:=false
```
```bash
# One-command full Raspberry Pi launch WITH RPLiDAR + USB Camera started together:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap hardware_multimap_navigation.launch.py use_cpp:=true port:=/dev/robot_mcu launch_lidar:=true lidar_model:=rplidar lidar_port:=/dev/rplidar launch_camera:=true video_device:=/dev/video0 use_rviz:=false
```
*(Pass `initial_map:=<your_room>` if not starting in `hall`, `lidar_model:=ydlidar` for YDLidar, or leave `launch_lidar:=false` if launching sensors in separate terminals below.)*

#### Raspberry Pi Terminal 2 — Launch 2D LiDAR Driver (`/scan` -> `lidar_link`)
```bash
# Option A — RPLiDAR (A1 / A2 / C1):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch rplidar_ros rplidar_a1_launch.py serial_port:=/dev/ttyUSB1 frame_id:=lidar_link
```
```bash
# Option B — YDLidar (X4 / G4 / T-mini):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch ydlidar_ros2_driver ydlidar_launch.py
```
*(Optional hardware apt packages on the Raspberry Pi: `sudo apt-get install -y ros-humble-rplidar-ros ros-humble-v4l2-camera ros-humble-ydlidar-ros2-driver` — also included in `OPTIONAL_HARDWARE_APT` inside `scripts/install_dependencies.sh`.)*

#### Raspberry Pi Terminal 3 — Launch USB / CSI Camera Driver (for AprilTag `36h11` Precision Docking)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:=/dev/video0 -r /image_raw:=/camera/image_raw -r /camera_info:=/camera/camera_info
```

#### Decoupled Alternative (Debugging Base & Navigation Separately on Raspberry Pi)
```bash
# Pi Terminal A — Base Kinematics, URDF & Serial Bridge only:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_bringup real_robot.launch.py port:=/dev/ttyUSB0 baudrate:=115200 launch_rviz:=false
```
```bash
# Pi Terminal B — Multi-Map Navigation Stack without base drivers:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap hardware_multimap_navigation.launch.py include_base:=false use_rviz:=false
```

#### Remote Workstation PC — Live RViz2 Visualization & Cross-Room Goal Dispatch (`C++` & `Python`)
```bash
# PC Terminal 1 — Launch Workshop 4 RViz2 HUD over Wi-Fi:
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run rviz2 rviz2 -d ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/rviz/multimap_navigation.rviz
```
```bash
# PC Terminal 2 — Send Cross-Room Goal (C++):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap multi_map_client kitchen
```
```bash
# PC Terminal 2 — Send Cross-Room Goal (Python):
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 run mobile_robot_multimap send_multimap_goal.py kitchen
```

---

## <a id="-simulator-language--real-hardware-launch-matrix-classic-ign-gz-hardware"></a>🌐 Simulator, Language & Real Hardware Launch Matrix (`classic`, `ign`, `gz`, `hardware`)

Every command below is standalone in its own terminal with `source` already included:

### 1. Gazebo Classic + C++ (Default `use_cpp:=true`)
```bash
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=classic use_cpp:=true
```

### 2. Gazebo Classic + Python (`use_py:=true`)
```bash
source /usr/share/gazebo/setup.bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=classic use_py:=true
```

### 3. Ignition Gazebo Fortress + C++ (`use_cpp:=true`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_cpp:=true
```

### 4. Ignition Gazebo Fortress + Python (`use_py:=true`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_py:=true
```

### 5. Modern Gazebo (Gz Sim) + C++ (`use_cpp:=true`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_cpp:=true
```

### 6. Modern Gazebo (Gz Sim) + Python (`use_py:=true`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_py:=true
```

### 7. Real Physical Robot + C++ (Dedicated `hardware_multimap_navigation.launch.py`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap hardware_multimap_navigation.launch.py use_cpp:=true port:=/dev/ttyUSB0 use_rviz:=true
```

### 8. Real Physical Robot + Python (`hardware_multimap_navigation.launch.py use_py:=true`)
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_multimap_navigation_ws/install/setup.bash
ros2 launch mobile_robot_multimap hardware_multimap_navigation.launch.py use_py:=true port:=/dev/ttyUSB0 use_rviz:=true
```

*(For `multi_map_navigation_bringup.launch.py`, append `gui:=false use_rviz:=false` for headless simulation, `sim:=hardware` or `use_sim_time:=false` for real hardware, or `safety_zone:=py|cpp` to enable active LiDAR collision zones. `hardware_multimap_navigation.launch.py` already runs with `use_sim_time=false` and supports `use_rviz:=true|false`, `launch_lidar:=true|false`, `launch_camera:=true|false`. To adjust speed live after launch, run `ros2 param set /multi_map_navigator max_speed 0.55`.)*

---

## <a id="troubleshooting--common-error-issues"></a>🛠️ Troubleshooting & Common Error Issues

| Issue / Log Message | Root Cause | Solution / Exact Fix |
| :--- | :--- | :--- |
| **`The passed service type is invalid` / `undefined symbol: ...SetWormholeState` / `ImportError: cannot import name 'SetWormholeState' from ... ros2_autonomous_navigation_ws`** | Your terminal session previously sourced another workspace (`ros2_autonomous_navigation_ws`) whose `mobile_robot_msgs` lacks `SetWormholeState`; re-sourcing `setup.bash` in the same shell does not move it ahead of already-present `PYTHONPATH`/`AMENT_PREFIX_PATH` entries. | Open a **fresh terminal tab** and source only Humble + Workshop 4: `source /opt/ros/humble/setup.bash && source ~/ros2_multimap_navigation_ws/install/setup.bash`. |
| **`bash: syntax error near unexpected token '('`** | Terminal `[INFO]` log text (e.g. `Reached 'study' in 'study'`) or prose containing `(` was accidentally pasted into bash alongside a command. | Copy only the single command inside each ```` ```bash ```` block. Every command in this manual is isolated in its own bash block. |
| **`multimap_world.launch.py sim:=classic` opens RViz with `Fixed Frame [odom] does not exist`** | Gazebo Classic loads `big_home.world` models slower than Ignition, so `diff_drive_controller` wasn't publishing `/odom` yet when RViz opened early. | Fixed in `multimap_world.launch.py` (RViz delayed `10 s` for `sim:=classic`). Wait a few seconds for `[spawner_diff_drive_controller]: Configured and activated`, or launch with `sim:=ign` / `use_rviz:=false`. |
| **Robot near AprilTag is crooked / off-center after `/precision_dock`** | Differential-drive cannot strafe sideways when already close to the dock tower; older servo logic stopped on `tag_tx` alone without correcting dock yaw/centerline offset. | Fixed in `battery_dock_manager` (`C++` & `Py`): backs out to `~0.45 m` if laterally misaligned near the tower, aligns onto `y = -1.20, yaw = 0.0`, and locks onto AprilTag `tx -> 0, tz -> 0.325 m`. |
| **`worldToMap failed: mx,my ... off the global costmap`** | Nav2 goal sent straight to single-room `bt_navigator` OR sent milliseconds before AMCL processed `/initialpose`. | Fixed in `multi_map_navigation_bringup.launch.py`: `bt_navigator` is remapped to `/bt_navigator/navigate_to_pose`, and `multi_map_navigator` handles `/navigate_to_pose` + `/goal_pose`. Wait ~2 s after `[amcl] Setting pose` before clicking a cross-room goal. |
| **`Goal rejected by multi_map_navigator` or `PatrolRooms`** | Unknown location/room typo, or `multi_map_navigator` still initializing, or goal outside room bounding box. | Verify room/location names with `ros2 run mobile_robot_multimap wormhole_recorder list` (`bedroom_2`, `master_bed`, `charging_dock`, etc.) and wait until `multi_map_navigator ready` appears. |
| **`waiting for service /set_wormhole_state to become available...`** | `multi_map_navigator` crashed or isn't running yet, or wrong `ROS_DOMAIN_ID` in terminal tab. | Confirm `ros2 node list` contains `/multi_map_navigator` and source `~/ros2_multimap_navigation_ws/install/setup.bash` in that tab. |
| **`Timed out waiting for transform from base_footprint to odom` + Gazebo Force Stop** | `ros2_control` `diff_drive_controller` spawner hasn't activated yet, or old zombie Gazebo processes remain in background. | Run the clean `pkill` command from Milestone 10 and wait ~6–10 s for `spawner_diff_drive_controller` to print `Configured and activated`. *(First Ignition boot can show one OS "Force Stop/Wait" dialog while shaders compile—click Wait.)* |
| **`[rviz2]: process has died [exit code -11]` (`RenderSystem_GL`)** | Ubuntu Wayland/XWayland + Intel GPU OpenGL contention (`Ogre 1.12` GL context or `10 Hz` marker rebuilds) while Ignition Ogre2 renders concurrently. | Steady-state `/wormhole_markers` is now throttled to `1 Hz` (`10 Hz` only while doors animate), `QT_QPA_PLATFORM=xcb` is forced, and `rviz2` has `respawn=True` (`2 s`) so navigation keeps running uninterrupted and RViz auto-reopens. |
| **`Could not resolve file [../../../photos/Portrait*.jpg]`** | Legacy AWS prop meshes from original external repo had broken relative photo paths. | Already fixed in the cloned `mobile_robot_multimap/models/` assets. |
| **LiDAR `/scan` Slightly Rotates When Robot Turns in Place** | `10 Hz` sequential ray sweep lag + 4WD skid-steer lateral scrub (`update_min_a: 0.02` in `multimap_amcl.yaml`). | **Normal if `/scan` snaps cleanly back onto walls once stopped.** Only lower `alpha1`/`alpha2` if scans stay offset after stopping. |
| **Robot Stops Mid-Room & Shows `[DEPLETED] BAT 0%`** | Forced goal (`--force`) drained battery to `<= 0.5%`; robot halts safely to avoid dead drift. | Trigger battery swap (`ros2 service call /swap_battery std_srvs/srv/Trigger "{}"`) or inject `%` (`SetBattery`)—the mission automatically resumes at `100%`! |
| **Door Re-Opened (`is_open: true`) But Robot Still Avoids Threshold** | Global costmap temporarily cached `door_barrier_layer` points before costmap clear completed. | `handleSetWormholeState` clears costmaps automatically on re-open; if needed, clear manually via `/global_costmap/clear_entirely_global_costmap`. |
| **AprilTag Not Detected During `/precision_dock`** | Camera outside FOV (`> 2.2 m` away or facing away from dock `-X` face), or headless `gui:=false` (OGRE2 offscreen rendering disabled). | `battery_dock_manager` (`C++` & `Py`) automatically falls back to **`TF2 (map -> charging_dock) + /scan`** when AprilTag ID `0` is unavailable! |

---

## <a id="project-features-table"></a>✨ Project Features, Live Controls & Commands Table

| Feature | What It Does | Exact Command / Parameter / RViz Action |
| :--- | :--- | :--- |
| **Seamless Room Map Switching** | Switches AMCL `/map`, reloads `map_server`, resets `/initialpose`, updates `/current_map` & RViz room label automatically as robot crosses any doorway | Automatic on doorway entry (or live toggle: `ros2 param set /multi_map_navigator auto_wormhole_switch true`) |
| **Dijkstra Multi-Room Routing** | Finds shortest open path across all 8 rooms (`rooms` + `wormholes` graph) from any room or named spot | `ros2 run mobile_robot_multimap multi_map_client <room_or_location>` / `send_multimap_goal.py <target>` |
| **Pose Goal Inside Any Room** | Routes across rooms to an exact `(X, Y, yaw)` pose in target room | `ros2 run mobile_robot_multimap multi_map_client bedroom_1 -6.5 6.0 1.57` |
| **Live Speed Change** | Adjusts navigation linear speed (`0.05..1.0 m/s`) on the fly without restarting Nav2 | Launch: `max_speed:=0.55` • Live: `ros2 param set /multi_map_navigator max_speed 0.55` |
| **RViz Cross-Room Goal & Dock Snap** | Click **Nav2 Goal** or **2D Goal Pose** anywhere in the 8-room home; clicking near the green dock pad snaps to dock & aligns | RViz2 toolbar **Nav2 Goal** / **2D Goal Pose** -> `/navigate_to_pose` / `/goal_pose` |
| **Dynamic Door Open / Close** | Marks doorway open/closed in SQLite + spawns/clears `/closed_doors_cloud` Nav2 barrier + slides red RViz barrier | `ros2 service call /set_wormhole_state ...` OR `wormhole_recorder set-door hall bedroom_1 closed` |
| **RViz Click-to-Toggle Doors** | Left-click any floating emerald/red doorway cube directly inside RViz2 to close or open it | RViz2 toolbar **Interact** tool -> Left-click cube above any doorway (`/wormhole_interactive_markers`) |
| **Wait-at-Closed-Door & Live Replan** | Detours via open alternate routes if available; if isolated, waits `~0.85 m` outside the closed doorway, resumes on reopen, or preempts for new/dock goals | Close doorway via **Interact** or `/set_wormhole_state` -> send goal -> re-open once |
| **LiDAR Auto-Detect Closed Doors** | Detects physically blocked doorways on `/scan` (`auto_door_detect`), auto-closes in DB, reroutes, and probes open status | `ros2 service call /probe_door ...` • `wormhole_recorder probe-door hall bedroom_1` • `ros2 param set /multi_map_navigator auto_door_detect true` |
| **Per-Room `NO_GO` Keep-Out Zones** | Masks hazard polygons into `/zone_obstacles_cloud` so Nav2 local/global planners steer cleanly around them | `ros2 service call /set_zone ...` OR `wormhole_recorder set-zone hall_wet_floor enabled` |
| **`SLOW_ZONE` Speed Throttling** | Automatically throttles linear speed when entering a caution polygon and restores `max_speed` on exit | `wormhole_recorder add-zone origin_caution hall SLOW_ZONE --poly ... --speed 0.18` |
| **Click-to-Draw Zones (`auto` Room)** | Click 4 corners in RViz with **Publish Point**; auto-detects which room you clicked in (zero coordinate typing) | `ros2 run mobile_robot_multimap wormhole_recorder add-zone spill_area auto NO_GO --click --points 4` |
| **Clean Relaunch Reset vs Persistence** | Fresh launch resets all doors OPEN and clears session zones (`true`), or keeps saved state across restarts (`false`) | `reset_doors_on_startup:=true` / `false` • `reset_zones_on_startup:=true` / `false` |
| **Multi-Waypoint Patrol & Schedules** | Loops through rooms/locations with dwell timers, optional dock return, `--force`, and repeating cron-like interval | `multi_map_client --patrol hall kitchen bedroom_2 --loops 2 --dwell 2.0 --return-dock --schedule 60` |
| **Dynamic Battery Watchdog & Auto-Dock** | Tracks runtime drain, auto-docks below threshold, charges to resume threshold, and resumes paused goal | `ros2 service call /set_battery ...` • `ros2 param set /battery_dock_manager full_runtime_minutes 2.0` |
| **Forced Low-Battery Goal & Battery Swap** | Overrides low-battery dock threshold (`--force`), halts safely at `0%`, swaps pack to `100%` and resumes | `--force` flag • `ros2 service call /swap_battery std_srvs/srv/Trigger "{}"` |
| **AprilTag `36h11` + TF2 Precision Dock** | Stage-1 cross-room Nav2 homing to `(4.70, -1.20)` followed by Stage-2 camera AprilTag ID=0 / TF2+LiDAR alignment | `ros2 service call /dock_now std_srvs/srv/Trigger "{}"` • `/precision_dock` |
| **Robot Mode & E-Stop** | Switches `IDLE`, `AUTONOMOUS`, `DOCKING`, `EMERGENCY_STOP`, `CLEAR_ESTOP` cleanly | `ros2 service call /set_robot_mode mobile_robot_msgs/srv/SetRobotMode "{mode: 'EMERGENCY_STOP'}"` |
| **Database CLI Recorder (C++ & Py)** | Inspect, add, or remove rooms, wormholes, locations, doors, and zones | `ros2 run mobile_robot_multimap wormhole_recorder list` (`add-room`, `record-location`, `record-wormhole`, `add-zone`, `set-zone`, `remove-*`) |
| **Dual Stack (C++ & Python)** | Identical full-feature C++ (`use_cpp:=true`) and Python (`use_py:=true`) navigators, battery managers, clients & recorders | `use_cpp:=true` (default) or `use_py:=true` / `lang:=py` |
| **Multi-Simulator + Real Hardware** | Runs identically on Gazebo Classic, Ignition Fortress, Gazebo Sim, or Raspberry Pi physical robot + LiDAR/Camera | `sim:=classic\|ign\|gz` (`multi_map_navigation_bringup.launch.py`) • `hardware_multimap_navigation.launch.py` |
| **One-Command Setup & Clean Build** | Installs `apt` + `rosdep` dependencies, builds `wormholes.db`, clean-builds `colcon`, and runs verification on any Ubuntu 22.04 machine | `bash scripts/install_dependencies.sh && bash scripts/build_all.sh && source scripts/setup_environment.sh` (or `./scripts/setup_and_build.sh --clean`) |
| **55-Check Pre-Flight Suite** | Validates packages, messages, worlds, 8 maps, RViz config, SQLite DB, binaries, launches, all automation scripts, and both README files | `cd ~/ros2_multimap_navigation_ws && python3 scripts/verify_workshop4.py` |

*(Additional runtime parameters on `/multi_map_navigator`: `database_path`, `maps_directory`, `bt_nav_action_name`, `robot_nominal_speed`, `auto_resume_after_charge`, `low_battery_threshold`, `dock_resume_threshold`, `safety_margin_pct`, `full_runtime_minutes`, `charge_time_seconds`, `force_goal`; and on `/battery_dock_manager`: `full_runtime_minutes`, `charge_time_seconds`, `low_battery_threshold`, `idle_drain_factor`, `battery_percentage`, `dock_x`, `dock_y`, `dock_yaw`, `dock_radius`, `precision_engage_radius`, `apriltag_size`, `apriltag_id`. Dock actions `/dock_now` and `/precision_dock` are `std_srvs/srv/Trigger` services.)*

---

## <a id="how-wormholes-db"></a>🗄️ How `database/wormholes.db` Is Created, Built & Updated

1. **Where `wormholes.db` comes from:**
   - **If you cloned the repository:** `src/mobile_robot_multimap/database/wormholes.db` is **already pre-built** (8 rooms, 18 directed wormholes, 13 semantic locations, and 2 disabled example zones).
   - **If you are creating from scratch (Milestone 3) or want a clean reset:** Run `sqlite3 wormholes.db < schema.sql && sqlite3 wormholes.db < wormholes_seed.sql` inside `src/mobile_robot_multimap/database/` (or run `./scripts/setup_and_build.sh --reset-db`).
2. **How `colcon build` installs it:**
   - [`CMakeLists.txt`](mobile_robot_multimap/CMakeLists.txt) includes `install(DIRECTORY database ... DESTINATION share/${PROJECT_NAME})`. When built with `colcon build --symlink-install`, `install/mobile_robot_multimap/share/mobile_robot_multimap/database/wormholes.db` is symlinked directly to `src/mobile_robot_multimap/database/wormholes.db`.
3. **What updates it at runtime:**
   - Running `wormhole_recorder` (`add-room`, `record-location`, `record-wormhole`, `set-door`, `add-zone`, `set-zone`, `remove-*`) or calling `/set_wormhole_state`, `/probe_door`, or `/set_zone` reads/writes `wormholes.db`.
   - Relaunching with default `reset_doors_on_startup:=true` and `reset_zones_on_startup:=true` automatically re-opens all doors and clears temporary session zones so every session starts fresh (pass `:=false` to keep door/zone changes across restarts).

---

## 📋 Quick Reference Cheat Sheet

| Action / Service / Topic | Type | Purpose |
| :--- | :--- | :--- |
| `/multi_map_navigate` | `MultiMapNavigate` (Action) | Single-goal room, location, or pose (`force_goal` supported) |
| `/patrol_rooms` | `PatrolRooms` (Action) | Sequential multi-stop tour (`loops`, `dwell_seconds`, `return_to_dock`, `force_goal`) |
| `/set_wormhole_state` | `SetWormholeState` (Service) | Open/close doorway (SQLite + Nav2 costmap barrier + RViz) |
| `/set_battery` | `SetBattery` (Service) | Inject simulated battery `%` (`0.0` .. `100.0`) |
| `/swap_battery` | `Trigger` (Service) | Swap physical pack -> `100.0%` immediately & resume paused mission |
| `/navigate_to_pose` | `NavigateToPose` (Action) | Cross-room RViz **Nav2 Goal** proxy (routes all rooms & snaps to `charging_dock`) |
| `/dock_now`, `/precision_dock` | `Trigger` (Services) | Stage-1 Nav2 + Stage-2 **AprilTag 36h11** (`cv_bridge`/OpenCV) & TF2/LiDAR precision dock |
| `/apriltag_dock_detected`, `/apriltag_dock_pose` | `Bool`, `PoseStamped` (Topics) | Live AprilTag `36h11` ID=0 detection status & camera-frame 3D pose |
| `/set_robot_mode` | `SetRobotMode` (Service) | Switch `IDLE`, `AUTONOMOUS`, `DOCKING`, `EMERGENCY_STOP`, `CLEAR_ESTOP` |
| `/robot_status` | `RobotStatus` (Topic) | Live telemetry (`mode`, `current_map`, `battery_percentage`, `max_speed`, `emergency_stop`) |
| `/wormhole_markers` | `MarkerArray` (Topic) | Active room banner, dock pad, red closed doors, `NO_GO`/`SLOW_ZONE` polygons |
| `/wormhole_interactive_markers` | `InteractiveMarker` (RViz Tool) | **Interact** tool click-to-toggle door handles directly inside RViz2 |
| `/probe_door` | `ProbeDoor` (Service) | Probe a doorway on LiDAR & auto-update `is_open` |
| `/set_zone` | `SetZone` (Service) | Create, enable/disable, or remove `NO_GO` & `SLOW_ZONE` polygons |
| `/closed_doors_cloud` | `PointCloud2` (Topic) | Live Nav2 `door_barrier_layer` closed doorway wall |
| `/zone_obstacles_cloud` | `PointCloud2` (Topic) | Live Nav2 `keepout_zones` (`NO_GO` polygon obstacles) |
| `/dock_approach_active`, `/force_battery_override` | `Bool` (Topics) | Signals dock Stage-2 capture & `--force` low-battery override |
| `/goal_pose`, `/current_map` | `PoseStamped`, `String` (Topics) | RViz `2D Goal Pose` cross-room bridge & active room map publisher |
| `/battery_state`, `/battery_marker`, `/battery_status_text` | `BatteryState`, `Marker`, `String` (Topics) | Live battery `%`, RViz overhead HUD (`BAT`/`ALIGNING`/`CHG`/`ESTOP`), human text status |
---

## <a id="automated-scripts-full-code"></a>🧪 Automated Setup, Build & 55-Check Pre-Flight Verification Scripts (`scripts/`)

> [!NOTE]
> **Full Copy-Paste Scripts & End-to-End Workspace Check (Run After Completing All Milestones 1–11):**
> If you cloned the repository, these 6 scripts are already inside `~/ros2_multimap_navigation_ws/scripts/`. If you built the entire workspace manually via copy-paste, create each script below, make them executable, and run `python3 scripts/verify_workshop4.py` to validate all checks (`55/55` on cloned repos; `52/52` on manual copy-paste builds where repo-only `README.md` / `src/README.md` / `.gitignore` checks are skipped cleanly)! Note also that if the `sqlite3` CLI apt package is unavailable offline, `scripts/build_all.sh` automatically falls back to Python's built-in `sqlite3` module to initialize `wormholes.db`.

### 1. `scripts/install_dependencies.sh`
```bash
mkdir -p ~/ros2_multimap_navigation_ws/scripts
touch ~/ros2_multimap_navigation_ws/scripts/install_dependencies.sh
gedit ~/ros2_multimap_navigation_ws/scripts/install_dependencies.sh
```
Paste and save:
```bash
#!/usr/bin/env bash
# ==============================================================================
# 01. Install System, ROS 2, and Python Dependencies for Workshop 4
#     (ROS2-MultiMap-Navigation-Masterclass)
# Portable across Ubuntu 22.04 machines & Raspberry Pi ARM64 (any username/path).
# Usage: bash scripts/install_dependencies.sh [--check]
# ==============================================================================
set -uo pipefail

CHECK_ONLY=0
if [ "${1:-}" = "--check" ]; then
  CHECK_ONLY=1
fi

APT_UPDATED=0
APT_UPDATE_FAILED=0
run_apt_update() {
  if [ "$APT_UPDATED" -eq 1 ]; then
    return
  fi
  APT_UPDATED=1
  if ! sudo apt-get update; then
    APT_UPDATE_FAILED=1
    echo ""
    echo "[WARNING] 'sudo apt-get update' reported repository errors (continuing with available package indexes)."
    echo ""
  fi
}

[ "$CHECK_ONLY" -eq 0 ] && echo "=========================================================="
[ "$CHECK_ONLY" -eq 0 ] && echo "Installing Dependencies for ROS 2 MultiMap Navigation WS"
[ "$CHECK_ONLY" -eq 0 ] && echo "=========================================================="

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "[ERROR] /opt/ros/humble/setup.bash not found."
  echo "        Install ROS 2 Humble first: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html"
  exit 1
fi

REQUIRED_APT_PACKAGES=(
  build-essential
  cmake
  curl
  git
  psmisc
  libsqlite3-dev
  sqlite3
  libopencv-dev
  python3-pip
  python3-numpy
  python3-scipy
  python3-yaml
  python3-opencv
  python3-colcon-common-extensions
  python3-rosdep
  ros-humble-desktop
  ros-humble-ros2cli-common-extensions
  ros-humble-gazebo-ros-pkgs
  ros-humble-ros-gz-sim
  ros-humble-ros-gz-bridge
  ros-humble-ros2-control
  ros-humble-ros2-controllers
  ros-humble-gazebo-ros2-control
  ros-humble-ign-ros2-control
  ros-humble-gz-ros2-control
  ros-humble-xacro
  ros-humble-robot-state-publisher
  ros-humble-joint-state-publisher
  ros-humble-joint-state-publisher-gui
  ros-humble-urdfdom
  ros-humble-twist-mux
  ros-humble-joy
  ros-humble-teleop-twist-joy
  ros-humble-teleop-twist-keyboard
  ros-humble-navigation2
  ros-humble-nav2-bringup
  ros-humble-nav2-simple-commander
  ros-humble-nav2-map-server
  ros-humble-nav2-amcl
  ros-humble-nav2-controller
  ros-humble-nav2-planner
  ros-humble-nav2-behaviors
  ros-humble-nav2-bt-navigator
  ros-humble-nav2-lifecycle-manager
  ros-humble-nav2-rviz-plugins
  ros-humble-interactive-markers
  ros-humble-slam-toolbox
  ros-humble-robot-localization
  ros-humble-cv-bridge
  ros-humble-behaviortree-cpp-v3
  ros-humble-tf2-tools
  ros-humble-tf-transformations
  ros-humble-rmw-cyclonedds-cpp
)

OPTIONAL_HARDWARE_APT=(
  ros-humble-rplidar-ros
  ros-humble-ydlidar-ros2-driver
  ros-humble-v4l2-camera
)

MISSING_APT=()
for pkg in "${REQUIRED_APT_PACKAGES[@]}"; do
  if dpkg -s "$pkg" &>/dev/null; then
    [ "$CHECK_ONLY" -eq 0 ] && echo "  [OK] $pkg"
  else
    echo "  [MISSING] $pkg"
    MISSING_APT+=("$pkg")
  fi
done

MISSING_PY_PKGS=()
for mod_pair in "transforms3d:transforms3d" "serial:pyserial" "cv2:opencv-python"; do
  mod="${mod_pair%%:*}"
  pip_name="${mod_pair##*:}"
  if ! python3 -c "import ${mod}" &>/dev/null; then
    MISSING_PY_PKGS+=("$pip_name")
    echo "  [MISSING] python3 package: $pip_name"
  elif [ "$CHECK_ONLY" -eq 0 ]; then
    echo "  [OK] python3 package: $pip_name"
  fi
done

if [ "$CHECK_ONLY" -eq 1 ]; then
  if [ ${#MISSING_APT[@]} -ne 0 ] || [ ${#MISSING_PY_PKGS[@]} -ne 0 ]; then
    exit 1
  fi
  exit 0
fi

FAILED_APT=()
if [ ${#MISSING_APT[@]} -ne 0 ]; then
  run_apt_update
  echo "Installing ${#MISSING_APT[@]} missing apt package(s)..."
  if ! sudo apt-get install -y "${MISSING_APT[@]}"; then
    echo ""
    echo "[WARNING] Bulk apt install encountered an error. Retrying each missing package individually..."
    for pkg in "${MISSING_APT[@]}"; do
      if dpkg -s "$pkg" &>/dev/null; then
        echo "  [OK] $pkg (already installed)"
      elif sudo apt-get install -y "$pkg"; then
        echo "  [INSTALLED] $pkg"
      else
        echo "  [FAILED] $pkg"
        FAILED_APT+=("$pkg")
      fi
    done
  fi
fi

APT_UPGRADE_WARN=0
run_apt_update
echo "Upgrading existing ROS 2 TF2, RViz2, and message_filters packages..."
if ! sudo apt-get install -y --only-upgrade \
  'ros-humble-tf2*' 'ros-humble-rviz*' ros-humble-message-filters; then
  APT_UPGRADE_WARN=1
  echo "[WARNING] Package upgrade check for TF2/RViz2/message_filters reported an error (continuing)."
fi

for opt_pkg in "${OPTIONAL_HARDWARE_APT[@]}"; do
  if dpkg -s "$opt_pkg" &>/dev/null; then
    echo "  [OK] $opt_pkg (optional hardware)"
  else
    run_apt_update
    echo "Installing optional hardware package: $opt_pkg..."
    sudo apt-get install -y "$opt_pkg" || echo "  [WARNING] Optional package '$opt_pkg' unavailable (only needed for physical LiDAR/camera hardware)."
  fi
done

FAILED_PY=()
if [ ${#MISSING_PY_PKGS[@]} -ne 0 ]; then
  echo "Installing missing Python package(s): ${MISSING_PY_PKGS[*]}..."
  for py_pkg in "${MISSING_PY_PKGS[@]}"; do
    if ! pip3 install --no-input "$py_pkg"; then
      echo "  [FAILED] pip3 package: $py_pkg"
      FAILED_PY+=("$py_pkg")
    fi
  done
fi

ROSDEP_WARN=0
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  if ! sudo rosdep init; then
    ROSDEP_WARN=1
    echo "[WARNING] 'sudo rosdep init' failed (continuing)."
  fi
fi
if ! rosdep update; then
  ROSDEP_WARN=1
  echo "[WARNING] 'rosdep update' failed (check network/DNS if you need rosdep later)."
fi

if [ ${#FAILED_APT[@]} -ne 0 ] || [ ${#FAILED_PY[@]} -ne 0 ]; then
  echo ""
  echo "=========================================================="
  echo "[ERROR] Some dependencies could not be installed automatically:"
  for pkg in "${FAILED_APT[@]}"; do echo "  - apt package: $pkg"; done
  for py_pkg in "${FAILED_PY[@]}"; do echo "  - pip package: $py_pkg"; done
  exit 1
fi

if [ "$ROSDEP_WARN" -eq 1 ] || [ "$APT_UPDATE_FAILED" -eq 1 ] || [ "$APT_UPGRADE_WARN" -eq 1 ]; then
  echo "Required packages are installed (with non-fatal warnings above)."
else
  echo "All dependencies installed successfully!"
fi
```

### 2. `scripts/setup_environment.sh`
```bash
touch ~/ros2_multimap_navigation_ws/scripts/setup_environment.sh
gedit ~/ros2_multimap_navigation_ws/scripts/setup_environment.sh
```
Paste and save:
```bash
#!/usr/bin/env bash
# ==============================================================================
# 02. Workspace Environment Setup and DDS Configuration (Workshop 4)
# Usage: source scripts/setup_environment.sh
# ==============================================================================

source /opt/ros/humble/setup.bash

# Configure DDS Domain ID (default: 42 for Workshop 4 multi-machine PC <-> Pi)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_LOCALHOST_ONLY=0

# Source workspace install overlay dynamically from any clone path
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
if [ -f "${WS_DIR}/install/setup.bash" ]; then
  source "${WS_DIR}/install/setup.bash"
  echo "Sourced ${WS_DIR}/install/setup.bash (ROS_DOMAIN_ID=${ROS_DOMAIN_ID})"
else
  echo "Workspace not built yet. Run: bash ${WS_DIR}/scripts/build_all.sh"
fi
```

### 3. `scripts/build_all.sh`
```bash
touch ~/ros2_multimap_navigation_ws/scripts/build_all.sh
gedit ~/ros2_multimap_navigation_ws/scripts/build_all.sh
```
Paste and save:
```bash
#!/usr/bin/env bash
# ==============================================================================
# 03. Two-Stage Topological Workspace Build + SQLite DB Init (Workshop 4)
# Usage: bash scripts/build_all.sh [--reset-db] [--skip-deps]
# ==============================================================================
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
DB_DIR="${WS_DIR}/src/mobile_robot_multimap/database"

DO_RESET_DB=0
SKIP_DEPS=0
for arg in "$@"; do
  case "$arg" in
    --reset-db)  DO_RESET_DB=1 ;;
    --skip-deps) SKIP_DEPS=1 ;;
  esac
done

cd "${WS_DIR}"

if [ "${SKIP_DEPS}" -eq 0 ]; then
  if ! bash "${SCRIPT_DIR}/install_dependencies.sh" --check; then
    echo "Missing dependencies detected — installing automatically..."
    bash "${SCRIPT_DIR}/install_dependencies.sh"
  fi
fi

if [ -f "${DB_DIR}/schema.sql" ] && [ -f "${DB_DIR}/wormholes_seed.sql" ]; then
  if [ "${DO_RESET_DB}" -eq 1 ] || [ ! -f "${DB_DIR}/wormholes.db" ]; then
    echo "Building SQLite database (wormholes.db) from schema.sql + wormholes_seed.sql..."
    rm -f "${DB_DIR}/wormholes.db"
    (
      cd "${DB_DIR}"
      if command -v sqlite3 >/dev/null 2>&1; then
        sqlite3 wormholes.db < schema.sql
        sqlite3 wormholes.db < wormholes_seed.sql
      else
        python3 -c "import sqlite3; c = sqlite3.connect('wormholes.db'); c.executescript(open('schema.sql').read()); c.executescript(open('wormholes_seed.sql').read()); c.commit(); c.close()"
      fi
    )
  fi
fi

export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"

# Clear stale workspace overlays before building cleanly from Humble
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash

if [ -d "${WS_DIR}/src/mobile_robot_msgs" ]; then
  echo "=========================================================="
  echo "Stage 1: Building Custom Interfaces (mobile_robot_msgs)..."
  echo "=========================================================="
  colcon build --packages-select mobile_robot_msgs --symlink-install --parallel-workers 2
  source "${WS_DIR}/install/setup.bash"
fi

echo "=========================================================="
echo "Stage 2: Building All Downstream Packages..."
echo "=========================================================="
colcon build --symlink-install --parallel-workers 2
```

### 4. `scripts/clean_build.sh`
```bash
touch ~/ros2_multimap_navigation_ws/scripts/clean_build.sh
gedit ~/ros2_multimap_navigation_ws/scripts/clean_build.sh
```
Paste and save:
```bash
#!/usr/bin/env bash
# ==============================================================================
# 04. Clean Purge and Rebuild Script (Workshop 4)
# Usage: bash scripts/clean_build.sh [--reset-db] [--skip-deps]
# ==============================================================================
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${WS_DIR}"

echo "Purging build/, install/, log/ directories..."
rm -rf build install log

echo "Triggering fresh two-stage topological build..."
bash "${SCRIPT_DIR}/build_all.sh" "$@"
```

### 5. `scripts/setup_and_build.sh`
```bash
touch ~/ros2_multimap_navigation_ws/scripts/setup_and_build.sh
gedit ~/ros2_multimap_navigation_ws/scripts/setup_and_build.sh
```
Paste and save:
```bash
#!/usr/bin/env bash
# ==============================================================================
# Convenience Wrapper: Install Deps + Build (or Clean Build) + Verify (Workshop 4)
# Usage: ./scripts/setup_and_build.sh [--clean] [--reset-db] [--no-apt]
# ==============================================================================
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

DO_CLEAN=0
BUILD_ARGS=()

for arg in "$@"; do
  case "$arg" in
    --clean)    DO_CLEAN=1 ;;
    --reset-db) BUILD_ARGS+=("--reset-db") ;;
    --no-apt)   BUILD_ARGS+=("--skip-deps") ;;
    -h|--help)
      echo "Usage: $0 [--clean] [--reset-db] [--no-apt]"
      exit 0
      ;;
    *)
      echo "Unknown option: $arg" >&2
      exit 1
      ;;
  esac
done

if [ "${DO_CLEAN}" -eq 1 ]; then
  bash "${SCRIPT_DIR}/clean_build.sh" "${BUILD_ARGS[@]}"
else
  bash "${SCRIPT_DIR}/build_all.sh" "${BUILD_ARGS[@]}"
fi

source "${SCRIPT_DIR}/setup_environment.sh"
python3 "${WS_DIR}/scripts/verify_workshop4.py"
```

### 6. `scripts/verify_workshop4.py`
```bash
touch ~/ros2_multimap_navigation_ws/scripts/verify_workshop4.py
gedit ~/ros2_multimap_navigation_ws/scripts/verify_workshop4.py
```
Paste and save:
```python
#!/usr/bin/env python3
"""
Automated Pre-Flight Health Check Suite for ROS2-MultiMap-Navigation-Masterclass (Workshop 4).
Validates packages, custom interfaces, worlds, 8 room maps, configs, SQLite database,
compiled C++/Python executables, launch files, and README.md bash blocks before launch.
"""

import os
import py_compile
import re
import sqlite3
import subprocess
import sys


EXPECTED_PACKAGES = [
    "mobile_robot_description",
    "mobile_robot_controller",
    "mobile_robot_bringup",
    "mobile_robot_firmware",
    "mobile_robot_gazebo",
    "mobile_robot_mapping",
    "mobile_robot_msgs",
    "mobile_robot_localization",
    "mobile_robot_planning",
    "mobile_robot_motion",
    "mobile_robot_navigation",
    "mobile_robot_multimap",
]

EXPECTED_INTERFACES = [
    ("mobile_robot_msgs/action/MultiMapNavigate", "force_goal"),
    ("mobile_robot_msgs/action/PatrolRooms", "dwell_seconds"),
    ("mobile_robot_msgs/srv/SetWormholeState", "bidirectional"),
    ("mobile_robot_msgs/srv/SetBattery", "percentage"),
    ("mobile_robot_msgs/msg/RobotStatus", "battery_percentage"),
    ("mobile_robot_msgs/srv/SetRobotMode", "mode"),
    ("mobile_robot_msgs/srv/ProbeDoor", "min_clearance"),
    ("mobile_robot_msgs/srv/SetZone", "zone_type"),
]

EXPECTED_ROOMS = [
    "hall",
    "bedroom_1",
    "bathroom",
    "bedroom_2",
    "study",
    "bedroom_3",
    "dining_room",
    "kitchen",
]

EXPECTED_LAUNCHES = [
    "multimap_world.launch.py",
    "multi_map_navigation_bringup.launch.py",
    "hardware_multimap_navigation.launch.py",
]

EXPECTED_EXECUTABLES = [
    "multi_map_navigator",
    "battery_dock_manager",
    "multi_map_client",
    "wormhole_recorder",
    "multi_map_navigator.py",
    "battery_dock_manager.py",
    "send_multimap_goal.py",
    "wormhole_recorder.py",
]


def run_bash(cmd: str) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, shell=True, executable="/bin/bash", capture_output=True, text=True)


def main() -> int:
    ws_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
    print("=" * 80)
    print(f"Workshop 4 Pre-Flight Health Check Suite ({os.path.basename(ws_dir)})")
    print("=" * 80)

    src_dir = os.path.join(ws_dir, "src")
    mm_dir = os.path.join(src_dir, "mobile_robot_multimap")
    inst_lib = os.path.join(ws_dir, "install", "mobile_robot_multimap", "lib", "mobile_robot_multimap")

    total = 0
    passed = 0

    def check(label: str, ok: bool, detail: str = "") -> None:
        nonlocal total, passed
        total += 1
        if ok:
            passed += 1
            print(f"  [PASS] {label}" + (f" ({detail})" if detail else ""))
        else:
            print(f"  [FAIL] {label}" + (f" ({detail})" if detail else ""))

    print("\n[Stage 1/8] Checking 12 ROS 2 Packages...")
    for pkg in EXPECTED_PACKAGES:
        check(f"Package: {pkg}", os.path.isdir(os.path.join(src_dir, pkg)))

    print("\n[Stage 2/8] Checking mobile_robot_msgs IDL Types...")
    res_all = run_bash(
        f"source /opt/ros/humble/setup.bash && source {ws_dir}/install/setup.bash && "
        + " && ".join(f"echo '=== {iface} ===' && ros2 interface show {iface}" for iface, _ in EXPECTED_INTERFACES)
    )
    out_text = res_all.stdout
    for iface, marker in EXPECTED_INTERFACES:
        section_ok = (f"=== {iface} ===" in out_text) and (marker in out_text)
        check(f"Interface: {iface}", section_ok)

    print("\n[Stage 3/8] Checking Gazebo World & Charging Dock Assets...")
    world_path = os.path.join(mm_dir, "worlds", "big_home.world")
    dock_sdf = os.path.join(mm_dir, "models", "charging_dock", "model.sdf")
    tag_png = os.path.join(mm_dir, "models", "charging_dock", "materials", "textures", "apriltag_36h11_id0.png")
    check("World: big_home.world", os.path.isfile(world_path) and os.path.getsize(world_path) > 1000)
    check("Model: charging_dock/model.sdf", os.path.isfile(dock_sdf))
    check("Texture: apriltag_36h11_id0.png", os.path.isfile(tag_png))

    print("\n[Stage 4/8] Checking 8 Room Maps, Configs & RViz Layout...")
    for room in EXPECTED_ROOMS:
        y_p = os.path.join(mm_dir, "maps", f"{room}_map.yaml")
        p_p = os.path.join(mm_dir, "maps", f"{room}_map.pgm")
        check(f"Map Pair: {room}_map", os.path.isfile(y_p) and os.path.isfile(p_p) and os.path.getsize(p_p) > 0)

    amcl_yaml = os.path.join(mm_dir, "config", "multimap_amcl.yaml")
    nav2_yaml = os.path.join(mm_dir, "config", "multimap_nav2_params.yaml")
    rviz_cfg = os.path.join(mm_dir, "rviz", "multimap_navigation.rviz")
    nav2_txt = open(nav2_yaml).read() if os.path.isfile(nav2_yaml) else ""
    rviz_txt = open(rviz_cfg).read() if os.path.isfile(rviz_cfg) else ""
    check("Config: multimap_amcl.yaml", os.path.isfile(amcl_yaml))
    check(
        "Config: multimap_nav2_params.yaml (door_barrier_layer + keepout_zones)",
        ("door_barrier_layer" in nav2_txt and "/closed_doors_cloud" in nav2_txt and "/zone_obstacles_cloud" in nav2_txt),
    )
    check(
        "RViz Config: InteractiveMarkers + Interact tool",
        ("rviz_default_plugins/InteractiveMarkers" in rviz_txt and "rviz_default_plugins/Interact" in rviz_txt),
    )

    print("\n[Stage 5/8] Checking SQLite Wormholes & Zones Database...")
    db_path = os.path.join(mm_dir, "database", "wormholes.db")
    if os.path.isfile(db_path):
        conn = sqlite3.connect(db_path)
        tables = {r[0] for r in conn.execute("SELECT name FROM sqlite_master WHERE type='table'").fetchall()}
        check("DB Schema Tables (rooms, wormholes, locations, zones)", {"rooms", "wormholes", "locations", "zones"} <= tables)
        n_rooms = conn.execute("SELECT COUNT(*) FROM rooms").fetchone()[0]
        n_wh = conn.execute("SELECT COUNT(*) FROM wormholes").fetchone()[0]
        n_loc = conn.execute("SELECT COUNT(*) FROM locations").fetchone()[0]
        n_zones = conn.execute("SELECT COUNT(*) FROM zones").fetchone()[0]
        conn.close()
        check(f"DB Counts (rooms={n_rooms}, wormholes={n_wh}, locations={n_loc}, zones={n_zones})",
              n_rooms >= 8 and n_wh >= 18 and n_loc >= 13 and n_zones >= 2)
    else:
        check("Database: wormholes.db present", False)

    print("\n[Stage 6/8] Checking Compiled C++ & Python Executables...")
    for exe in EXPECTED_EXECUTABLES:
        p = os.path.join(inst_lib, exe)
        check(f"Executable: {exe}", os.path.isfile(p) and os.access(p, os.X_OK))

    print("\n[Stage 7/8] Checking Launch Files Syntax...")
    for lf in EXPECTED_LAUNCHES:
        lp = os.path.join(mm_dir, "launch", lf)
        ok = False
        if os.path.isfile(lp):
            try:
                py_compile.compile(lp, doraise=True)
                ok = True
            except py_compile.PyCompileError:
                ok = False
        check(f"Launch File: {lf}", ok)

    print("\n[Stage 8/8] Checking README.md, src/README.md Bash Blocks, Scripts & Repo Files...")

    def check_readme_bash(rel_path: str):
        p = os.path.join(ws_dir, rel_path)
        if os.path.isfile(p):
            txt = open(p).read()
            blocks = []
            in_f, lang, buf = False, "", []
            for line in txt.splitlines(keepends=True):
                m = re.match(r"^\s*```([a-zA-Z0-9_-]*)\s*$", line)
                if m:
                    if not in_f:
                        in_f, lang, buf = True, m.group(1), []
                    else:
                        in_f = False
                        if lang == "bash":
                            blocks.append("".join(buf))
                elif in_f:
                    buf.append(line)
            syn_err = sum(
                1
                for c in blocks
                if subprocess.run(["bash", "-n", "-c", c], capture_output=True).returncode != 0
            )
            check(f"{rel_path} bash -n check ({len(blocks)} blocks)", (not in_f) and syn_err == 0, f"syntax_errors={syn_err}")
            return True
        print(f"  [SKIP] {rel_path} not present (manual copy-paste build; repo-only check skipped)")
        return False

    has_root_readme = check_readme_bash("README.md")
    has_src_readme = check_readme_bash("src/README.md")
    for sh_name in [
        "install_dependencies.sh",
        "setup_environment.sh",
        "build_all.sh",
        "clean_build.sh",
        "setup_and_build.sh",
    ]:
        sh_path = os.path.join(ws_dir, "scripts", sh_name)
        sh_ok = (
            os.path.isfile(sh_path)
            and os.access(sh_path, os.X_OK)
            and subprocess.run(["bash", "-n", sh_path], capture_output=True).returncode == 0
        )
        check(f"Script: scripts/{sh_name} (executable & bash -n)", sh_ok)
    gitignore_p = os.path.join(ws_dir, ".gitignore")
    if os.path.isfile(gitignore_p):
        check(".gitignore exists", True)
    elif has_root_readme or has_src_readme:
        check(".gitignore exists", False)
    else:
        print("  [SKIP] .gitignore not present (manual copy-paste build; repo-only check skipped)")

    print("\n" + "=" * 80)
    print(f"Verification Result: {passed}/{total} checks passed ({(passed / total) * 100.0:.1f}%)")
    print("=" * 80)
    return 0 if passed == total else 1


if __name__ == "__main__":
    sys.exit(main())
```

### 7. Make Scripts Executable, Clean-Build & Run the 55-Check Pre-Flight Suite
```bash
cd ~/ros2_multimap_navigation_ws && chmod +x scripts/*.sh scripts/*.py
```
```bash
cd ~/ros2_multimap_navigation_ws && bash scripts/install_dependencies.sh
```
```bash
cd ~/ros2_multimap_navigation_ws && bash scripts/build_all.sh
```
```bash
cd ~/ros2_multimap_navigation_ws && bash scripts/clean_build.sh --skip-deps
```
```bash
cd ~/ros2_multimap_navigation_ws && ./scripts/setup_and_build.sh --no-apt
```
```bash
cd ~/ros2_multimap_navigation_ws && source scripts/setup_environment.sh
```
```bash
cd ~/ros2_multimap_navigation_ws && python3 scripts/verify_workshop4.py
```
*(Expect `Verification Result: 55/55 checks passed (100.0%)` on cloned repos, or `52/52 checks passed (100.0%)` on manual copy-paste workspaces!)*
