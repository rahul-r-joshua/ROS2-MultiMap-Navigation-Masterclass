# 🏠 ROS2-MultiMap-Navigation-Masterclass

> A complete, production-grade ROS 2 Humble multi-map autonomous navigation capstone system (Workshop 4), engineered side-by-side in both **Modern C++ (`rclcpp`)** and **Python (`rclpy`)**. Built cleanly on top of Workshop 3 ([ROS2-Autonomous-Navigation-Masterclass](https://github.com/rahul-r-joshua/ROS2-Autonomous-Navigation-Masterclass)) with zero modifications to base packages, it features an AWS-style 8-room home (`big_home.world`, `24.2m × 18.2m`, 68 props, `charging_dock`), 8 tight `0.025 m/px` per-room maps, SQLite wormhole/zone/location database + Dijkstra routing, dual-stack `MultiMapNavigate` & `PatrolRooms` action servers, seamless on-the-fly AMCL map switching, live doorway barriers & LiDAR `/probe_door` auto-detection, per-room `NO_GO` & `SLOW_ZONE` polygons (`/set_zone`), dynamic battery watchdog + Stage-2 AprilTag `36h11` precision docking (`--force`, `/swap_battery`), multi-simulator bringup (`classic`, `ign`, `gz`), and dedicated Raspberry Pi 4/5 hardware deployment (`hardware_multimap_navigation.launch.py`).

<a id="simulation-visualizer" name="simulation-visualizer"></a>
<div align="center">
  <img src="./assets/simulation_demo.svg" alt="ROS 2 Multi-Map Wormhole Navigation, Dynamic Doors, Zones & AprilTag Dock Visualizer" width="100%"/>
</div>

<details>
  <summary>🎬 <strong>View Animated End-to-End Multi-Map Demo (<code>assets/sim_demo.gif</code>)</strong> — Slow Zone Throttle → Door Closed Detour → Wormhole Switch → Low-Battery AprilTag Dock</summary>
  <div align="center">
    <br/>
    <img src="./assets/sim_demo.gif" alt="Animated ROS 2 Multi-Map Home Navigation Simulation Demo" width="100%"/>
  </div>
</details>

---

### ⚡ 60-Second Quickstart

```bash
# 1. Clone & enter workspace
git clone https://github.com/rahul-r-joshua/ROS2-MultiMap-Navigation-Masterclass.git ~/ros2_multimap_navigation_ws && cd ~/ros2_multimap_navigation_ws

# 2. Make automation scripts executable, install dependencies & build cleanly (--parallel-workers 2)
chmod +x scripts/*.sh scripts/*.py && bash scripts/install_dependencies.sh && bash scripts/build_all.sh

# 3. Configure environment & source install/setup.bash (ROS_DOMAIN_ID=42)
source scripts/setup_environment.sh

# 4. Run automated 55-check pre-flight verification suite (100% pass guarantee)
python3 scripts/verify_workshop4.py

# 5. Launch Master All-in-One Multi-Map Bringup (Ignition Gazebo + C++ Navigator + Nav2 + RViz2)
ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_cpp:=true
```

---

## 📌 Table of Contents
- [Project Overview](#project-overview)
- [System Architecture](#system-architecture)
- [Multi-Map & Door/Zone Simulation Visualizer](#simulation-visualizer)
- [Curriculum Progression (Workshops 1–4)](#curriculum-progression)
- [Big Home Floorplan (8 Rooms, 9 Doorways & 13 Semantic Locations)](#big-home-floorplan)
- [Repository & Workspace Structure](#workspace-structure)
- [Prerequisites](#prerequisites)
- [Installation & Workspace Setup](#installation-and-setup)
- [Automated Scripts & Utilities Reference](#automated-scripts-reference)
- [Detailed 11-Milestone Curriculum Walkthrough](#curriculum-walkthrough)
  - [🌐 Milestone 1: AWS-Style 8-Room Home World & Multi-Backend Launcher](#milestone-1)
  - [🗺️ Milestone 2: Tight Per-Room Maps (`0.025 m/px`), AMCL & SLAM Guide](#milestone-2)
  - [🗄️ Milestone 3: SQLite Wormhole Schema, Semantic Locations & DB APIs](#milestone-3)
  - [📡 Milestone 4: Custom Multi-Map, Patrol, Door, Zone & Battery Interfaces](#milestone-4)
  - [🧠 Milestone 5: Dual-Stack C++ & Python Navigators, Preemption & Clients](#milestone-5)
  - [🚀 Milestone 6: Simulated Robot Master Bringup & Cross-Room Navigation](#milestone-6)
  - [🚪 Milestone 7: Dynamic Doors, Wait-at-Door, RViz Toggle & LiDAR Self-Healing](#milestone-7)
  - [🚧 Milestone 8: Per-Room Keep-Out (`NO_GO`) & Speed-Zone (`SLOW_ZONE`) Polygons](#milestone-8)
  - [🔋 Milestone 9: Battery Watchdog, `--force`, `/swap_battery` & AprilTag Precision Dock](#milestone-9)
  - [🚓 Milestone 10: Multi-Waypoint Patrol Tours (`PatrolRooms`) & Schedules](#milestone-10)
  - [🍓 Milestone 11: Real Physical Robot Hardware Deployment (Raspberry Pi 4/5)](#milestone-11)
- [Complete 11-Milestone Curriculum Matrix](#curriculum-matrix)
- [Multi-Simulator, Language & Real Hardware Launch Matrix (8 Configurations)](#simulator-matrix)
- [Automated Master Test Suite (55/55 Checks Passed)](#automated-test-suite)
- [Architectural Deep Dives & Full Source Manual (`src/README.md`)](#architectural-deep-dives)
- [Frequently Asked Questions (FAQ)](#faq)
- [Author & Maintainer](#author-and-support)

---

## <a id="project-overview" name="project-overview"></a>🦾 Project Overview

This repository provides a complete, modular **Multi-Map Autonomous Navigation** software stack built on **ROS 2 Humble**. Extending **Workshop 3** (`ros2_autonomous_navigation_ws`) without modifying its 10 core robot/Nav2 packages, Workshop 4 introduces `mobile_robot_multimap` alongside extended `mobile_robot_msgs` IDL contracts so an autonomous mobile robot (AMR) can route continuously across rooms, dynamically load room occupancy grids into `map_server` + AMCL at doorways, detect/replan around shut doors, obey per-room hazards and speed zones, monitor battery runtime with AprilTag `36h11` docking, execute scheduled patrols, and deploy identically onto physical Raspberry Pi hardware.

### 🌟 Key Highlights:

* 🧠 **Dual-Stack Parity (Modern C++ & Python)**: Identical full-feature `multi_map_navigator` and `battery_dock_manager` implementations in C++ (`use_cpp:=true`, default) and Python (`use_py:=true`), sharing modular libraries (`DoorManager`, `ZoneManager`, `BatteryGuard`, `PatrolManager`, `WormholeDatabase`).
* 🗺️ **Seamless 8-Room Wormhole Routing**: SQLite relational graph (`rooms`, `wormholes`, `locations`, `zones`) powering Dijkstra shortest-path planning across an AWS-style `24.2m × 18.2m` home (`big_home.world`) with `5 Hz` automatic doorway map switching (`map_server/load_map` + `/initialpose`).
* 🚪 **Dynamic Doors & LiDAR Self-Healing**: Click interactive cubes directly in RViz2 (**Interact** mode), call `/set_wormhole_state`, trigger mid-run detouring or `0.85 m` wait-at-closed-door behavior, and auto-detect physically blocked doorways on `/scan` (`/probe_door`).
* 🚧 **Semantic `NO_GO` & `SLOW_ZONE` Polygons**: Dynamically inject `/zone_obstacles_cloud` keep-out masks into Nav2 costmaps, auto-throttle `FollowPath.desired_linear_vel` inside caution zones, and draw zones interactively in RViz (`--click`).
* 🔋 **Battery Watchdog & Stage-2 AprilTag Precision Dock**: Continuous battery depletion simulation, round-trip energy validation with automatic dock detour & mission auto-resume, `--force` + `/swap_battery` recovery, and camera AprilTag `36h11` ID=0 (with TF2 + LiDAR fallback) precision seating.
* 🚓 **Scheduled Multi-Room Patrols (`PatrolRooms`)**: Sequential multi-stop patrols with `--loops`, `--dwell`, `--return-dock`, and cron-style `--schedule` intervals.
* 🍓 **Multi-Simulator + Raspberry Pi Edge Hardware**: Switch cleanly between `classic`, `ign`, `gz`, and headless Raspberry Pi 4/5 hardware (`hardware_multimap_navigation.launch.py`) over `ROS_DOMAIN_ID=42`.
* 🧪 **55-Check Automated Verification & Modular Walkthrough**: Complete line-by-line code, CMake, YAML, SQL, and verification manual inside [`src/README.md`](src/README.md), validated by [`scripts/verify_workshop4.py`](scripts/verify_workshop4.py).

---

## <a id="system-architecture" name="system-architecture"></a>🏗️ System Architecture

<p align="center">
  <img src="./assets/system_architecture.svg" alt="ROS 2 Multi-Map Autonomous Navigation System Architecture (5-Layer Stack)" width="100%"/>
</p>

```mermaid
flowchart TD
    Clients["CLI Clients / RViz2 Goal & Interact Cubes<br/>multi_map_client · send_multimap_goal.py · wormhole_recorder"] --> NavNode["multi_map_navigator (C++ / Python)<br/>/multi_map_navigate · /patrol_rooms · /navigate_to_pose proxy"]
    SQLiteDB[("wormholes.db (SQLite3)<br/>8 Rooms · 18 Wormholes · 13 Locations · Zones")] <--> NavNode

    NavNode -->|"Dijkstra + DoorManager"| DoorCtl["/set_wormhole_state · /probe_door<br/>/closed_doors_cloud + RViz Cubes"]
    NavNode -->|"ZoneManager"| ZoneCtl["/set_zone · /zone_obstacles_cloud<br/>SLOW_ZONE Speed Throttling"]
    NavNode <-->|"BatteryGuard"| BatMgr["battery_dock_manager (C++ / Python)<br/>/battery_state · /dock_now · AprilTag 36h11"]

    NavNode -->|"Threshold Cross -> load_map + /initialpose"| AMCL["map_server + nav2_amcl (0.025 m/px)"]
    DoorCtl --> Nav2["Nav2 Stack (multimap_nav2_params.yaml)<br/>door_barrier_layer · keepout_zones"]
    ZoneCtl --> Nav2
    AMCL --> Nav2
    NavNode -->|"Goals -> /bt_navigator/navigate_to_pose"| Nav2

    Nav2 -->|"/cmd_vel_nav -> twist_mux -> /cmd_vel"| SimOrHW["Gazebo (classic / ign / gz) OR<br/>Raspberry Pi Real Robot Hardware"]
```

---

## <a id="curriculum-progression" name="curriculum-progression"></a>🧭 Curriculum Progression (Workshops 1–4)

| Workshop | Focus | Repository / Workspace |
| :--- | :--- | :--- |
| **Workshop 1** | ROS 2 Humble Core (Nodes, Topics, Services, Actions, `max_speed` Params) | [ROS2-Robotics-Masterclass](https://github.com/rahul-r-joshua/ROS2-Robotics-Masterclass) (`ros2_basics_ws`) |
| **Workshop 2** | 4-Wheel URDF Robot, Gazebo Physics, Kinematics, Controllers | [ROS2-Mobile-Robot-Masterclass](https://github.com/rahul-r-joshua/ROS2-Mobile-Robot-Masterclass) (`ros2_mobile_robot_ws`) |
| **Workshop 3** | SLAM, AMCL, Costmaps, Custom C++ Planners & Controllers, Nav2 | [ROS2-Autonomous-Navigation-Masterclass](https://github.com/rahul-r-joshua/ROS2-Autonomous-Navigation-Masterclass) (`ros2_autonomous_navigation_ws`) |
| **Workshop 4** | **Multi-Map Navigation, LiDAR Self-Healing Doors, Semantic Zones, Patrols, AprilTag Dock & Real Hardware** | **[ROS2-MultiMap-Navigation-Masterclass](https://github.com/rahul-r-joshua/ROS2-MultiMap-Navigation-Masterclass)** (`ros2_multimap_navigation_ws`) |

---

## <a id="big-home-floorplan" name="big-home-floorplan"></a>🏡 Big Home Floorplan (8 Rooms, 9 Doorways & 13 Semantic Locations)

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

* **8 Rooms**: `hall`, `bedroom_1`, `bathroom`, `bedroom_2`, `study`, `bedroom_3`, `dining_room`, `kitchen`
* **9 Physical Doorways (18 Directed Wormholes)**: `hall <-> bedroom_1`, `hall <-> bathroom`, `hall <-> bedroom_2`, `hall <-> study`, `hall <-> bedroom_3`, `hall <-> dining_room`, `hall <-> kitchen`, `bedroom_3 <-> dining_room`, `dining_room <-> kitchen` *(walls between `study <-> bedroom_1`, `study <-> bedroom_3`, and `kitchen <-> bedroom_2` are solid interior walls)*.
* **13 Semantic Locations**: `charging_dock`, `hall_center`, `sofa`, `tv_area`, `master_bed`, `guest_bed`, `kids_bed`, `bathroom`, `study_desk`, `home_gym`, `dining_table`, `kitchen_counter`, `fridge`

---

## <a id="workspace-structure" name="workspace-structure"></a>📁 Repository & Workspace Structure

```text
ros2_multimap_navigation_ws/
├── assets/                                      # Project Architecture SVGs & Animated Simulation Demo GIF
│   ├── simulation_demo.svg                      # Animated 8-room Big Home, Door/Zone & Dock SVG visualizer
│   ├── system_architecture.svg                  # 5-Layer Multi-Map, Nav2 & Hardware Architecture blueprint
│   └── sim_demo.gif                             # 72-frame animated multi-room navigation + detour + dock demo
├── scripts/                                     # Master Workspace Automation Suite
│   ├── install_dependencies.sh                  # Installs ROS 2 Humble, SQLite3, OpenCV, Nav2, Gazebo & rosdep
│   ├── setup_environment.sh                     # Sets ROS_DOMAIN_ID=42, ROS_LOCALHOST_ONLY=0 & sources env
│   ├── build_all.sh                             # Two-stage topological colcon build + wormholes.db init
│   ├── clean_build.sh                           # Clean purge (build/install/log) and complete rebuild
│   ├── setup_and_build.sh                       # Convenience wrapper (build/clean + setup + verify)
│   └── verify_workshop4.py                      # Automated 55-check pre-flight verification suite (100% pass)
├── src/
│   ├── README.md                                # ★ In-depth step-by-step 11-milestone code & instruction manual ★
│   ├── mobile_robot_description/                # Workshop 3 base: 3D URDF/Xacro, sensors & simulation launchers
│   ├── mobile_robot_controller/                 # Workshop 3 base: ros2_control diff_drive params & twist_mux
│   ├── mobile_robot_gazebo/                     # Workshop 3 base: Gazebo simulation worlds
│   ├── mobile_robot_mapping/                    # Workshop 3 base: SLAM Toolbox configs & launchers
│   ├── mobile_robot_localization/               # Workshop 3 base: AMCL & EKF localization launchers
│   ├── mobile_robot_planning/                   # Workshop 3 base: Custom C++ A* & Dijkstra Nav2 planners
│   ├── mobile_robot_motion/                     # Workshop 3 base: Custom C++ Pure Pursuit & PD controllers
│   ├── mobile_robot_navigation/                 # Workshop 3 base: Core Nav2 configs & mission launchers
│   ├── mobile_robot_bringup/                    # Workshop 3 base: simulate_robot & real_robot hardware launchers
│   ├── mobile_robot_firmware/                   # Workshop 3 base: Arduino/ESP32 firmware & serial bridge
│   ├── mobile_robot_msgs/                       # [Milestone 4] Custom Multi-Map, Patrol, Door, Zone & Battery IDLs
│   └── mobile_robot_multimap/                   # [Milestones 1–11] ★ ALL WORKSHOP 4 ASSETS & CODE LIVE HERE ★
│       ├── maps/                                # 8 tight 0.025 m/px per-room maps (.yaml + .pgm)
│       ├── worlds/                              # big_home.world (24.2m × 18.2m 8-room AWS-style home)
│       ├── models/                              # 68 AWS residential props + big_home_floor + charging_dock
│       ├── include/mobile_robot_multimap/       # C++ headers (WormholeDatabase, Navigator, Door/Zone/Battery/Patrol)
│       ├── src/                                 # C++ implementations & CLI nodes (navigator, dock_mgr, client, recorder)
│       ├── mobile_robot_multimap/               # Modular Python package (wormhole_db, rviz_markers, door/zone/battery/patrol)
│       ├── scripts/                             # Python executables (navigator, dock_mgr, send_multimap_goal, recorder)
│       ├── config/                              # multimap_nav2_params.yaml & multimap_amcl.yaml
│       ├── rviz/                                # multimap_navigation.rviz (HUD + Interact + Nav2 panels)
│       ├── database/                            # schema.sql, wormholes_seed.sql & wormholes.db
│       └── launch/                              # multimap_world, multi_map_navigation_bringup & hardware_multimap_navigation
├── .gitignore
└── README.md                                    # Main Project Portal & Quick Reference Guide (this file)
```

---

## <a id="prerequisites" name="prerequisites"></a>📋 Prerequisites

* 🤖 **Foundation Workspace (Workshop 3 Prerequisite)**: [ROS2-Autonomous-Navigation-Masterclass](https://github.com/rahul-r-joshua/ROS2-Autonomous-Navigation-Masterclass)
* 🐧 **OS**: Ubuntu 22.04 LTS (Jammy Jellyfish)
* 🌐 **ROS 2**: Humble Hawksbill (`ros-humble-desktop`)
* 🐍 **Python**: 3.10+ (`transforms3d`, `pyserial`, `numpy`, `pyyaml`, `opencv-python`)
* ⚙️ **Compilers**: Modern C++17 (`gcc` / `g++` 11+) & `cmake` 3.8+
* 🗄️ **Database & Vision**: SQLite3 (`sqlite3`, `libsqlite3-dev`), OpenCV / AprilTag (`ros-humble-cv-bridge`, `libopencv-dev`), `ros-humble-interactive-markers`
* 🧭 **Nav2 & Localization**: `ros-humble-navigation2`, `ros-humble-nav2-bringup`, `ros-humble-slam-toolbox`, `ros-humble-robot-localization`, `ros-humble-nav2-amcl`
* 🎮 **Simulators**: Gazebo Classic 11 (`ros-humble-gazebo-ros-pkgs`), Ignition Fortress (`ros-gz`), Modern Gz Sim
* 🍓 **Optional Real-Robot Drivers**: `ros-humble-rplidar-ros`, `ros-humble-ydlidar-ros2-driver`, `ros-humble-v4l2-camera`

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
> `source scripts/setup_environment.sh` automatically sources `/opt/ros/humble/setup.bash`, exports `ROS_DOMAIN_ID=42` (`ROS_LOCALHOST_ONLY=0`), and sources `~/ros2_multimap_navigation_ws/install/setup.bash`. Build the workspace in Step 4 **before** sourcing it in Step 5.

> [!TIP]
> **Want to build `mobile_robot_multimap` step-by-step from scratch via [`src/README.md`](src/README.md)?**
> Back up all 12 cloned packages into `src_backup/` (with `COLCON_IGNORE`), purge caches, keep the 11 base packages in `src/`, and open a fresh terminal before starting Milestone 1 in [`src/README.md`](src/README.md):
> ```bash
> cd ~/ros2_multimap_navigation_ws && rm -rf build install log && mv src src_backup && touch src_backup/COLCON_IGNORE && mkdir -p src && cp -r src_backup/mobile_robot_{description,controller,bringup,firmware,gazebo,mapping,localization,planning,motion,navigation,msgs} src/ && cp src_backup/README.md src/
> ```
> To restore the full cloned workspace anytime:
> ```bash
> cd ~/ros2_multimap_navigation_ws && rm -rf src build install log && mv src_backup src && rm -f src/COLCON_IGNORE && bash scripts/build_all.sh
> ```

### 6️⃣ Run Automated 55-Check Verification Suite:
```bash
python3 scripts/verify_workshop4.py
```

---

## <a id="automated-scripts-reference" name="automated-scripts-reference"></a>🛠️ Automated Scripts & Utilities Reference

The [`scripts/`](scripts/) directory provides 6 portable automation tools:

| Script File | Type | Command | Description |
| :--- | :---: | :--- | :--- |
| [`install_dependencies.sh`](scripts/install_dependencies.sh) | **Shell** | `bash scripts/install_dependencies.sh` | Installs system libraries, SQLite3, OpenCV, Nav2, SLAM Toolbox, Gazebo plugins, optional LiDAR/camera drivers, `transforms3d`, `pyserial`, and `rosdep`. |
| [`setup_environment.sh`](scripts/setup_environment.sh) | **Shell** | `source scripts/setup_environment.sh` | Sets `ROS_DOMAIN_ID=42`, `ROS_LOCALHOST_ONLY=0`, and dynamically sources workspace overlays. |
| [`build_all.sh`](scripts/build_all.sh) | **Shell** | `bash scripts/build_all.sh` | Checks dependencies, builds `wormholes.db` if missing (with Python fallback), and runs two-stage topological `colcon build --symlink-install --parallel-workers 2`. |
| [`clean_build.sh`](scripts/clean_build.sh) | **Shell** | `bash scripts/clean_build.sh` | Purges `build/`, `install/`, and `log/` caches, then triggers a fresh `build_all.sh` (`--reset-db` rebuilds `wormholes.db`). |
| [`setup_and_build.sh`](scripts/setup_and_build.sh) | **Shell** | `./scripts/setup_and_build.sh --clean` | One-command wrapper combining `clean_build.sh`, `setup_environment.sh`, and `verify_workshop4.py`. |
| [`verify_workshop4.py`](scripts/verify_workshop4.py) | **Python** | `python3 scripts/verify_workshop4.py` | Runs the automated 55-check pre-flight suite validating packages, IDLs, assets, maps, DB, binaries, launches, scripts, and both READMEs. |

---

## <a id="curriculum-walkthrough" name="curriculum-walkthrough"></a>🗺️ Detailed 11-Milestone Curriculum Walkthrough

*(Full C++, Python, CMake, XML, SQL, YAML, RViz, and Launch implementations for every milestone below live inside [`src/README.md`](src/README.md).)*

### <a id="milestone-1" name="milestone-1"></a>🌐 Milestone 1: AWS-Style 8-Room Home World & Multi-Backend Launcher
* **Package**: `mobile_robot_multimap` & `mobile_robot_description`
* **Features**: Custom `24.2m × 18.2m` 8-room home (`big_home.world`) with 68 AWS residential props, AprilTag `36h11` ID=0 `charging_dock` model, and standalone spawner `multimap_world.launch.py` supporting `classic`, `ign`, and `gz` at any `(spawn_x, spawn_y, spawn_yaw)`.

```mermaid
flowchart TD
    WorldFile["big_home.world + 68 AWS Props + charging_dock"] --> GazeboServer["Gazebo Server (Classic / Ignition / Gz Sim)"]
    GazeboServer --> PhysicsEngine["Diff-Drive Physics + AprilTag 36h11 Dock"]
    GazeboServer --> SensorSim["LiDAR (/scan) + Camera (/camera/image_raw) + IMU"]
    SensorSim --> ROSBridge["ROS 2 Node Graph (/odom, /tf, /scan)"]
```

* **Option 1A — Gazebo Classic (`sim:=classic`)**:
  ```bash
  source /usr/share/gazebo/setup.bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=classic
  ```
* **Option 1B — Ignition Gazebo Fortress (`sim:=ign`, spawn in `bedroom_1`)**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=ign spawn_x:=-7.0 spawn_y:=6.5
  ```
* **Option 1C — Modern Gazebo (`sim:=gz`)**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 launch mobile_robot_multimap multimap_world.launch.py sim:=gz
  ```

---

### <a id="milestone-2" name="milestone-2"></a>🗺️ Milestone 2: Tight Per-Room Maps (`0.025 m/px`), AMCL & SLAM Guide
* **Package**: `mobile_robot_multimap` & `mobile_robot_mapping`
* **Features**: 8 high-resolution `0.025 m/px` room occupancy grids (`hall_map` through `kitchen_map`), dedicated `multimap_amcl.yaml` particle-filter configuration, and room-by-room `slam_toolbox` mapping workflow.

```mermaid
flowchart TD
    GazeboWorld["Room Spawn (spawn_x, spawn_y)"] --> SlamToolbox["slam_toolbox (async_slam_toolbox_node)"]
    SlamToolbox --> SavedMaps["8 Tight Room Maps (hall_map .. kitchen_map .yaml/.pgm)"]
    SavedMaps --> MapServer["nav2_map_server + multimap_amcl.yaml"]
```

* **Launch SLAM Toolbox Against Any Room**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 launch mobile_robot_mapping slam.launch.py
  ```
* **Verify AMCL + `map_server` on `hall_map.yaml`**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 launch mobile_robot_localization global_localization.launch.py map:=$(ros2 pkg prefix mobile_robot_multimap --share)/maps/hall_map.yaml params_file:=$(ros2 pkg prefix mobile_robot_multimap --share)/config/multimap_amcl.yaml use_sim_time:=true
  ```

---

### <a id="milestone-3" name="milestone-3"></a>🗄️ Milestone 3: SQLite Wormhole Schema, Semantic Locations & DB APIs
* **Package**: `mobile_robot_multimap`
* **Features**: Relational SQLite schema (`rooms`, `wormholes`, `locations`, `zones`), 9 doorways / 18 directed edges + 13 semantic targets, C++ `WormholeDatabase` (`Dijkstra`), Python `wormhole_db.py`, and interactive `wormhole_recorder` CLI (`C++` & `Python`).

```mermaid
flowchart TD
    SQLFiles["schema.sql + wormholes_seed.sql"] --> SQLiteBuild["wormholes.db (8 Rooms · 18 Wormholes · 13 Locations · 2 Zones)"]
    SQLiteBuild --> DBLibs["C++ wormhole_db_lib + Python wormhole_db.py"]
    DBLibs --> DijkstraGraph["Dijkstra Shortest Route + wormhole_recorder CLI"]
```

* **Inspect Rooms, Wormholes, Locations & Zones (`wormhole_recorder` C++ / Python)**:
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

---

### <a id="milestone-4" name="milestone-4"></a>📡 Milestone 4: Custom Multi-Map, Patrol, Door, Zone & Battery Interfaces
* **Package**: `mobile_robot_msgs`
* **Features**: Custom ROS 2 IDL definitions compiled for both `rclcpp` and `rclpy`: `MultiMapNavigate.action`, `PatrolRooms.action`, `SetWormholeState.srv`, `ProbeDoor.srv`, `SetZone.srv`, `SetBattery.srv`, `SetRobotMode.srv`, and `RobotStatus.msg`.

```mermaid
flowchart TD
    Actions["MultiMapNavigate.action + PatrolRooms.action"] --> MsgPkg["mobile_robot_msgs ROSIDL Build"]
    Services["SetWormholeState + ProbeDoor + SetZone + SetBattery + SetRobotMode"] --> MsgPkg
    Telemetry["RobotStatus.msg"] --> MsgPkg
```

* **Inspect Generated Multi-Map Navigation & Patrol Interfaces**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 interface show mobile_robot_msgs/action/MultiMapNavigate
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 interface show mobile_robot_msgs/srv/SetZone
  ```

---

### <a id="milestone-5" name="milestone-5"></a>🧠 Milestone 5: Dual-Stack C++ & Python Navigators, Preemption & Clients
* **Package**: `mobile_robot_multimap`
* **Features**: Full-parity C++ (`multi_map_navigator`) and Python (`multi_map_navigator.py`) action servers, on-the-fly AMCL map switching, `/navigate_to_pose` + `/goal_pose` RViz bridge, live `max_speed`, goal preemption, and `multi_map_client` / `send_multimap_goal.py`.

```mermaid
flowchart TD
    ClientGoal["CLI Client / RViz Nav2 Goal"] --> Navigator["multi_map_navigator (C++ or Python)"]
    Navigator --> Dijkstra["Wormhole Graph Route"]
    Dijkstra --> Wormhole["Drive Threshold -> map_server/load_map + /initialpose"]
    Wormhole --> TargetGoal["Nav2 Goal in Target Room"]
```

* **Run Standalone Navigator & Test Goal Validation + Live `max_speed`**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap multi_map_navigator --ros-args -p database_path:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/database/wormholes.db -p maps_directory:=$HOME/ros2_multimap_navigation_ws/src/mobile_robot_multimap/maps
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 param set /multi_map_navigator max_speed 0.50
  ```

---

### <a id="milestone-6" name="milestone-6"></a>🚀 Milestone 6: Simulated Robot Master Bringup & Cross-Room Navigation
* **Package**: `mobile_robot_multimap`
* **Features**: Unified `multi_map_navigation_bringup.launch.py` orchestrating Gazebo (`classic`/`ign`/`gz`), AMCL, Nav2 (`multimap_nav2_params.yaml`), dual-stack navigator (`use_cpp:=true` or `use_py:=true`), battery dock manager, and respawn-enabled RViz2 HUD (`QT_QPA_PLATFORM=xcb`).

```mermaid
flowchart TD
    Bringup["multi_map_navigation_bringup.launch.py"] --> SimAndAMCL["multimap_world + map_server + amcl"]
    Bringup --> Nav2Stack["controller_server + planner_server + bt_navigator"]
    Bringup --> MultiMapNodes["multi_map_navigator + battery_dock_manager + rviz2"]
```

* **Terminal 1 — Master Bringup (`ign` + C++ or Python)**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_cpp:=true
  ```
* **Terminal 2 — Dispatch Cross-Room Goals (Semantic Location / Room / Exact Pose)**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap multi_map_client master_bed
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap send_multimap_goal.py kitchen_counter
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap multi_map_client bedroom_1 -6.5 6.0 1.57
  ```

---

### <a id="milestone-7" name="milestone-7"></a>🚪 Milestone 7: Dynamic Doors, Wait-at-Door, RViz Toggle & LiDAR Self-Healing
* **Package**: `mobile_robot_multimap`
* **Features**: Live doorway state (`/set_wormhole_state`, `set-door`, RViz **Interact** cube handles), animated red RViz door barriers + `/closed_doors_cloud` Nav2 barrier layer, `0.85 m` wait-at-closed-door + open-prefix corridor traversal, and `/scan` auto-detect closed doors (`/probe_door`).

```mermaid
flowchart TD
    DoorEvent["RViz Interact / /set_wormhole_state / LiDAR /scan"] --> DBUpdate["Update wormholes.db + /closed_doors_cloud"]
    DBUpdate --> RouteCheck{"Alternate Open Route?"}
    RouteCheck -->|"Yes"| Detour["Mid-Run Replan via Alternate Room"]
    RouteCheck -->|"No"| WaitDoor["Approach Open Prefix -> Wait 0.85m Outside Closed Door -> Resume on Open"]
```

* **Toggle Doorways & Probe Physical Clearance on LiDAR**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap wormhole_recorder set-door hall bedroom_1 closed
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap wormhole_recorder probe-door hall bedroom_3
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 service call /set_wormhole_state mobile_robot_msgs/srv/SetWormholeState "{from_map: 'hall', to_map: 'bedroom_1', is_open: true}"
  ```

---

### <a id="milestone-8" name="milestone-8"></a>🚧 Milestone 8: Per-Room Keep-Out (`NO_GO`) & Speed-Zone (`SLOW_ZONE`) Polygons
* **Package**: `mobile_robot_multimap`
* **Features**: SQLite `zones` polygons via `/set_zone` or `wormhole_recorder add-zone ... auto --click` (automatic room detection from clicked corners), `NO_GO` `/zone_obstacles_cloud` Nav2 keep-out mask, live `SLOW_ZONE` speed throttling, and clean `reset_zones_on_startup` defaults.

```mermaid
flowchart TD
    ZoneCmd["/set_zone OR add-zone auto --click"] --> ZoneCheck{"Zone Type"}
    ZoneCheck -->|"NO_GO"| CostmapMask["/zone_obstacles_cloud -> Nav2 keepout_zones Barrier"]
    ZoneCheck -->|"SLOW_ZONE"| SpeedLimit["Throttle FollowPath.desired_linear_vel on Entry -> Restore on Exit"]
```

* **Enable Seeded `NO_GO` Zone & Create a `SLOW_ZONE` or Click-Drawn Polygon**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 service call /set_zone mobile_robot_msgs/srv/SetZone "{action: 'enable', name: 'hall_wet_floor', room_name: 'hall', zone_type: 'NO_GO', polygon_json: '', speed_limit: 0.0}"
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap wormhole_recorder add-zone origin_caution hall SLOW_ZONE --poly "[[-1.0,-1.0],[1.0,-1.0],[1.0,1.0],[-1.0,1.0]]" --speed 0.18
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap wormhole_recorder add-zone spill_area auto NO_GO --click --points 4
  ```

---

### <a id="milestone-9" name="milestone-9"></a>🔋 Milestone 9: Battery Watchdog, `--force`, `/swap_battery` & AprilTag Precision Dock
* **Package**: `mobile_robot_multimap`
* **Features**: Runtime battery discharge simulator (`battery_dock_manager` C++ & Python), automatic low-battery return to `charging_dock` + mission resume after fast recharge, `--force` override + `/swap_battery`, `/set_robot_mode`, and Stage-1 Nav2 + Stage-2 AprilTag `36h11` (with TF2/LiDAR fallback) precision docking.

```mermaid
flowchart TD
    BatteryMon["Battery Watchdog (/battery_state)"] --> CheckBat{"Low Battery <= Threshold?"}
    CheckBat -->|"No or --force"| Mission["Continue Multi-Room Mission"]
    CheckBat -->|"Yes"| DockStage1["Stage 1: Route to charging_dock (4.70, -1.20)"]
    DockStage1 --> DockStage2["Stage 2: AprilTag 36h11 / TF2+LiDAR Alignment -> Recharge -> Auto-Resume"]
```

* **Simulate Low Battery, Trigger `--force` + `/swap_battery`, or Dock Precision Alignment**:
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
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 service call /swap_battery std_srvs/srv/Trigger "{}"
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 service call /dock_now std_srvs/srv/Trigger "{}"
  ```

---

### <a id="milestone-10" name="milestone-10"></a>🚓 Milestone 10: Multi-Waypoint Patrol Tours (`PatrolRooms`) & Schedules
* **Package**: `mobile_robot_multimap`
* **Features**: `PatrolRooms` action server executing multi-room/location tours (`--patrol`) with configurable `--loops`, `--dwell`, `--return-dock`, `--schedule` repeating intervals, `--force` support, and full system diagnostics.

```mermaid
flowchart TD
    PatrolCLI["--patrol stop1 stop2 ... --loops N --dwell S --return-dock --schedule T"] --> PatrolSrv["PatrolRooms Action Server"]
    PatrolSrv --> WaypointLoop["Route Stop i -> Dwell S sec -> Battery Check"]
    WaypointLoop --> DockReturn["Optional Dock Return -> Wait Schedule Interval T"]
```

* **Dispatch Multi-Room Patrols (C++ & Python) + Inspect System Telemetry**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap multi_map_client --patrol hall kitchen dining_room --loops 1 --dwell 2.0 --return-dock
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap send_multimap_goal.py --patrol bedroom_1 study dining_room --loops 2 --dwell 1.5 --schedule 60
  ```
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 topic echo --once /robot_status
  ```

---

### <a id="milestone-11" name="milestone-11"></a>🍓 Milestone 11: Real Physical Robot Hardware Deployment (Raspberry Pi 4/5)
* **Package**: `mobile_robot_multimap` & `mobile_robot_bringup`
* **Features**: Dedicated headless `hardware_multimap_navigation.launch.py` (`use_sim_time:=false`) bundling `real_robot.launch.py` base drivers, udev USB rules, optional single-command sensor flags (`launch_lidar`, `lidar_model:=rplidar|ydlidar`, `launch_camera`), and Wi-Fi `ROS_DOMAIN_ID=42` remote workstation RViz2 + CLI control.

```mermaid
flowchart LR
    PI["🍓 Raspberry Pi 4/5 (On Robot)<br/>hardware_multimap_navigation.launch.py<br/>(serial_bridge + diff_drive + LiDAR + AMCL + Nav2 + multi_map_navigator)"] <-->|"DDS / Wi-Fi<br/>ROS_DOMAIN_ID=42"| PC["💻 Workstation Laptop<br/>rviz2 + multi_map_client<br/>/probe_door & /set_zone"]
```

* **Raspberry Pi Terminal 1 — One-Command Hardware Multi-Map Stack (`use_sim_time:=false`)**:
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 launch mobile_robot_multimap hardware_multimap_navigation.launch.py use_cpp:=true port:=/dev/robot_mcu launch_lidar:=true lidar_model:=rplidar lidar_port:=/dev/rplidar launch_camera:=true video_device:=/dev/video0 use_rviz:=false
  ```
* **Raspberry Pi Terminal 2 — Standalone 2D LiDAR Driver (If launching sensors separately)**:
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
* **Remote Workstation PC — Launch RViz2 HUD & Send Hardware Goals (`ROS_DOMAIN_ID=42`)**:
  ```bash
  export ROS_DOMAIN_ID=42
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  QT_QPA_PLATFORM=xcb rviz2 -d ~/ros2_multimap_navigation_ws/src/mobile_robot_multimap/rviz/multimap_navigation.rviz
  ```
  ```bash
  export ROS_DOMAIN_ID=42
  source /opt/ros/humble/setup.bash
  source ~/ros2_multimap_navigation_ws/install/setup.bash
  ros2 run mobile_robot_multimap multi_map_client bedroom_1
  ```

---

## <a id="curriculum-matrix" name="curriculum-matrix"></a>📊 Complete 11-Milestone Curriculum Matrix

| Milestone | Module / Focus | Primary Topic / Feature | Language | Key Output Artifact |
| :---: | :--- | :--- | :---: | :--- |
| **🌐 M1** | `multimap_world.launch.py` | AWS 8-Room World & 68 Props Spawner | Python / SDF | `big_home.world`, 70 models, multi-backend launcher |
| **🗺️ M2** | `multimap_amcl.yaml` & `maps/` | `0.025 m/px` Room Maps & SLAM Guide | YAML / PGM | 8 per-room `.yaml`/`.pgm` maps + AMCL config |
| **🗄️ M3** | `wormhole_db` & `wormhole_recorder` | SQLite Graph, Dijkstra & CLI Recorder | SQL / C++ / Py | `wormholes.db`, `wormhole_db_lib`, `wormhole_recorder` |
| **📡 M4** | `mobile_robot_msgs` | Multi-Map, Patrol, Door, Zone & Battery IDLs | ROS 2 IDL | 2 Actions, 5 Services, `RobotStatus.msg` |
| **🧠 M5** | `multi_map_navigator` & Clients | Dual Action Servers, Map Switch, `max_speed` | C++ / Python | `multi_map_navigator`, `multi_map_client`, `send_multimap_goal.py` |
| **🚀 M6** | `multi_map_navigation_bringup` | Unified Sim + AMCL + Nav2 + RViz2 HUD | Python / YAML | `multi_map_navigation_bringup.launch.py`, `multimap_nav2_params.yaml` |
| **🚪 M7** | `door_manager` | Dynamic Doors, RViz Cubes & LiDAR `/probe_door` | C++ / Python | `/set_wormhole_state`, `/probe_door`, `/closed_doors_cloud` |
| **🚧 M8** | `zone_manager` | `NO_GO` Keep-Out & `SLOW_ZONE` Polygons | C++ / Python | `/set_zone`, `/zone_obstacles_cloud`, live speed throttle |
| **🔋 M9** | `battery_guard` & `battery_dock_manager` | Battery Watchdog, `--force`, `/swap_battery`, AprilTag | C++ / Python | Auto-dock, Stage-2 AprilTag `36h11` + TF2 fallback |
| **🚓 M10** | `patrol_manager` | Scheduled Multi-Room Patrol Tours | C++ / Python | `PatrolRooms` action server (`--loops`, `--dwell`, `--schedule`) |
| **🍓 M11** | `hardware_multimap_navigation` | Real Robot Pi 4/5 Edge Deployment | Python / Shell | `hardware_multimap_navigation.launch.py`, udev rules, remote RViz2 |

---

## <a id="simulator-matrix" name="simulator-matrix"></a>🌐 Multi-Simulator, Language & Real Hardware Launch Matrix (8 Configurations)

| Stack | Simulator / Platform | Command |
| :---: | :--- | :--- |
| **C++** | **Gazebo Classic 11** | `source /usr/share/gazebo/setup.bash && source /opt/ros/humble/setup.bash && source ~/ros2_multimap_navigation_ws/install/setup.bash && ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=classic use_cpp:=true` |
| **Python** | **Gazebo Classic 11** | `source /usr/share/gazebo/setup.bash && source /opt/ros/humble/setup.bash && source ~/ros2_multimap_navigation_ws/install/setup.bash && ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=classic use_py:=true` |
| **C++** | **Ignition Gazebo** | `source /opt/ros/humble/setup.bash && source ~/ros2_multimap_navigation_ws/install/setup.bash && ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_cpp:=true` |
| **Python** | **Ignition Gazebo** | `source /opt/ros/humble/setup.bash && source ~/ros2_multimap_navigation_ws/install/setup.bash && ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=ign use_py:=true` |
| **C++** | **Modern Gazebo (Gz Sim)** | `source /opt/ros/humble/setup.bash && source ~/ros2_multimap_navigation_ws/install/setup.bash && ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_cpp:=true` |
| **Python** | **Modern Gazebo (Gz Sim)** | `source /opt/ros/humble/setup.bash && source ~/ros2_multimap_navigation_ws/install/setup.bash && ros2 launch mobile_robot_multimap multi_map_navigation_bringup.launch.py sim:=gz use_py:=true` |
| **C++** | **Real Robot Hardware** | `source /opt/ros/humble/setup.bash && source ~/ros2_multimap_navigation_ws/install/setup.bash && ros2 launch mobile_robot_multimap hardware_multimap_navigation.launch.py use_cpp:=true port:=/dev/ttyUSB0 use_rviz:=true` |
| **Python** | **Real Robot Hardware** | `source /opt/ros/humble/setup.bash && source ~/ros2_multimap_navigation_ws/install/setup.bash && ros2 launch mobile_robot_multimap hardware_multimap_navigation.launch.py use_py:=true port:=/dev/ttyUSB0 use_rviz:=true` |

---

## <a id="automated-test-suite" name="automated-test-suite"></a>🧪 Automated Master Test Suite (55/55 Checks Passed)

Validate all 12 ROS 2 packages, 8 custom IDL types, world/charging dock assets, 8 room maps, Nav2/AMCL/RViz configs, SQLite database counts, all 8 compiled C++/Python executables, 3 launch files, all automation scripts, and syntax of both `README.md` and `src/README.md`:

```bash
python3 scripts/verify_workshop4.py
```
*(Cloned repositories pass **55/55 checks (100.0%)**; manual copy-paste builds without repo docs cleanly skip doc checks and pass **52/52 checks (100.0%)**.)*

---

## <a id="architectural-deep-dives" name="architectural-deep-dives"></a>📚 Architectural Deep Dives & Full Source Manual (`src/README.md`)

👉 **For the complete, line-by-line engineering manual containing all source files, progressive CMake recipes, database schemas, Nav2 costmap barriers, individual milestone verification walkthroughs, and troubleshooting matrices, open:**
[📖 Master In-Depth Workshop 4 Implementation Guide (`src/README.md`)](src/README.md)

### Inside `src/README.md`:
* **🪜 Progressive Step-by-Step Build (Steps 0–11)**: Every header, `.cpp`, `.py`, `.sql`, `.yaml`, `.launch.py`, `.rviz`, and `CMakeLists.txt` written modularly per milestone.
* **🔬 Complete Verification Protocols**: Individual offline and live verification commands across both `use_cpp:=true` and `use_py:=true`.
* **🗄️ `wormholes.db` Lifecycle & Quick Reference Cheat Sheet**: Every action, service, topic, parameter, and live CLI flag documented side-by-side.
* **🛠️ Full `scripts/` Source Code**: Ready-to-copy copies of all 6 workspace automation scripts.

---

## <a id="faq" name="faq"></a>💡 Frequently Asked Questions (FAQ)

| # | Question / Issue | Root Cause | Instant Resolution |
| :-: | :--- | :--- | :--- |
| **1** | **`The passed service type is invalid` or `ImportError` mentioning `ros2_autonomous_navigation_ws`?** | Terminal previously sourced Workshop 3 whose `mobile_robot_msgs` lacks Workshop 4 interfaces. | Open a **fresh terminal tab** and source only `/opt/ros/humble/setup.bash` + `~/ros2_multimap_navigation_ws/install/setup.bash`. |
| **2** | **`worldToMap failed: ... off the global costmap` when clicking Nav2 Goal?** | Goal sent before AMCL processed `/initialpose` or routed past `multi_map_navigator`. | Wait ~2 s after `[amcl] Setting pose` before clicking a cross-room goal; `multi_map_navigator` handles `/navigate_to_pose` & `/goal_pose`. |
| **3** | **Robot halts mid-room with `[DEPLETED] BAT 0%`?** | Forced goal (`--force`) drained battery to `<= 0.5%`. | Call `ros2 service call /swap_battery std_srvs/srv/Trigger "{}"` — mission resumes automatically at `100%`. |
| **4** | **Door re-opened (`is_open: true`) but global planner still detours?** | Costmap cached `door_barrier_layer` points before clearing. | `handleSetWormholeState` clears costmaps automatically; manually clear via `/global_costmap/clear_entirely_global_costmap` if needed. |
| **5** | **Zombie Gazebo or node processes blocking a new launch?** | Background `gzserver`, `ign`, or FastDDS process left running. | Run `for p in gzserver gzclient ign ruby rviz2 multi_map_navigator battery_dock_manager; do pkill -KILL -f "$p" 2>/dev/null; done`. |
| **6** | **How do I toggle doors or draw hazards directly in RViz2?** | Built-in InteractiveMarkers & `/clicked_point` integration. | Use RViz2 **Interact** tool on doorway cubes to toggle open/closed, or **Publish Point** with `wormhole_recorder add-zone ... auto --click --points 4`. |

---

## <a id="author-and-support" name="author-and-support"></a>👤 Author & Maintainer

**Rahul Ramasamy**

* 🐙 **GitHub**: [https://github.com/rahul-r-joshua](https://github.com/rahul-r-joshua)
* 🌐 **Portfolio**: [https://rahul-r-joshua.github.io/portfolio/](https://rahul-r-joshua.github.io/portfolio/)
* 💼 **LinkedIn**: [https://www.linkedin.com/in/rahul-ramasamy-in/](https://www.linkedin.com/in/rahul-ramasamy-in/)
* 📧 **Email**: rahul.r.joshua123@gmail.com

---

### 💬 Support & Contact
For any bugs, feature requests, or questions regarding ROS 2 Multi-Map Autonomous Navigation, feel free to open an issue or connect on LinkedIn.

<div align="center">
  <sub>Engineered for the ROS 2 Autonomous Robotics Community.</sub>
</div>
