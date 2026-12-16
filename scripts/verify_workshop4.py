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
