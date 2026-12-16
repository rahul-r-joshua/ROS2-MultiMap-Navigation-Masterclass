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
