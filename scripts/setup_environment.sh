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
