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
