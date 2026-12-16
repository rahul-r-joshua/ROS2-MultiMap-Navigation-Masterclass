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
