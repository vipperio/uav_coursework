#!/usr/bin/env bash
# Run flake8 and all unit tests of uav_mission with coverage; no simulator needed.
#   core tests  - always (pure Python), coverage of uav_mission.core must be 100 %
#   node tests  - when ROS 2 and the ArduPilot workspace can be sourced (otherwise skipped);
#                 they create real rclpy nodes in a private DDS domain
# Prints the coverage of the whole package and of core separately.
# Usage: ./scripts/run_tests.sh [extra pytest arguments]
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PACKAGE_DIR="$REPO_ROOT/src/uav_mission"

echo "=== flake8 (max line length 99) ==="
python3 -m flake8 --config "$REPO_ROOT/.flake8" "$REPO_ROOT/src" "$REPO_ROOT/scripts"
echo "flake8: OK"

if [ -f /opt/ros/humble/setup.bash ] && [ -f "${ARDU_WS:-$HOME/ardu_ws}/install/setup.bash" ]
then
    set +u
    # shellcheck disable=SC1091
    source "$REPO_ROOT/scripts/sim_env.sh"
    set -u
else
    echo "ROS 2 environment not found: node tests will be skipped"
fi

cd "$PACKAGE_DIR"
export COVERAGE_FILE="${TMPDIR:-/tmp}/uav_mission.coverage"
echo "=== pytest, coverage of the whole package uav_mission ==="
python3 -m pytest test --cov=uav_mission --cov-branch --cov-report=term-missing \
    -p no:cacheprovider "$@"
echo "=== coverage of uav_mission.core (required: 100 %) ==="
python3 -m coverage report --include='*/uav_mission/core/*' --skip-covered \
    --show-missing --fail-under=100
