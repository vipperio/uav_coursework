#!/usr/bin/env bash
# Shared environment for the simulation scripts (sourced, not executed).
export ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
export GZ_VERSION=harmonic
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export REPO_ROOT
SIM_CONFIG="$REPO_ROOT/src/uav_mission/config/simulation.yaml"
export SIM_CONFIG
SIM_LOG_DIR="${SIM_LOG_DIR:-$HOME/.ros/uav_coursework}"
export SIM_LOG_DIR
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$ARDU_WS/install/setup.bash"
set -u
# robot_state_publisher (sdformat_urdf) gets the iris SDF with package://<pkg>/models/...
# URIs. libsdformat14 strips the scheme and searches the rest in SDF_PATH, so the share
# directories of those packages must be on SDF_PATH (and on GZ_SIM_RESOURCE_PATH for the
# meshes Gazebo loads from the same description), otherwise the description fails to
# parse, robot_state_publisher dies and the drone is never spawned.
for package in ardupilot_gazebo ardupilot_gz_description; do
    SDF_PATH="${SDF_PATH:+$SDF_PATH:}$ARDU_WS/install/$package/share"
    GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:+$GZ_SIM_RESOURCE_PATH:}$ARDU_WS/install/$package/share"
done
export SDF_PATH GZ_SIM_RESOURCE_PATH

sim_config_value() {
    python3 -c "import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))[sys.argv[2]])" \
        "$SIM_CONFIG" "$1"
}
