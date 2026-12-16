#!/usr/bin/env bash
# Idempotent installer: ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL, ardupilot_gz workspace
# and the extra packages used by the coursework. Safe to re-run; finished steps are skipped.
# Usage: ./scripts/install_environment.sh   (log is written to $INSTALL_LOG)
set -euo pipefail

ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
XRCE_GEN_DIR="${XRCE_GEN_DIR:-$HOME/Micro-XRCE-DDS-Gen}"
INSTALL_LOG="${INSTALL_LOG:-$HOME/uav_install.log}"
# ros_gz_bridge compiles huge generated files (~2 GB RAM per compiler); with < 16 GB RAM
# parallel jobs are killed by the OOM killer, so build one package with two jobs at a time.
BUILD_JOBS="${BUILD_JOBS:-2}"
export GZ_VERSION=harmonic

exec > >(tee -a "$INSTALL_LOG") 2>&1
step() { echo; echo "=== [$(date +%T)] $* ==="; }

step "Checking Ubuntu version"
if [ "$(lsb_release -rs)" != "22.04" ]; then
    echo "Ubuntu 22.04 is required for ROS 2 Humble, found $(lsb_release -rs)"; exit 1
fi

step "Base tools"
sudo apt-get update
sudo apt-get install -y curl gnupg lsb-release software-properties-common git tmux \
    python3-pip python3-vcstool python3-rosdep python3-colcon-common-extensions \
    default-jre rapidjson-dev

step "ROS 2 Humble"
if [ ! -f /opt/ros/humble/setup.bash ]; then
    sudo add-apt-repository -y universe
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt-get update
    sudo apt-get install -y ros-humble-desktop ros-dev-tools
fi

step "Gazebo Harmonic"
if ! dpkg -s gz-harmonic > /dev/null 2>&1; then
    sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
    sudo apt-get update
    sudo apt-get install -y gz-harmonic
fi

step "Coursework extras"
sudo apt-get install -y ros-humble-cartographer-ros ros-humble-cartographer \
    python3-pytest python3-pytest-cov python3-matplotlib python3-yaml python3-numpy flake8

step "Micro-XRCE-DDS-Gen (needed by ArduPilot DDS build)"
if [ ! -x "$XRCE_GEN_DIR/scripts/microxrceddsgen" ]; then
    git clone --recurse-submodules https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git \
        "$XRCE_GEN_DIR"
    (cd "$XRCE_GEN_DIR" && ./gradlew assemble)
fi
export PATH="$XRCE_GEN_DIR/scripts:$PATH"
grep -q 'Micro-XRCE-DDS-Gen/scripts' "$HOME/.bashrc" \
    || echo "export PATH=\"$XRCE_GEN_DIR/scripts:\$PATH\"" >> "$HOME/.bashrc"

step "ardupilot_gz workspace sources"
mkdir -p "$ARDU_WS/src"
if [ ! -d "$ARDU_WS/src/ardupilot_gz" ]; then
    git clone https://github.com/ArduPilot/ardupilot_gz.git "$ARDU_WS/src/ardupilot_gz"
fi
(cd "$ARDU_WS" && vcs import --recursive --skip-existing src \
    < src/ardupilot_gz/ros2_gz.repos)

step "ArduPilot prerequisites"
if ! command -v mavproxy.py > /dev/null 2>&1 && [ ! -x "$HOME/.local/bin/mavproxy.py" ]; then
    (cd "$ARDU_WS/src/ardupilot" && Tools/environment_install/install-prereqs-ubuntu.sh -y)
fi

step "rosdep"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
(cd "$ARDU_WS" && rosdep install --from-paths src --ignore-src -r -y)

step "colcon build"
set +u
(cd "$ARDU_WS" && MAKEFLAGS="-j$BUILD_JOBS" colcon build \
    --packages-up-to ardupilot_gz_bringup --parallel-workers 1 \
    --cmake-args -DBUILD_TESTING=OFF)
set -u

step "Done. Environment: source /opt/ros/humble/setup.bash && source $ARDU_WS/install/setup.bash"
