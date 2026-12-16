#!/usr/bin/env bash
# Start Gazebo + ArduPilot SITL + DDS bridge in the tmux session "sim".
# Usage: ./scripts/start_sim.sh [--gui] [--gui-software] [--rviz]
#   default:        headless Gazebo server (used for automated runs)
#   --gui:          also open the Gazebo window (demonstration), GPU-rendered
#   --gui-software: open the Gazebo window with software OpenGL (if the GPU window fails)
#   --rviz:         open RViz
#
# Windows of the tmux session: server (gz sim -s), robot (SITL, DDS agent, bridges),
# gui (gz sim -g, optional).
#
# The server always renders sensors with software OpenGL (LIBGL_ALWAYS_SOFTWARE=1):
# under WSL2 the D3D12 GPU driver crashes the GPU LiDAR render context (segfault with both
# ogre2 and ogre), so the server never uses the GPU. See README, "WSL2 rendering".
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/sim_env.sh"

USE_GUI=false
GUI_SOFTWARE=0
USE_RVIZ=false
for argument in "$@"; do
    case "$argument" in
        --gui) USE_GUI=true ;;
        --gui-software) USE_GUI=true; GUI_SOFTWARE=1 ;;
        --rviz) USE_RVIZ=true ;;
        *) echo "Unknown argument: $argument"; exit 2 ;;
    esac
done

SPAWN_X="$(sim_config_value spawn_x)"
SPAWN_Y="$(sim_config_value spawn_y)"
SPAWN_YAW="$(sim_config_value spawn_yaw)"
LIDAR_DIM="$(sim_config_value lidar_dim)"
WORLD_FILE="$(ros2 pkg prefix ardupilot_gz_gazebo)/share/ardupilot_gz_gazebo/worlds/$(sim_config_value world).sdf"
# SITL writes eeprom.bin, logs/, terrain/ and mav.* into its working directory; keep them
# out of the repository.
SITL_WORK_DIR="$SIM_LOG_DIR/sitl"
mkdir -p "$SIM_LOG_DIR" "$SITL_WORK_DIR"
STAMP="$(date +%Y%m%d_%H%M%S)"
SERVER_LOG="$SIM_LOG_DIR/gz_server_$STAMP.log"
LAUNCH_LOG="$SIM_LOG_DIR/launch_$STAMP.log"
GUI_LOG="$SIM_LOG_DIR/gz_gui_$STAMP.log"
# Large window without side panels (screenshots for the report).
GUI_CONFIG="$REPO_ROOT/src/uav_mission/config/gazebo_gui.config"
ENV_CMD="source '$REPO_ROOT/scripts/sim_env.sh'"

"$REPO_ROOT/scripts/stop_sim.sh" > /dev/null
sleep 2

tmux new-session -d -s sim -n server -c "$SITL_WORK_DIR" \
    "bash -c \"$ENV_CMD; LIBGL_ALWAYS_SOFTWARE=1 gz sim -v4 -s -r '$WORLD_FILE' 2>&1 | tee '$SERVER_LOG'; exec bash\""
tmux new-window -t sim -n robot -c "$SITL_WORK_DIR" \
    "bash -c \"$ENV_CMD; ros2 launch ardupilot_gz_bringup iris_maze.launch.py \
use_gz_sim_server:=false use_gz_sim_gui:=false rviz:=$USE_RVIZ \
lidar_dim:=$LIDAR_DIM x:=$SPAWN_X y:=$SPAWN_Y Y:=$SPAWN_YAW 2>&1 | tee '$LAUNCH_LOG'; exec bash\""
if [ "$USE_GUI" = true ]; then
    tmux new-window -t sim -n gui -c "$SITL_WORK_DIR" \
        "bash -c \"$ENV_CMD; LIBGL_ALWAYS_SOFTWARE=$GUI_SOFTWARE gz sim -v4 -g --gui-config '$GUI_CONFIG' 2>&1 | tee '$GUI_LOG'; exec bash\""
fi

echo "Simulation starting (gui=$USE_GUI, gui_software=$GUI_SOFTWARE, spawn x=$SPAWN_X y=$SPAWN_Y yaw=$SPAWN_YAW)"
echo "Logs: $SERVER_LOG, $LAUNCH_LOG"
echo "Attach: tmux attach -t sim (switch windows: Ctrl+B, N; detach: Ctrl+B, D)"
echo "Wait for readiness: ./scripts/wait_for_sim.sh"
