#!/usr/bin/env bash
# Start Gazebo + ArduPilot SITL + DDS bridge in the tmux session "sim".
# Usage: ./scripts/start_sim.sh [--gui] [--gui-software | --gui-gpu] [--gui-panels] [--gui-demo]
#                               [--light-world] [--gui-engine=ogre|ogre2] [--rviz]
#   default:        headless Gazebo server (used for automated runs)
#   --gui:          also open the Gazebo window (demonstration): on the GPU if its driver
#                   works, otherwise on the CPU (scripts/gui_window.sh)
#   --gui-software: the window on the CPU, without trying the GPU; also combines with
#                   --gui-panels and --gui-demo
#   --gui-gpu:      the window on the GPU without the driver check (on the CPU if it crashes)
#   --gui-panels:   --gui with the standard side panels (component inspector, entity tree)
#   --gui-demo:     light window for recording the video (1280 x 720,
#                   minimal plugins: config/gazebo_gui_demo.config) and --light-world
#   --light-world:  load a copy of the world without sky and sun shadows, scene state sent
#                   to the window at 30 Hz instead of 60 Hz (walls, physics, sensors and the
#                   LiDAR are unchanged; only what is drawn gets cheaper)
#   --gui-engine=E: render engine of the window (default ogre2)
#   --rviz:         open RViz
#
# Windows of the tmux session: server (gz sim -s), robot (SITL, DDS agent, bridges),
# gui (gz sim -g, optional).
#
# The server always renders sensors with software OpenGL (LIBGL_ALWAYS_SOFTWARE=1): under
# WSL2 the AMD D3D12 driver crashes both the GPU LiDAR and the window, with ogre2 and ogre
# (Mesa 23.2.1 and 25.0.7), and a crash of the server ends the flight. README, 2.3.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/sim_env.sh"

USE_GUI=false
GUI_RENDER=auto
USE_RVIZ=false
GUI_DEMO=false
GUI_PANELS=false
LIGHT_WORLD=false
GUI_ENGINE=""
for argument in "$@"; do
    case "$argument" in
        --gui) USE_GUI=true ;;
        --gui-software) USE_GUI=true; GUI_RENDER=software ;;
        --gui-gpu) USE_GUI=true; GUI_RENDER=gpu ;;
        --gui-panels) USE_GUI=true; GUI_PANELS=true ;;
        --gui-demo) USE_GUI=true; GUI_DEMO=true; LIGHT_WORLD=true ;;
        --light-world) LIGHT_WORLD=true ;;
        --gui-engine=*) GUI_ENGINE="${argument#--gui-engine=}" ;;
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
if [ "$GUI_DEMO" = true ]; then
    GUI_CONFIG="$REPO_ROOT/src/uav_mission/config/gazebo_gui_demo.config"
fi
if [ "$GUI_PANELS" = true ]; then
    PANELS_CONFIG="$SIM_LOG_DIR/gui_panels.config"
    # Left part of a 1920 x 1080 screen; RViz (config/demo.rviz) takes the rest. The size is
    # set here: WSLg crops a window resized from Windows instead of redrawing it.
    cat "$GUI_CONFIG" "$REPO_ROOT/src/uav_mission/config/gazebo_gui_panels.config" \
        | sed -e "s|<width>1600</width>|<width>${GUI_WIDTH:-1150}</width>|" \
              -e "s|<height>1000</height>|<height>${GUI_HEIGHT:-980}</height>|" > "$PANELS_CONFIG"
    GUI_CONFIG="$PANELS_CONFIG"
fi
if [ -n "$GUI_ENGINE" ]; then
    ENGINE_CONFIG="$SIM_LOG_DIR/gui_${GUI_ENGINE}.config"
    sed "s|<engine>ogre2</engine>|<engine>$GUI_ENGINE</engine>|" "$GUI_CONFIG" > "$ENGINE_CONFIG"
    GUI_CONFIG="$ENGINE_CONFIG"
fi
if [ "$LIGHT_WORLD" = true ]; then
    LIGHT_WORLD_FILE="$SIM_LOG_DIR/$(basename "$WORLD_FILE" .sdf)_light.sdf"
    python3 - "$WORLD_FILE" "$LIGHT_WORLD_FILE" <<'PYTHON'
import re
import sys
source, target = sys.argv[1:3]
with open(source, encoding='utf-8') as stream:
    world = stream.read()
world = re.sub(r'<sky>\s*</sky>|<sky/>', '', world)
world = re.sub(r'(<light[^>]*>\s*<cast_shadows>)true(</cast_shadows>)', r'\1false\2', world)
world = re.sub(r'(name="gz::sim::systems::SceneBroadcaster">)',
               r'\1\n      <state_hz>30</state_hz>', world)
with open(target, 'w', encoding='utf-8') as stream:
    stream.write(world)
PYTHON
    WORLD_FILE="$LIGHT_WORLD_FILE"
fi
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
        "bash -c \"$ENV_CMD; '$REPO_ROOT/scripts/gui_window.sh' '$GUI_CONFIG' $GUI_RENDER 2>&1 | tee '$GUI_LOG'; exec bash\""
fi

echo "World: $WORLD_FILE"
echo "Simulation starting (gui=$USE_GUI, gui_render=$GUI_RENDER, gui_demo=$GUI_DEMO, spawn x=$SPAWN_X y=$SPAWN_Y yaw=$SPAWN_YAW)"
echo "Logs: $SERVER_LOG, $LAUNCH_LOG"
if [ "$USE_GUI" = true ]; then
    echo "Window log: $GUI_LOG"
fi
echo "Attach: tmux attach -t sim (switch windows: Ctrl+B, N; detach: Ctrl+B, D)"
echo "Wait for readiness: ./scripts/wait_for_sim.sh"
