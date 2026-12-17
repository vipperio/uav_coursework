#!/usr/bin/env bash
# Demonstration of T4 for the video, in one command: Gazebo window with the camera set
# automatically, RViz with the SLAM map, margin zone, paths, track and checkpoints, and the
# T4 box at the given world coordinates.
# Usage: ./scripts/demo_t4.sh [X Y] [--leg N] [--camera VIEW] [--no-gazebo] [--no-rviz] [--light]
#                             [--gui-software] [--gui-engine=ogre|ogre2]
#   X Y          centre of the box in the Gazebo world frame, m (default: the T4 scenario,
#                (6.2; 1.2) on leg 1)
#   --leg N      the box stands on leg N (see run_mission.sh)
#   --camera V   follow (default), top, overview, leg1 (scripts/demo_camera.sh)
#   --no-gazebo  no Gazebo window (the smoothest RViz; record RViz only)
#   --no-rviz    no RViz (Gazebo window only)
#   --gui-software  Gazebo window on the CPU; without it the GPU is checked and used if its
#                driver works (scripts/gui_window.sh)
#   --light      reduced Gazebo window (gazebo_gui_demo.config, world without sky and shadows);
#                measured slower than the standard window under WSLg, so not the default
# The run journal goes to $SIM_LOG_DIR/demo_runs, not to experiments/, so a demonstration
# never changes the experiment tables. The simulation stays up after the landing (the final
# picture remains on screen); stop it with ./scripts/stop_mission.sh.
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$REPO_ROOT/scripts/sim_env.sh"

ARGS=(t4_dynamic_obstacle)
CAMERA=follow
GAZEBO=true
RVIZ=true
ENGINE=()
GUI_MODE=--gui-panels
RENDER=()
if [ $# -ge 2 ] && [[ "$1" =~ ^-?[0-9.]+$ ]] && [[ "$2" =~ ^-?[0-9.]+$ ]]; then
    ARGS+=(--obstacle "$1" "$2")
    shift 2
fi
while [ $# -gt 0 ]; do
    case "$1" in
        --leg) ARGS+=(--leg "$2"); shift ;;
        --camera) CAMERA="$2"; shift ;;
        --no-gazebo) GAZEBO=false ;;
        --no-rviz) RVIZ=false ;;
        --light) GUI_MODE=--gui-demo ;;
        --gui-software|--gui-gpu) RENDER=("$1") ;;
        --gui-engine=*) ENGINE=("$1") ;;
        *) echo "Unknown argument: $1"; exit 2 ;;
    esac
    shift
done
if [ "$GAZEBO" = true ]; then
    ARGS+=("$GUI_MODE" "${RENDER[@]}" --camera "$CAMERA" "${ENGINE[@]}")
else
    ARGS+=(--light-world)
fi
if [ "$RVIZ" = true ]; then
    ARGS+=(--demo-view)
fi
if [ "$GAZEBO" = true ] && [ "$RVIZ" = true ]; then
    ARGS+=(--windows side)
elif [ "$GAZEBO" = true ]; then
    ARGS+=(--windows gazebo)
else
    ARGS+=(--windows rviz)
fi
DEMO_ROOT="$SIM_LOG_DIR/demo_runs"
mkdir -p "$DEMO_ROOT"
"$REPO_ROOT/scripts/run_mission.sh" "${ARGS[@]}" --output-root "$DEMO_ROOT"

RUN_DIR="$DEMO_ROOT/t4_dynamic_obstacle/$(ls -t "$DEMO_ROOT/t4_dynamic_obstacle" | head -1)"
echo
echo "Run journal: $RUN_DIR"
echo "Metrics and events: python3 scripts/show_run.py $RUN_DIR"
echo "Figure:             python3 scripts/plot_run.py $RUN_DIR --out $RUN_DIR/map.png"
echo "Stop everything:    ./scripts/stop_mission.sh"
