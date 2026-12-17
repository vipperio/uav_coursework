#!/usr/bin/env bash
# One command for a whole run (NFR-1): simulation, SLAM, the mission nodes, the scenario.
# Usage: ./scripts/run_mission.sh SCENARIO [--gui | --gui-panels | --gui-demo] [--gui-software]
#                                 [--light-world] [--gui-engine=E] [--demo-view]
#                                 [--camera VIEW] [--windows LAYOUT] [--stop-at-end]
#                                 [--timeout SECONDS] [--obstacle X Y] [--leg N]
#                                 [--output-root DIR]
#   SCENARIO       scenario name (file config/scenarios/<name>.yaml) or a path to a file
#   --gui...       open the Gazebo window; --gui-demo: light window for the video, and
#                  --light-world, --gui-engine=E (see start_sim.sh)
#   --demo-view    open RViz with the demo layers (node demo_visualizer, config/demo.rviz):
#                  SLAM map, margin zone, LiDAR, current/first/replanned paths, track,
#                  checkpoints, obstacle
#   --camera VIEW  point the Gazebo camera when the window is up (scripts/demo_camera.sh)
#   --windows L    arrange the Gazebo and RViz windows (scripts/demo_windows.sh, WSLg only)
#   --stop-at-end  stop the simulation when the mission has finished
#   --timeout      wall-clock limit for the whole run, default 3600 s
#   --obstacle X Y centre of the scenario obstacle in the Gazebo world frame, m (scenarios
#                  with one obstacle, e.g. t4_dynamic_obstacle); default: the scenario file
#   --leg N        the obstacle stands on leg N (checkpoint N-1 -> N): it appears while the
#                  drone hovers at checkpoint N-1, before the leg starts (leg 1: 1 s after
#                  the start of the leg, as in T4); default: the scenario file
#   --output-root  where the run journal goes, default experiments/ of the repository
#                  (e.g. demonstration runs that must not join the experiment set)
# Result: experiments/<scenario>/<start time>/{metrics.json, telemetry.csv, events.jsonl,
#         paths.json, map.pgm, map.yaml}
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCENARIO="${1:?scenario name or file required, e.g. t2_route}"
shift
SIM_ARGS=()
STOP_AT_END=false
RUN_TIMEOUT=3600
OBSTACLE=()
OBSTACLE_LEG=""
OUTPUT_ROOT="$REPO_ROOT/experiments"
DEMO_VIEW=false
CAMERA_VIEW=""
WINDOW_LAYOUT=""
while [ $# -gt 0 ]; do
    case "$1" in
        --gui|--gui-software|--gui-gpu|--gui-panels|--gui-demo|--light-world|--gui-engine=*) SIM_ARGS+=("$1") ;;
        --demo-view) DEMO_VIEW=true ;;
        --camera) CAMERA_VIEW="$2"; shift ;;
        --windows) WINDOW_LAYOUT="$2"; shift ;;
        --stop-at-end) STOP_AT_END=true ;;
        --timeout) RUN_TIMEOUT="$2"; shift ;;
        --obstacle) OBSTACLE=("$2" "$3"); shift 2 ;;
        --leg) OBSTACLE_LEG="$2"; shift ;;
        --output-root) OUTPUT_ROOT="$(mkdir -p "$2" && cd "$2" && pwd)"; shift ;;
        *) echo "Unknown argument: $1"; exit 2 ;;
    esac
    shift
done
if [ -f "$SCENARIO" ]; then
    SCENARIO_FILE="$(cd "$(dirname "$SCENARIO")" && pwd)/$(basename "$SCENARIO")"
else
    SCENARIO_FILE="$REPO_ROOT/src/uav_mission/config/scenarios/$SCENARIO.yaml"
fi
[ -f "$SCENARIO_FILE" ] || { echo "No scenario file $SCENARIO_FILE"; exit 2; }

source "$REPO_ROOT/scripts/sim_env.sh"
# Always rebuild (about 2 s): the Python package is installed as a copy.
(cd "$REPO_ROOT" && colcon build --packages-select uav_mission > /dev/null) \
    || { echo "colcon build failed, see $REPO_ROOT/log/latest_build"; exit 1; }
set +u
# shellcheck disable=SC1091
source "$REPO_ROOT/install/setup.bash"
set -u

"$REPO_ROOT/scripts/stop_mission.sh" > /dev/null  # no node of a previous run may survive
"$REPO_ROOT/scripts/start_sim.sh" "${SIM_ARGS[@]}"
"$REPO_ROOT/scripts/wait_for_sim.sh"
if [ -n "$CAMERA_VIEW" ]; then
    "$REPO_ROOT/scripts/demo_camera.sh" "$CAMERA_VIEW" --wait 120 || true
fi
if [ "$DEMO_VIEW" = true ]; then
    # Started before the mission, so the visualizer sees the mission_started event.
    SHARE="$REPO_ROOT/install/uav_mission/share/uav_mission"
    VIEW_ENV="source '$REPO_ROOT/scripts/sim_env.sh'; set +u; source '$REPO_ROOT/install/setup.bash'"
    tmux new-window -t sim -n demo_view -c "$SIM_LOG_DIR" \
        "bash -c \"$VIEW_ENV; ros2 run uav_mission demo_visualizer --ros-args \
--params-file '$SHARE/config/mission.yaml' -p use_sim_time:=true; exec bash\""
    tmux new-window -t sim -n rviz -c "$SIM_LOG_DIR" \
        "bash -c \"$VIEW_ENV; '$REPO_ROOT/scripts/rviz_window.sh' \
'$SHARE/config/demo.rviz' '$WINDOW_LAYOUT' 2>&1 \
| tee '$SIM_LOG_DIR/rviz_demo.log'; exec bash\""
    echo "Demo view: RViz with config/demo.rviz (tmux windows demo_view, rviz)"
    sleep 8
fi
if [ -n "$WINDOW_LAYOUT" ]; then
    "$REPO_ROOT/scripts/demo_windows.sh" "$WINDOW_LAYOUT" || true
fi

STAMP="$(date +%Y%m%d_%H%M%S)"
OVERRIDES_FILE="$REPO_ROOT/install/uav_mission/share/uav_mission/config/no_overrides.yaml"
if [ ${#OBSTACLE[@]} -eq 2 ] || [ -n "$OBSTACLE_LEG" ]; then
    OVERRIDES_FILE="$SIM_LOG_DIR/overrides_$STAMP.yaml"
    python3 - "$OVERRIDES_FILE" "$OBSTACLE_LEG" "${OBSTACLE[@]}" <<'PYTHON'
import sys
path, leg, centre = sys.argv[1], sys.argv[2], [float(value) for value in sys.argv[3:]]
lines = ['/**:', '  ros__parameters:', '    obstacles:']
if centre:
    lines += [f'      x: [{centre[0]}]', f'      y: [{centre[1]}]']
if leg:
    leg = int(leg)
    if leg < 1:
        sys.exit('--leg must be >= 1')
    # A box that appears ahead of a drone already moving towards it is reached by the braking
    # distance (~0.3 m); placed during the hover, the leg is planned around it from the start.
    trigger = ('following', 1, 1.0) if leg == 1 else ('holding', leg - 1, 0.0)
    lines += [f'      trigger: [{trigger[0]}]', f'      trigger_leg: [{trigger[1]}]',
              f'      trigger_delay: [{trigger[2]}]']
with open(path, 'w', encoding='utf-8') as stream:
    stream.write('\n'.join(lines) + '\n')
PYTHON
    if [ ${#OBSTACLE[@]} -eq 2 ]; then
        echo "Obstacle from the command line: (${OBSTACLE[0]}; ${OBSTACLE[1]}) world"
    fi
    if [ -n "$OBSTACLE_LEG" ]; then
        echo "Obstacle on leg $OBSTACLE_LEG (appears before the leg starts)"
    fi
fi
MISSION_LOG="$SIM_LOG_DIR/mission_$STAMP.log"
EXIT_FILE="$SIM_LOG_DIR/mission_$STAMP.exit"
ENV_CMD="source '$REPO_ROOT/scripts/sim_env.sh'; set +u; source '$REPO_ROOT/install/setup.bash'"
tmux new-window -t sim -n mission -c "$SIM_LOG_DIR" \
    "bash -c \"$ENV_CMD; ros2 launch uav_mission mission.launch.py \
scenario_file:='$SCENARIO_FILE' overrides_file:='$OVERRIDES_FILE' \
output_root:='$OUTPUT_ROOT' 2>&1 | tee '$MISSION_LOG'; \
echo \\\${PIPESTATUS[0]} > '$EXIT_FILE'; exec bash\""
echo "Mission started: scenario $SCENARIO_FILE"
echo "Mission log: $MISSION_LOG (tmux attach -t sim, window 'mission')"

started=$(date +%s)
while [ ! -f "$EXIT_FILE" ]; do
    if [ $(( $(date +%s) - started )) -ge "$RUN_TIMEOUT" ]; then
        echo "Run timeout after ${RUN_TIMEOUT}s"
        break
    fi
    sleep 5
done
echo "Mission finished after $(( $(date +%s) - started ))s (wall clock)"
grep -E "Run journal written|mission_finished|-> (completed|failed)" "$MISSION_LOG" | tail -5 || true

if [ "$STOP_AT_END" = true ]; then
    "$REPO_ROOT/scripts/stop_mission.sh"
fi
