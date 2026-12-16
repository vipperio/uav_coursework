#!/usr/bin/env bash
# One command for a whole run (NFR-1): simulation, SLAM, the mission nodes, the scenario.
# Usage: ./scripts/run_mission.sh SCENARIO [--gui | --gui-software] [--stop-at-end]
#                                 [--timeout SECONDS] [--obstacle X Y] [--leg N]
#                                 [--output-root DIR]
#   SCENARIO       scenario name (file config/scenarios/<name>.yaml) or a path to a file
#   --gui...       open the Gazebo window (see start_sim.sh)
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
while [ $# -gt 0 ]; do
    case "$1" in
        --gui|--gui-software) SIM_ARGS+=("$1") ;;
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
