#!/usr/bin/env bash
# Open RViz with the demo layers and open it again if it hangs.
# Usage: ./scripts/rviz_window.sh RVIZ_CONFIG [LAYOUT]   (called by run_mission.sh --demo-view)
#   LAYOUT  window layout to restore after a restart (scripts/demo_windows.sh)
# RViz froze once in the middle of a demonstration flight (main thread waiting on a lock, the
# window still open with an old picture; cause not found). A working RViz redraws all the time,
# so a main thread that uses no CPU for HANG_S seconds is a hang. The map, paths and markers
# are latched topics: the new window gets the current picture at once.
set -uo pipefail
CONFIG="${1:?RViz config required}"
LAYOUT="${2:-}"
HANG_S="${DEMO_RVIZ_HANG_S:-6}"
MAX_RESTARTS=5

main_thread_ticks() { awk '{print $14 + $15}' "/proc/$1/task/$1/stat" 2>/dev/null; }

for (( attempt = 0; attempt <= MAX_RESTARTS; attempt++ )); do
    # The executable itself, not "ros2 run": its process id is needed.
    LIBGL_ALWAYS_SOFTWARE="${DEMO_RVIZ_SOFTWARE:-1}" \
        "$(ros2 pkg prefix rviz2)/lib/rviz2/rviz2" -d "$CONFIG" \
        --ros-args -p use_sim_time:=true &
    pid=$!
    if [ "$attempt" -gt 0 ] && [ -n "$LAYOUT" ]; then
        "$(dirname "${BASH_SOURCE[0]}")/demo_windows.sh" "$LAYOUT" &
    fi
    idle=0
    last=""
    while kill -0 "$pid" 2>/dev/null; do
        sleep 1
        ticks="$(main_thread_ticks "$pid")"
        if [ "$ticks" = "$last" ]; then idle=$((idle + 1)); else idle=0; fi
        last="$ticks"
        if [ "$idle" -ge "$HANG_S" ]; then
            echo "RViz hangs (no redraw for $idle s), opening it again"
            kill -9 "$pid"
            wait "$pid" 2>/dev/null
            continue 2
        fi
    done
    wait "$pid"
    exit $?    # closed by the user or stopped
done
echo "RViz hung $MAX_RESTARTS times, not opened again"
exit 1
