#!/usr/bin/env bash
# Point the Gazebo window camera without the mouse (services of the CameraTracking plugin).
# Usage: ./scripts/demo_camera.sh [overview|top|follow|leg1] [--wait SECONDS]
#   overview  angled view from the south over the whole maze: drone, walls, route, obstacle
#   top       straight down over the whole maze
#   follow    the camera follows the drone from behind and above (/gui/track)
#   leg1      close angled view of leg 1, where the T4 box appears (default obstacle)
#   --wait S  wait up to S seconds for the window to offer the services (default 120)
# Poses are in the Gazebo world frame: x, y, z, roll, pitch, yaw.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/sim_env.sh"

VIEW="${1:-overview}"
WAIT_S=120
if [ "${2:-}" = "--wait" ]; then
    WAIT_S="${3:?seconds required}"
fi
DRONE_MODEL="${DEMO_DRONE_MODEL:-iris}"
FOLLOW_OFFSET="${DEMO_FOLLOW_OFFSET:-2.4 -0.3 5.5}"  # m from the drone (behind: +x)
# Share of the remaining distance the camera covers per drawn frame. The default of the
# plugin (0.01) lags metres behind at the few frames per second of software rendering.
FOLLOW_GAIN="${DEMO_FOLLOW_GAIN:-0.3}"

case "$VIEW" in
    overview) POSE="4.6 -5.2 9.0 0 0.95 1.5708" ;;
    top) POSE="4.4 1.6 13.5 0 1.55 1.5708" ;;
    leg1) POSE="6.6 -2.4 5.0 0 0.85 1.5708" ;;
    follow) POSE="" ;;
    *) echo "Unknown view $VIEW (overview|top|follow|leg1)"; exit 2 ;;
esac

started=$(date +%s)
until gz service -l 2>/dev/null | grep -qx "/gui/move_to/pose"; do
    if [ $(( $(date +%s) - started )) -ge "$WAIT_S" ]; then
        echo "The Gazebo window does not offer /gui/move_to/pose (is it open?)"
        exit 1
    fi
    sleep 2
done

call() {
    gz service -s "$1" --reqtype "$2" --reptype gz.msgs.Boolean --timeout 3000 \
        --req "$3" > /dev/null
}

if [ "$VIEW" = follow ]; then
    read -r OX OY OZ <<< "$FOLLOW_OFFSET"
    # A message published right after the window has opened may be lost: repeat it until the
    # window reports that it follows the drone.
    until timeout 4 gz topic -e -t /gui/currently_tracked -n 1 2>/dev/null \
            | grep -q FOLLOW_LOOK_AT; do
        if [ $(( $(date +%s) - started )) -ge "$WAIT_S" ]; then
            echo "The Gazebo camera does not follow $DRONE_MODEL"
            exit 1
        fi
        gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW_LOOK_AT, \
follow_target: {name: \"$DRONE_MODEL\"}, track_target: {name: \"$DRONE_MODEL\"}, \
follow_offset: {x: $OX, y: $OY, z: $OZ}, follow_pgain: $FOLLOW_GAIN, track_pgain: $FOLLOW_GAIN"
    done
    echo "Camera follows $DRONE_MODEL (offset $FOLLOW_OFFSET m)"
    exit 0
fi
# Stop following first, otherwise the tracking moves the camera back to the drone.
call /gui/follow gz.msgs.StringMsg 'data: ""'
REQUEST="$(python3 - $POSE <<'PYTHON'
import math
import sys
x, y, z, roll, pitch, yaw = (float(value) for value in sys.argv[1:7])
cr, sr = math.cos(roll / 2), math.sin(roll / 2)
cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
qw = cr * cp * cy + sr * sp * sy
qx = sr * cp * cy - cr * sp * sy
qy = cr * sp * cy + sr * cp * sy
qz = cr * cp * sy - sr * sp * cy
print(f'pose: {{position: {{x: {x}, y: {y}, z: {z}}}, '
      f'orientation: {{x: {qx:.6f}, y: {qy:.6f}, z: {qz:.6f}, w: {qw:.6f}}}}}')
PYTHON
)"
call /gui/move_to/pose gz.msgs.GUICamera "$REQUEST"
echo "Camera view: $VIEW ($POSE)"
