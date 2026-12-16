#!/usr/bin/env bash
# Create (or remove) a static box obstacle in the running Gazebo world.
# Usage:
#   ./scripts/spawn_obstacle.sh X Y [SIZE_X] [SIZE_Y] [HEIGHT] [NAME]
#   ./scripts/spawn_obstacle.sh --remove NAME
# X, Y: centre of the box in the Gazebo world frame, m (map frame = world - spawn pose,
# see README "Frames"). Defaults: 0.4 x 0.4 m footprint, 4 m high (above the flight
# altitude, so the 2D LiDAR sees it), name "obstacle".
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/sim_env.sh"

WORLD_NAME="$(sim_config_value world)"
SERVICE_TIMEOUT_MS=5000

if [ "${1:-}" = "--remove" ]; then
    NAME="${2:?obstacle name required}"
    gz service -s "/world/$WORLD_NAME/remove" --reqtype gz.msgs.Entity \
        --reptype gz.msgs.Boolean --timeout "$SERVICE_TIMEOUT_MS" \
        --req "name: \"$NAME\" type: MODEL"
    exit 0
fi

if [ $# -lt 2 ]; then
    sed -n '2,8p' "$0"
    exit 2
fi
X="$1"
Y="$2"
SIZE_X="${3:-0.4}"
SIZE_Y="${4:-0.4}"
HEIGHT="${5:-4.0}"
NAME="${6:-obstacle}"
CENTER_Z="$(python3 -c "print(float('$HEIGHT') / 2)")"
GEOMETRY="<geometry><box><size>$SIZE_X $SIZE_Y $HEIGHT</size></box></geometry>"
SDF="<sdf version='1.9'><model name='$NAME'><static>true</static>\
<pose>$X $Y $CENTER_Z 0 0 0</pose><link name='link'>\
<collision name='collision'>$GEOMETRY</collision>\
<visual name='visual'>$GEOMETRY<material><ambient>0.8 0.1 0.1 1</ambient>\
<diffuse>0.8 0.1 0.1 1</diffuse></material></visual></link></model></sdf>"

gz service -s "/world/$WORLD_NAME/create" --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean --timeout "$SERVICE_TIMEOUT_MS" \
    --req "sdf: \"$SDF\""
echo "Obstacle $NAME: centre ($X; $Y) world, size $SIZE_X x $SIZE_Y x $HEIGHT m"
