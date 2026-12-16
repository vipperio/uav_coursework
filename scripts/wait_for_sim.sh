#!/usr/bin/env bash
# Wait until the simulation is ready for a mission (T1 basic check): ArduPilot DDS topics
# and services, odometry and LiDAR. Prints the Gazebo real time factor.
# Usage: ./scripts/wait_for_sim.sh [timeout_seconds]
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/sim_env.sh"

TIMEOUT="${1:-240}"
REQUIRED_TOPICS=(/ap/v1/status /ap/v1/cmd_vel /odometry /scan /tf)
REQUIRED_SERVICES=(/ap/v1/prearm_check /ap/v1/mode_switch /ap/v1/arm_motors
    /ap/v1/experimental/takeoff)

started=$(date +%s)
while true; do
    topics="$(ros2 topic list 2>/dev/null)"
    services="$(ros2 service list 2>/dev/null)"
    missing=()
    for name in "${REQUIRED_TOPICS[@]}"; do
        grep -qx "$name" <<< "$topics" || missing+=("$name")
    done
    for name in "${REQUIRED_SERVICES[@]}"; do
        grep -qx "$name" <<< "$services" || missing+=("$name")
    done
    elapsed=$(( $(date +%s) - started ))
    if [ ${#missing[@]} -eq 0 ]; then
        echo "Simulation ready after ${elapsed}s"
        break
    fi
    if [ "$elapsed" -ge "$TIMEOUT" ]; then
        echo "Timeout after ${elapsed}s, missing: ${missing[*]}"
        exit 1
    fi
    sleep 5
done

for _ in 1 2 3; do
    timeout 10 gz topic -e -t /world/maze/stats -n 1 | grep -m1 real_time_factor
    sleep 2
done
