#!/usr/bin/env bash
# Stop the mission nodes, SLAM and the simulation started by run_mission.sh.
# Nodes are matched by their exact process names (pkill -x), the launch by a "[x]yz" pattern
# that never matches the shell running this script.
MISSION_PROCESSES=(mission_manager planner path_follower safety_monitor mission_logger
                   obstacle_placer sensor_relay demo_visualizer)
for name in "${MISSION_PROCESSES[@]}"; do
    pkill -INT -x "$name" 2>/dev/null
done
pkill -INT -f "[r]os2 launch uav_mission" 2>/dev/null
sleep 3
for name in "${MISSION_PROCESSES[@]}"; do
    pkill -x "$name" 2>/dev/null
done
pkill -f "[r]os2 launch uav_mission" 2>/dev/null
"$(dirname "${BASH_SOURCE[0]}")/stop_sim.sh"
