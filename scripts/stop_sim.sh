#!/usr/bin/env bash
# Stop every process started by start_sim.sh.
# Patterns use the "[x]yz" form so they never match a command line that only contains
# the pattern text itself (e.g. a shell running this script).
tmux kill-session -t sim 2>/dev/null
source /opt/ros/humble/setup.bash 2>/dev/null
for pattern in "[g]z sim" "[a]rducopter" "[m]avproxy" "[m]icro_ros_agent" \
        "[r]obot_state_publisher" "[p]arameter_bridge" "[r]viz2" "[c]artographer"; do
    pkill -f "$pattern" 2>/dev/null
done
echo "Simulation processes stopped"
# The ROS 2 daemon caches topics of the previous run; restart it so readiness checks
# do not see stale topics.
if command -v ros2 > /dev/null 2>&1; then
    ros2 daemon stop > /dev/null 2>&1
fi
