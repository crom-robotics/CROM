#!/usr/bin/env bash
# Router + talker + sniffer, everything bounded and cleaned up by PID.
set -u
S="$(cd "$(dirname "$0")" && pwd)"
export ROS_DOMAIN_ID=0 ROS_LOG_DIR="$S/log" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
timeout -s KILL 25 ros2 run rmw_zenoh_cpp rmw_zenohd > "$S/router.log" 2>&1 & R=$!
sleep 2
timeout -s KILL 20 ros2 run demo_nodes_cpp talker > "$S/talker.log" 2>&1 & T=$!
sleep 3
timeout -s KILL 10 "$S/zsniff" 3 > "$S/sniff.log" 2>&1
kill -INT $T $R 2>/dev/null; sleep 1; kill -KILL $T $R 2>/dev/null
pkill -KILL -P $T 2>/dev/null; pkill -KILL -P $R 2>/dev/null
wait 2>/dev/null
