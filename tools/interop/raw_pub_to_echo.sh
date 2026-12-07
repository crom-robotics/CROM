#!/usr/bin/env bash
# Router + raw Zenoh publisher + `ros2 topic echo`.
set -u
S="$(cd "$(dirname "$0")" && pwd)"
export ROS_DOMAIN_ID=0 ROS_LOG_DIR="$S/log" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
timeout -s KILL 40 ros2 run rmw_zenoh_cpp rmw_zenohd > "$S/router.log" 2>&1 & R=$!
sleep 2
timeout -s KILL 25 "$S/zpub" 40 > "$S/zpub.log" 2>&1 & P=$!
sleep 1
timeout -s KILL 15 ros2 topic echo /chatter example_interfaces/msg/String --once --no-daemon > "$S/echo.log" 2>&1
echo "echo exit $?" >> "$S/echo.log"
kill -KILL $P 2>/dev/null; kill -INT $R 2>/dev/null; sleep 1; kill -KILL $R 2>/dev/null; pkill -KILL -P $R 2>/dev/null
wait 2>/dev/null
