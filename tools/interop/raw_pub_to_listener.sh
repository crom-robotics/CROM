#!/usr/bin/env bash
# Router + ROS 2 listener + raw Zenoh publisher; also asks the ROS graph what it sees.
set -u
S="$(cd "$(dirname "$0")" && pwd)"
export ROS_DOMAIN_ID=0 ROS_LOG_DIR="$S/log" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
timeout -s KILL 40 ros2 run rmw_zenoh_cpp rmw_zenohd > "$S/router.log" 2>&1 & R=$!
sleep 2
timeout -s KILL 35 ros2 run demo_nodes_cpp listener > "$S/listener.log" 2>&1 & L=$!
sleep 2
timeout -s KILL 20 "$S/zpub" 14 > "$S/zpub.log" 2>&1 & P=$!
sleep 2
{
  echo "## ros2 node list";  timeout -s KILL 10 ros2 node list --no-daemon
  echo "## ros2 topic list -t"; timeout -s KILL 10 ros2 topic list -t --no-daemon
  echo "## ros2 topic info /chatter -v"; timeout -s KILL 10 ros2 topic info /chatter -v --no-daemon
  echo "## ros2 topic echo /chatter --once"; timeout -s KILL 10 ros2 topic echo /chatter --once
} > "$S/graph.log" 2>&1
wait $P 2>/dev/null
kill -INT $L $R 2>/dev/null; sleep 1; kill -KILL $L $R 2>/dev/null
pkill -KILL -P $L 2>/dev/null; pkill -KILL -P $R 2>/dev/null
wait 2>/dev/null
