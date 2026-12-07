#!/usr/bin/env bash
# Captures liveliness tokens and samples of several ROS 2 entities with varied QoS.
set -u
S="$(cd "$(dirname "$0")" && pwd)"
export ROS_DOMAIN_ID=0 ROS_LOG_DIR="$S/log" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
PIDS=()
bg() { timeout -s KILL 30 "$@" > /dev/null 2>&1 & PIDS+=($!); }
timeout -s KILL 35 ros2 run rmw_zenoh_cpp rmw_zenohd > "$S/router.log" 2>&1 & R=$!
sleep 2
bg ros2 run demo_nodes_cpp listener --ros-args -r __ns:=/robot1 -r __node:=my_listener
bg ros2 run demo_nodes_cpp add_two_ints_server
bg ros2 topic pub -r 5 /qos/best_effort std_msgs/msg/Int32 "{data: 7}" --qos-reliability best_effort --qos-depth 3
bg ros2 topic pub -r 5 /latched std_msgs/msg/String "{data: hi}" --qos-durability transient_local --qos-depth 1
bg ros2 topic pub -r 5 /keep_all geometry_msgs/msg/Point "{x: 1.5, y: -2.0, z: 0.25}" --qos-history keep_all
sleep 6
timeout -s KILL 20 "$S/zsniff" 4 > "$S/sniff2.log" 2>&1 &
Z=$!
sleep 1
timeout -s KILL 10 ros2 run demo_nodes_cpp add_two_ints_client > "$S/client.log" 2>&1
wait $Z 2>/dev/null
kill -INT "${PIDS[@]}" $R 2>/dev/null; sleep 1; kill -KILL "${PIDS[@]}" $R 2>/dev/null
for p in "${PIDS[@]}" $R; do pkill -KILL -P $p 2>/dev/null; done
wait 2>/dev/null
