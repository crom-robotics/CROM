#!/usr/bin/env bash
# Runs the real binaries end to end, isolated from any other ROS system:
# own router port, own domain and own shared memory directory.
#
#   1. CROM talker -> CROM listener (shared memory) and -> ROS 2 listener (through cromd)
#   2. ROS 2 talker -> CROM listener
#   3. The crom command line
#   4. One topic written by a ROS 2 node and a CROM component at once
#   5. The monitoring commands
#
# Usage (inside `pixi shell`, after `tools/cargo.sh build --release --bins`, with the
# crom_examples package built and sourced, or CROM_EXAMPLES_BIN set to its programs):
#   tools/demo/e2e.sh [output directory]
set -u
ws="$(cd "$(dirname "$0")/../.." && pwd)"
bin="$ws/crom/target/release"
examples="${CROM_EXAMPLES_BIN:-$(ros2 pkg prefix crom_examples 2>/dev/null)/lib/crom_examples}"
out="${1:-$(mktemp -d)}"; mkdir -p "$out"
port=17461
export ROS_DOMAIN_ID=44 ROS_LOG_DIR="$out/ros_log" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export CROM_SHM_DIR="/dev/shm/crom-e2e-$$" CROM_ZENOH_ROUTER="tcp/127.0.0.1:$port"
# The daemon is started here, explicitly
export CROM_AUTOSTART=0
ros_lib="${CONDA_PREFIX:-/opt/ros/rolling}/lib"

pids=()
# Executables are run directly (not through `ros2 run`) so that killing them leaves no orphans.
bg() { local log="$1"; shift; timeout -s KILL 60 "$@" > "$out/$log" 2>&1 & pids+=($!); }
stop_from() { local i="$1"; kill -KILL "${pids[@]:$i}" 2>/dev/null; wait "${pids[@]:$i}" 2>/dev/null; pids=("${pids[@]:0:$i}"); }
trap 'stop_from 0; rm -rf "$CROM_SHM_DIR"' EXIT

ZENOH_CONFIG_OVERRIDE="listen/endpoints=[\"tcp/127.0.0.1:$port\"];scouting/multicast/enabled=false" \
  bg router.log "$ros_lib/rmw_zenoh_cpp/rmw_zenohd"
sleep 2
export ZENOH_CONFIG_OVERRIDE="connect/endpoints=[\"tcp/127.0.0.1:$port\"];scouting/multicast/enabled=false"
bg cromd.log "$bin/cromd"
sleep 1

echo "== 1. CROM talker -> CROM listener and ROS 2 listener"
bg crom_talker.log "$examples/talker"
bg crom_listener.log stdbuf -oL "$examples/listener"
bg ros_listener.log "$ros_lib/demo_nodes_cpp/listener"
sleep 6
{ echo "## ros2 node list"; timeout -s KILL 10 ros2 node list --no-daemon
  echo "## ros2 topic list -t"; timeout -s KILL 10 ros2 topic list -t --no-daemon; } > "$out/graph.log" 2>&1
stop_from 2
echo "   CROM listener heard $(grep -c 'I heard' "$out/crom_listener.log") messages"
echo "   ROS 2 listener heard $(grep -c 'I heard' "$out/ros_listener.log") messages"
grep -v '^$' "$out/graph.log" | sed 's/^/   /'

echo "== 2. ROS 2 talker -> CROM listener"
bg ros_talker.log "$ros_lib/demo_nodes_cpp/talker"
bg crom_listener2.log stdbuf -oL "$examples/listener"
sleep 6
echo "   CROM listener heard $(grep -c 'I heard' "$out/crom_listener2.log") messages"

echo "== 3. The crom command, on the topic a ROS 2 node publishes"
{ echo "## crom node list"; timeout -s KILL 10 "$bin/crom" node list
  echo "## crom topic list -t"; timeout -s KILL 10 "$bin/crom" topic list -t
  echo "## crom topic info /chatter"; timeout -s KILL 10 "$bin/crom" topic info /chatter
  echo "## crom topic echo /chatter --count 2"; timeout -s KILL 10 "$bin/crom" topic echo /chatter --count 2 --timeout 8
  echo "## crom topic hz /chatter --window 3"; timeout -s KILL 10 "$bin/crom" topic hz /chatter --window 3 --timeout 8
} > "$out/crom_cli.log" 2>&1
sed 's/^/   /' "$out/crom_cli.log"
echo "== 4. Two writers of one topic: the ROS 2 talker (still running) and a CROM talker"
bg crom_talker2.log "$examples/talker"
sleep 1
bg crom_listener3.log stdbuf -oL "$examples/listener"
bg ros_listener2.log "$ros_lib/demo_nodes_cpp/listener"
sleep 5
timeout -s KILL 10 ros2 topic info /chatter --no-daemon > "$out/shared.log" 2>&1
echo "   in 5 s at 1 Hz each: CROM listener heard $(grep -c 'I heard' "$out/crom_listener3.log"), ROS 2 listener heard $(grep -c 'I heard' "$out/ros_listener2.log")"
grep -E 'count' "$out/shared.log" | sed 's/^/   /'
echo "== 5. Monitoring: the same system seen from the store, plus what is outside the machine"
bg ros_service.log "$ros_lib/demo_nodes_cpp/add_two_ints_server"
sleep 2
{ echo "## crom ps"; timeout -s KILL 10 "$bin/crom" ps
  echo "## crom top --once"; timeout -s KILL 10 "$bin/crom" top --once
  echo "## crom graph"; timeout -s KILL 10 "$bin/crom" graph
  echo "## crom why /chatter"; timeout -s KILL 10 "$bin/crom" why /chatter
  echo "## crom service list -t"; timeout -s KILL 10 "$bin/crom" service list -t
} > "$out/crom_monitor.log" 2>&1
sed 's/^/   /' "$out/crom_monitor.log"
echo "logs in $out"
