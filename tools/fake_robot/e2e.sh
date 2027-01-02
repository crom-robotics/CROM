#!/bin/bash
# crom deploy end to end on the fake robot: deploy the CROM examples, see them run, deploy a
# release that does not come up and see the one before run again, roll back by hand; the whole
# release signed and checked before it runs, a switch cut on the robot finished by the next
# command, a stop that cannot be read back said as not known (D-169).
# usage: e2e.sh <crom_examples checkout> [crom binary]
# Needs podman, pixi, curl, rsync and ssh. Takes a few minutes the first time (the
# environment is packed and the workspace built), less than a minute after.
set -u
EXAMPLES=$(cd "${1:?the crom_examples checkout}" && pwd)
HERE=$(cd "$(dirname "$0")" && pwd)
CROM_SRC=$(cd "$HERE/../.." && pwd)
CROM=${2:-crom}
# On disk: /tmp is memory on many machines, and an environment takes gigabytes.
WORK=${CROM_E2E_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/crom-deploy-e2e}
PORT=${CROM_E2E_PORT:-2222}
NAME=${CROM_E2E_NAME:-crom-deploy-e2e}
FAILED=0
# Nothing here may wait for ever.
deadline() { timeout -s KILL "$@"; }

check() {  # check <what> <command...>: the command must succeed
  local what=$1; shift
  if "$@"; then echo "ok   $what"; else echo "FAIL $what"; FAILED=1; fi
}

mkdir -p "$WORK/ws/src"
[ -f "$WORK/key" ] || ssh-keygen -q -t ed25519 -N '' -f "$WORK/key"
deadline 600 "$HERE/start.sh" "$WORK/key.pub" "$PORT" "$NAME" || exit 2
trap 'podman rm -f "$NAME" >/dev/null 2>&1' EXIT
rm -f "$WORK/known_hosts"
export CROM_SSH_OPTIONS="-i $WORK/key -o UserKnownHostsFile=$WORK/known_hosts"
# The authority of the test, not the one of the user.
export CROM_SECURITY_DIR="$WORK/security"
# Where the routers of the machines deployed to are written down: its own, not the user's.
export CROM_ROUTERS_FILE="$WORK/routers"
on_robot() { deadline 60 ssh -p "$PORT" $CROM_SSH_OPTIONS -o BatchMode=yes crom@localhost "$@"; }

cd "$WORK/ws"
ln -sfn "$CROM_SRC" src/CROM
ln -sfn "$EXAMPLES" src/crom_examples
cat > pixi.toml <<'EOF'
[workspace]
name = "crom_deploy_e2e"
channels = ["https://prefix.dev/robostack-rolling", "conda-forge"]
platforms = ["linux-64"]

[dependencies]
ros-rolling-ros-base = "*"
ros-rolling-rmw-zenoh-cpp = "*"
ros-rolling-example-interfaces = "*"

[feature.build.dependencies]
rust = "*"
colcon-common-extensions = "*"
cmake = "*"
ninja = "*"
make = "*"
pkg-config = "*"
c-compiler = "*"
cxx-compiler = "*"

[environments]
robot = ["build"]
EOF
deadline 900 pixi lock >/dev/null 2>&1 || { echo "FAIL pixi lock"; exit 1; }

good() {
  cat <<EOF
system: e2e
domain: 77
leader: /metronome
start_timeout: 30
environment: robot
build_on: robot              # the colcon path on the robot (here, the default, is what real robots use)
build: [crom_examples]
machines:
  fakebot:
    ssh: crom@localhost:$PORT
    platform: linux-64
    processes:
      metronome:
        run: ros2 run crom_examples rt_metronome 3600
      talker:
        run: ros2 run crom_examples talker
      listener:
        run: ros2 run crom_examples listener_cpp
        after: talker
EOF
}

# The description starts from a profile: a directory with a crom.system.yaml, found on disk
# (D-199); only how this robot is reached is set in it.
mkdir -p profiles/fake
good | sed "s/crom@localhost:$PORT/someone@elsewhere/" > profiles/fake/crom.system.yaml
deadline 30 "$CROM" deploy init --list --from profiles > profiles.txt 2>&1
check "a profile in a directory is listed" grep -q "^  fake " profiles.txt
deadline 30 "$CROM" deploy init --from profiles --robot fake --ssh "crom@localhost:$PORT" --force > init.log 2>&1
check "init starts from it, with how this robot is reached" diff <(good) crom.system.yaml
check "the description reads" deadline 30 "$CROM" deploy check
check "the machine is ready" deadline 60 "$CROM" doctor
deadline 3600 "$CROM" deploy > deploy1.log 2>&1
check "the first release comes up" grep -q "up: /metronome is Active" deploy1.log
sleep 3
deadline 60 "$CROM" deploy logs listener -n 20 > logs.txt 2>&1
check "the listener hears the talker" grep -q "I heard" logs.txt
deadline 60 "$CROM" deploy status > status1.txt 2>&1
check "status says release 1 runs" grep -q "^release 1," status1.txt
check "every process is active" test "$(grep -c ' active ' status1.txt)" -eq 4
# The release is what was signed (D-114); touched on the robot, it is not.
check "the release is signed" grep -q "^signature: valid" status1.txt
on_robot 'echo "# touched" >> ~/crom/releases/1/bin/run'
deadline 60 "$CROM" deploy status > touched.txt 2>&1
check "a touched release is said" grep -q "^signature: NOT VALID" touched.txt
on_robot 'sed -i "\$d" ~/crom/releases/1/bin/run'
deadline 60 "$CROM" deploy status > untouched.txt 2>&1
check "and valid again as it was" grep -q "^signature: valid" untouched.txt
# What is signed is the whole release as the robot has it (D-169): a library of the build, a
# file added; the daemon checks it again when it starts, with the verifier outside the release.
user_systemd='export XDG_RUNTIME_DIR=/run/user/$(id -u);'
lib=$(on_robot 'find ~/crom/releases/1/install -name "*.so" | head -n 1')
on_robot "printf x >> '$lib'"
deadline 60 "$CROM" deploy status > lib.txt 2>&1
check "a changed library is said" grep -q "^signature: NOT VALID" lib.txt
on_robot "$user_systemd systemctl --user restart crom-e2e-cromd.service; sleep 3; journalctl --user -u crom-e2e-cromd.service -n 30 --no-pager" > restart.txt 2>&1
check "and cromd says so when it starts" grep -q "is not what was signed: .*changed" restart.txt
on_robot "truncate -s -1 '$lib'"
on_robot 'echo extra > ~/crom/releases/1/install/extra.txt'
deadline 60 "$CROM" deploy status > extra.txt 2>&1
check "an added file is said" grep -q "^signature: NOT VALID" extra.txt
on_robot 'rm ~/crom/releases/1/install/extra.txt'
on_robot "$user_systemd systemctl --user restart crom-e2e-cromd.service"
deadline 60 "$CROM" deploy status > untouched2.txt 2>&1
check "and valid again" grep -q "^signature: valid" untouched2.txt

# A release with a process that dies: the one before runs again by itself.
{ good; printf '      broken:\n        run: bash -c "echo cannot open /dev/ttyUSB0 >&2; exit 3"\n'; } > crom.system.yaml
deadline 3600 "$CROM" deploy > deploy2.log 2>&1
check "a bad release is refused" grep -q "release 2 did not come up" deploy2.log
check "and says why" grep -q "cannot open /dev/ttyUSB0" deploy2.log
check "and release 1 runs again" grep -q "went back to release 1" deploy2.log
good > crom.system.yaml
deadline 60 "$CROM" deploy status > status2.txt 2>&1
check "status says release 1 runs, 2 is bad" bash -c "grep -q '^release 1,' status2.txt && grep -q '  2 bad' status2.txt"

# A third, good one, and back to the first by hand.
deadline 3600 "$CROM" deploy > deploy3.log 2>&1
check "release 3 comes up" grep -q "release 3 of e2e is on fakebot" deploy3.log
deadline 120 "$CROM" deploy rollback > rollback.log 2>&1
check "rollback goes to release 1" grep -q "release 1 of e2e runs again" rollback.log
deadline 60 "$CROM" deploy status > status3.txt 2>&1
check "and it runs" bash -c "grep -q '^release 1,' status3.txt && test \$(grep -c ' active ' status3.txt) -eq 4"

# A crash leaves its evidence (D-192): the process of the talker's unit killed by SIGSEGV dumps
# core, systemd starts it again, status says so, and crom deploy core brings the core here with
# every file it had loaded. The fake robot shares this computer's kernel, and its core pattern:
# a pattern that pipes to a program (apport, systemd-coredump) runs that program of this
# computer, which keeps nothing of a crash inside a container ("crashed in a container without
# apport support"); then the robot has no core, and crom deploy core must say so and why.
on_robot "pkill -SEGV -f 'ros2 run crom_examples talker'"
for _ in $(seq 30); do
  deadline 60 "$CROM" deploy status > crash.txt 2>&1
  grep -q "talker dumped core" crash.txt && break
  sleep 1
done
check "status says the talker dumped core" grep -q "talker dumped core (SEGV)" crash.txt
pattern=$(cat /proc/sys/kernel/core_pattern)
echo "     (core pattern of this computer: $pattern)"
rm -rf "$WORK/core-talker"
deadline 900 "$CROM" deploy core talker --to "$WORK/core-talker" > core.log 2>&1
case "$pattern" in
  [!'|']*)
    check "crom deploy core brings the core" test -s "$WORK/core-talker/core"
    check "with the files it had loaded" bash -c "test -s '$WORK/core-talker/files.txt' && test -e '$WORK/core-talker/sysroot'\$(head -n 1 '$WORK/core-talker/files.txt')"
    if command -v gdb >/dev/null; then
      program="$WORK/core-talker/sysroot$(head -n 1 "$WORK/core-talker/files.txt")"
      deadline 120 gdb -q -batch -iex "set sysroot $WORK/core-talker/sysroot" -iex "set debuginfod enabled off" -ex bt "$program" "$WORK/core-talker/core" > gdb.txt 2>&1
      check "and gdb reads its stack, with the libraries it had" bash -c "grep -q '^#0 ' gdb.txt && ! grep -q 'Could not load shared library symbols' gdb.txt"
    fi ;;
  *) check "a machine that keeps no core says so, and why" grep -Eq "no core of talker on [^:]+: .+" core.log ;;
esac

# Security on: the router and the ROS 2 nodes the release starts have the certificate of the
# machine; a node started without it is not seen.
secured() {
  good | sed 's/^machines:/security: on\nmachines:/'
  cat <<'EOF'
      router:
        run: ros2 run rmw_zenoh_cpp rmw_zenohd
      member:
        run: ros2 topic pub /secured std_msgs/msg/Empty -r 2
        after: router
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
      stranger:
        run: env -u ZENOH_SESSION_CONFIG_URI ros2 topic pub /plain std_msgs/msg/Empty -r 2
        after: router
        env:
          RMW_IMPLEMENTATION: rmw_zenoh_cpp
EOF
}
secured > crom.system.yaml
deadline 3600 "$CROM" deploy > deploy4.log 2>&1
check "a secured release comes up" grep -q "release 4 of e2e is on fakebot" deploy4.log
sleep 5
on_robot '~/crom/current/bin/run crom security' > security.txt 2>&1
check "cromd reaches the secured router" grep -q "cromd: reaches the router" security.txt
check "with the certificate of the machine" grep -q "security from ZENOH_SESSION_CONFIG_URI" security.txt
on_robot '~/crom/current/bin/run crom topic list' > topics.txt 2>&1
check "the node with the certificate is seen" grep -qx /secured topics.txt
check "the node without it is not" bash -c "! grep -qx /plain topics.txt"
check "the key of the authority stays here" on_robot 'test -e ~/crom/current/security/machine.key && test ! -e ~/crom/current/security/ca.key'
good > crom.system.yaml

# A switch cut on the robot (its program killed, as a reboot would cut it): finished at once,
# back to the release that ran, checked.
deadline 3600 "$CROM" deploy > deploy5.log 2>&1 &
deploying=$!
for _ in $(seq 1 1800); do on_robot 'test -L ~/crom/switching' && break; sleep 1; done
on_robot 'pkill -9 -f "tools/crom-switch"'
wait $deploying
check "a cut switch is said" grep -q "the switch to release 5 was cut" deploy5.log
check "and goes back to release 4, checked" grep -q "went back to release 4, which runs again" deploy5.log
deadline 60 "$CROM" deploy status > status5.txt 2>&1
check "status says release 4 runs and how the switch ended" bash -c "grep -q '^release 4,' status5.txt && grep -q 'restore=restored' status5.txt"
# A stop with the robot out of reach is not said as done.
podman exec "$NAME" systemctl stop ssh.socket ssh.service >/dev/null 2>&1
deadline 120 "$CROM" deploy stop > stop.txt 2>&1
check "a stop that cannot be read back is not known" grep -q "stopped on fakebot is not known" stop.txt
podman exec "$NAME" systemctl start ssh.socket >/dev/null 2>&1

if [ $FAILED = 0 ]; then echo "crom deploy end to end: passed"; else echo "crom deploy end to end: FAILED (logs in $WORK/ws)"; fi
exit $FAILED
