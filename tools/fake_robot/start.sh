#!/bin/bash
# Starts the fake robot: `crom@localhost -p PORT`, with the key given (a .pub file).
# usage: start.sh <public key> [port] [name] [host]
# With `host` it shares the network of this computer, as a robot on the same network would:
# its daemon reaches the Zenoh router and the ROS 2 nodes here (a simulator), and its sshd
# listens on PORT. Its shared memory is its own, as another machine's.
# FAKE_ROBOT_PLATFORM=linux/arm64 makes it an arm64 machine (a Raspberry Pi), emulated with
# qemu: slow, but what runs there is what a Raspberry Pi runs.
set -eu
KEY=${1:?a public key}; PORT=${2:-2222}; NAME=${3:-crom-fake-robot}; NET=${4:-}
HERE=$(cd "$(dirname "$0")" && pwd)
PLATFORM=${FAKE_ROBOT_PLATFORM:-}
IMAGE=localhost/crom-fake-robot${PLATFORM:+-${PLATFORM##*/}}
ARCH=${PLATFORM:+--platform $PLATFORM}
podman image exists "$IMAGE" || podman build $ARCH -t "$IMAGE" "$HERE"
podman rm -f "$NAME" >/dev/null 2>&1 || true
if [ "$NET" = host ]; then
  podman run -d --name "$NAME" --systemd=always --network=host --hostname fakebot --shm-size=4g $ARCH \
    "$IMAGE" >/dev/null
  # sshd listens where it is told, not on the port of this computer's own.
  podman exec "$NAME" bash -c "mkdir -p /etc/systemd/system/ssh.socket.d && printf '[Socket]\nListenStream=\nListenStream=0.0.0.0:$PORT\n' > /etc/systemd/system/ssh.socket.d/port.conf"
  for i in $(seq 1 30); do
    podman exec "$NAME" systemctl is-system-running 2>/dev/null | grep -qE "running|degraded" && break; sleep 1
  done
  podman exec "$NAME" bash -c "systemctl daemon-reload && systemctl restart ssh.socket && systemctl stop ssh.service 2>/dev/null; true"
else
  podman run -d --name "$NAME" --systemd=always -p "127.0.0.1:$PORT:22" --shm-size=4g $ARCH \
    "$IMAGE" >/dev/null
fi
podman cp "$KEY" "$NAME:/home/crom/.ssh/authorized_keys"
podman exec "$NAME" bash -c 'chown crom:crom /home/crom/.ssh/authorized_keys && chmod 600 /home/crom/.ssh/authorized_keys'
# Ready when sshd answers on its port, not before.
LISTEN=22; [ "$NET" = host ] && LISTEN=$PORT
for i in $(seq 1 30); do
  podman exec "$NAME" bash -c "ss -ltn | grep -q ':$LISTEN '" 2>/dev/null && break; sleep 1
done
echo "fake robot $NAME: ssh -p $PORT crom@localhost"
