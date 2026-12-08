#!/bin/bash
# Starts the fake robot: `crom@localhost -p PORT`, with the key given (a .pub file).
# usage: start.sh <public key> [port] [name]
set -eu
KEY=${1:?a public key}; PORT=${2:-2222}; NAME=${3:-crom-fake-robot}
HERE=$(cd "$(dirname "$0")" && pwd)
podman image exists localhost/crom-fake-robot || podman build -t localhost/crom-fake-robot "$HERE"
podman rm -f "$NAME" >/dev/null 2>&1 || true
podman run -d --name "$NAME" --systemd=always -p "127.0.0.1:$PORT:22" --shm-size=512m \
  localhost/crom-fake-robot >/dev/null
podman cp "$KEY" "$NAME:/home/crom/.ssh/authorized_keys"
podman exec "$NAME" bash -c 'chown crom:crom /home/crom/.ssh/authorized_keys && chmod 600 /home/crom/.ssh/authorized_keys'
for i in $(seq 1 30); do
  podman exec "$NAME" systemctl is-active ssh >/dev/null 2>&1 && break; sleep 1
done
echo "fake robot $NAME: ssh -p $PORT crom@localhost"
