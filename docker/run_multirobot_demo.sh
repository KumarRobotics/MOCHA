#!/bin/bash
# MOCHA multi-robot demo: three robots (basestation, ground1, aerial1), each in
# its own container with its own ROS 2 graph (ROS_LOCALHOST_ONLY=1, so DDS
# never leaves the container); MOCHA's ZMQ channels are the only link between
# them, over a private --internal Docker network that stands in for the radio
# mesh. ground1 and aerial1 are only configured to talk to the base station,
# so their data reaches each other through it. aerial1 is taken off the
# network (docker network disconnect) and its RSSI is set to 0 for a window,
# then it comes back; every stream must still deliver its latest message
# (messages superseded while it was offline are not expected: see
# docker/REPLICATION_LOG.md).
#
# Usage: docker/run_multirobot_demo.sh [image] [log dir]
set -u
IMAGE="${1:-osrr/kumarrobotics__mocha:demo}"
LOG_DIR="${2:-$(mktemp -d)}"
NET="${MOCHA_DEMO_NET:-mocha_demo_net}"
DOMAIN="${ROS_DOMAIN_ID:-16}"
STARTUP=25        # seconds for the MOCHA nodes to come up
DURATION=60       # seconds after T0 when each robot reports
OFF_START=8       # aerial1 out of range from T0+8 s ...
OFF_END=22        # ... to T0+22 s
ROBOTS="basestation ground1 aerial1"

mkdir -p "$LOG_DIR"
docker network create --internal "$NET" >/dev/null
T0=$(( $(date +%s) + STARTUP ))
echo "[demo] network $NET, T0=$T0, logs in $LOG_DIR"

cleanup() {
    for r in $ROBOTS; do docker rm -f "osrr_mocha_$r" >/dev/null 2>&1; done
    docker network rm "$NET" >/dev/null 2>&1
}
trap cleanup EXIT

for r in $ROBOTS; do
    docker run -d --name "osrr_mocha_$r" --hostname "$r" --network "$NET" \
        --cpus=1 -e NVIDIA_VISIBLE_DEVICES=void \
        -e ROS_DOMAIN_ID="$DOMAIN" -e ROS_LOCALHOST_ONLY=1 \
        -e ROBOT="$r" -e DEMO_T0="$T0" -e DEMO_DURATION="$DURATION" \
        -e DEMO_NUM_MSGS=30 -e DEMO_OFFLINE_ROBOT=aerial1 \
        -e DEMO_OFFLINE_START="$OFF_START" -e DEMO_OFFLINE_END="$OFF_END" \
        "$IMAGE" /ws/src/MOCHA/docker/robot_entry.sh >/dev/null
done

wait_until() { while [ "$(date +%s)" -lt "$1" ]; do sleep 1; done; }
wait_until $(( T0 + OFF_START ))
docker network disconnect "$NET" osrr_mocha_aerial1
echo "[demo] t=$(( $(date +%s) - T0 )) s: aerial1 disconnected (out of range)"
wait_until $(( T0 + OFF_END ))
docker network connect --alias aerial1 "$NET" osrr_mocha_aerial1
echo "[demo] t=$(( $(date +%s) - T0 )) s: aerial1 reconnected"

for r in $ROBOTS; do
    timeout $(( DURATION + 60 )) docker wait "osrr_mocha_$r" >/dev/null
    docker logs "osrr_mocha_$r" > "$LOG_DIR/$r.log" 2>&1
done
docker run --rm --network none -e NVIDIA_VISIBLE_DEVICES=void \
    -v "$LOG_DIR":/logs:ro "$IMAGE" \
    python3 /ws/src/MOCHA/docker/summarize_demo.py /logs
