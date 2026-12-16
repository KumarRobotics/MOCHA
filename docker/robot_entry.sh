#!/bin/bash
# One emulated robot: MOCHA nodes (database + sync channels, translators,
# topic publishers) plus the demo payload agent. Run through entrypoint.sh.
# Needs ROBOT and DEMO_T0 (see docker/run_multirobot_demo.sh).
CFG=/ws/src/MOCHA/docker/config
export ROBOT_CONFIGS="${ROBOT_CONFIGS:-$CFG/robot_configs.yaml}"
export TOPIC_CONFIGS="${TOPIC_CONFIGS:-$CFG/topic_configs.yaml}"
RADIO_CONFIGS="${RADIO_CONFIGS:-$CFG/radio_configs.yaml}"

ros2 launch mocha_core database_translators_publishers.launch.py \
    robot_name:="$ROBOT" robot_configs:="$ROBOT_CONFIGS" \
    topic_configs:="$TOPIC_CONFIGS" radio_configs:="$RADIO_CONFIGS" &
LAUNCH_PID=$!

python3 /ws/src/MOCHA/docker/mocha_demo_agent.py
STATUS=$?

kill -TERM "$LAUNCH_PID"
wait "$LAUNCH_PID"
exit "$STATUS"
