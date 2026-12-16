---
venue: ICRA
year: 2024
repo: KumarRobotics__MOCHA
url: https://github.com/KumarRobotics/MOCHA
commit: bfbde0d
paper: Enabling Large-scale Heterogeneous Collaboration with Opportunistic Communications
languages: Python
ros: ROS 2 Humble
upstream_docker: none
replication_files: Dockerfile, docker/entrypoint.sh, docker/run_tests.sh, docker/run_multirobot_demo.sh, docker/robot_entry.sh, docker/mocha_demo_agent.py, docker/summarize_demo.py, docker/config/{robot,topic,radio}_configs.yaml
base_image: ros:humble-ros-base
gpu_required: "no"
data: synthetic
demo: "colcon test of mocha_core (22 unit tests); plus a 3-robot emulation (basestation, ground1, aerial1 in 3 containers on a private internal Docker network, emulated RSSI, aerial1 disconnected for 14 s) checking opportunistic and multi-hop synchronization"
run_command: docker build -t osrr/kumarrobotics__mocha:demo . && docker run --rm --cpus=3 --network none -e ROS_DOMAIN_ID=16 osrr/kumarrobotics__mocha:demo && docker/run_multirobot_demo.sh osrr/kumarrobotics__mocha:demo
result: partial
result_detail: "colcon test 7 files/22 tests passed; 3-robot container emulation PASS in 3 runs: all 8 streams (incl. relayed ground1<->aerial1) got their final message, 167-170/240 messages delivered, median latency 0.1-1.3 s, aerial1 data resynced within ~1 s of reconnection; messages produced during its 14 s outage not backfilled (latest-only sync by design); field experiments with Rajant radios and robots not reproducible"
fixes: none to upstream code; Rajant radio interface replaced by emulated RSSI publisher and docker network disconnect/connect; hostnames instead of IPs in robot_configs; ROS_LOCALHOST_ONLY=1 so only MOCHA links the robots
image_size: 776 MB
build_minutes: 3
work_minutes: 60
date: "2026-12-16"
---

## Summary

MOCHA is a ROS 2 (Python) communication stack: each robot stores its own and
received ROS messages in a local database, and when a peer is in radio range
(RSSI above a threshold) a SMACH synchronization channel over ZeroMQ pulls the
newer messages, so data spreads opportunistically and through intermediate
robots. The repository (branch `ros2`) has no Dockerfile. I added one on
`ros:humble-ros-base` that builds the three packages and runs the upstream unit
tests (22 tests, all pass), plus a host script that runs a 3-robot team in three
containers linked only by MOCHA over a private internal Docker network, with the
Rajant radio RSSI emulated and one robot physically disconnected for 14 s. The
data flow (direct, relayed and post-reconnection) works as described. The
paper's results come from field deployments with heterogeneous robots and Rajant
mesh radios, which cannot be reproduced here, so the result is `partial`.

## Repository

- `mocha_core` (method: database, header hashing, ZMQ comm node, SMACH sync
  channel, database server, translator, topic publisher, configs, pytest tests),
  `mocha_launch` (per-robot launch files), `interface_rajant` (RSSI from Rajant
  BreadCrumb radios through a proprietary Java API jar, not distributed).
- CI (`.github/workflows/build.yaml`) builds and tests on `osrf/ros:{humble,jazzy}-desktop`.
- Dependencies: rclpy, smach, vision_msgs, python3-zmq, lz4, colorama, pytest.

## Steps

1. Read README, CI workflow, CMakeLists and the sources. No upstream Docker
   files. No neural networks; GPU not needed (CPU-only runs with
   `-e NVIDIA_VISIBLE_DEVICES=void`, `--cpus=3`; build with
   `colcon build --parallel-workers 3`, `MAKEFLAGS=-j3`).
2. `Dockerfile` on `ros:humble-ros-base` (smaller than the CI's desktop image),
   apt deps as in CI plus `iputils-ping` (mocha.py pings its own IP at start),
   non-root user `mocha`, workspace `/ws`. First build: about 3 min, no errors.
3. Default command `docker/run_tests.sh` (`colcon test --packages-select mocha_core`,
   results in a `mktemp` dir). Run with `--network none -e ROS_DOMAIN_ID=16`
   (tests use 127.0.0.1 only): 7 test files, 22 tests passed in 1 min 50 s.
4. Multi-robot emulation (`docker/run_multirobot_demo.sh`): three containers
   `osrr_mocha_{basestation,ground1,aerial1}` on `docker network create --internal`
   (no host networking touched), `ROS_LOCALHOST_ONLY=1` + `ROS_DOMAIN_ID=16` in
   each so DDS never crosses containers and MOCHA's ZMQ channels are the only
   link. `docker/config/robot_configs.yaml` uses container hostnames as
   `IP-address` (ZMQ server binds `tcp://*`, clients connect by name; the self
   ping resolves the own hostname). ground1 and aerial1 have only the base
   station as client, so their mutual data must be relayed. `mocha_demo_agent.py`
   in each container publishes the robot's topics (30 messages, 1 Hz, sequence
   number + source timestamp) and the emulated RSSI on `mocha/rajant/rssi/<peer>`
   (60, or 0 while aerial1 is out of range), and records what MOCHA republishes
   as `/<robot><topic>`. The host script disconnects aerial1 from the network at
   T0+8 s and reconnects it at T0+22 s.
5. First run: data flowed (direct and relayed), but messages 7..20 of every
   stream to/from aerial1 never arrived after reconnection, and the containers
   did not exit. Reading `synchronize_channel.py`: the server answers GHEAD with
   `get_header_list(filter_latest=True)` and the client keeps only
   `headers_not_in_local(..., newer=True)`, i.e. each sync transfers only the
   latest message per (robot, topic) (marked FIXME upstream; `msg_history` in the
   topic config is not used). So superseded messages from the outage are not
   backfilled by design; the PASS criterion was changed to: every stream gets its
   final message, and nothing is missing except messages produced while the
   path was down (±1 s). The hang was `kill -INT` on a background job of a
   non-interactive bash (SIGINT ignored); switched to SIGTERM.
6. Three further runs (last on the final image): PASS each time, containers and network removed at the end.
7. pyflakes, bandit and shellcheck on `docker/`: no findings.

## Result

Unit tests (`docker run --rm --network none -e ROS_DOMAIN_ID=16 osrr/kumarrobotics__mocha:demo`):

```
1: ============================== 3 passed in 3.08s ===============================
2: ============================== 5 passed in 5.33s ===============================
3: ============================== 1 passed in 2.20s ===============================
4: ============================== 6 passed in 48.42s ==============================
5: ============================== 3 passed in 25.00s ==============================
6: ============================== 2 passed in 12.32s ==============================
7: ============================== 2 passed in 10.31s ==============================
100% tests passed, 0 tests failed out of 7
Summary: 7 tests, 0 errors, 0 failures, 0 skipped
[demo] RESULT: PASS
```

3-robot emulation (run 3; lat = source publish to republish at receiver, s;
reconnect = first delivery after aerial1 came back, s):

```
[demo] t=8 s: aerial1 disconnected (out of range)
[demo] t=22 s: aerial1 reconnected
receiver     stream                     recv  last  lat_med  lat_max reconnect  missing
aerial1      /basestation/target_goals  16/30    29     0.32     0.34      0.94  [8, 9, ..., 21]
aerial1      /ground1/odometry         16/30    29     1.25     1.27      0.94  [7, 8, ..., 20]
aerial1      /ground1/pose             16/30    29     1.25     1.27      0.94  [7, 8, ..., 20]
basestation  /aerial1/pose             16/30    29     0.75     0.77      0.65  [7, 8, ..., 20]
basestation  /ground1/odometry         30/30    29     0.96     0.98      0.61  []
basestation  /ground1/pose             30/30    29     0.96     0.98      0.61  []
ground1      /aerial1/pose             16/30    29     0.82     0.84      0.73  [7, 8, ..., 20]
ground1      /basestation/target_goals  30/30    29     0.11     0.13      0.73  []
[demo] aerial1 out of range during T0+8..22 s
[demo] robots reporting: 3; messages delivered: 170/240
[demo] RESULT: PASS
```

Run 2 was equivalent (167/240, PASS). Relayed streams (ground1 <-> aerial1 via
basestation) have about twice the single-hop latency, as expected with 1 Hz
RSSI-triggered syncs on each hop.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/KumarRobotics__MOCHA.git
cd KumarRobotics__MOCHA
docker build -t osrr/kumarrobotics__mocha:demo .
# upstream unit tests (~2 min)
docker run --rm --network none -e ROS_DOMAIN_ID=16 osrr/kumarrobotics__mocha:demo
# 3 robots in 3 containers on a private internal network (~90 s); creates and
# removes the network "mocha_demo_net" and containers osrr_mocha_*
docker/run_multirobot_demo.sh osrr/kumarrobotics__mocha:demo <log dir>
```

## Limitations / notes

- The paper's evaluation (field deployments of heterogeneous ground/aerial
  robots with Rajant mesh radios, data dissemination over the mission) cannot be
  reproduced: no robots, no radios, and `interface_rajant` needs a proprietary
  BreadCrumb API jar. RSSI is emulated by a publisher and the radio link by
  `docker network disconnect/connect`; latencies above are dominated by the
  1 Hz sync trigger, not by a real radio.
- Observed design property of the current `ros2` branch: each sync only
  transfers the latest message per (robot, topic); messages superseded while a
  robot is out of range are never delivered, whatever `msg_history` says in
  topic_configs.yaml (`WHOLE_HISTORY` is ignored; FIXME in the code).
- The image runs as non-root user `mocha`; ping works with Docker's default
  NET_RAW capability.
- No upstream files were modified.

## Reviewer note (main session, 2026-12-16)
Partial confirmed. The unit tests pass (22/22). The 3-robot container emulation shows opportunistic sync and relaying through the base station working, but the radios are faked (a signal-strength publisher plus docker network disconnect/connect), and the paper's field experiments with Rajant radios and real robots cannot be reproduced. Finding: the current ros2 branch syncs only the latest message per (robot, topic), the WHOLE_HISTORY setting is ignored, and the code marks this FIXME. The demo's PASS check was adapted to that behaviour.
