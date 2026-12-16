#!/usr/bin/env python3
"""Emulated robot payload for the MOCHA multi-robot demo.

Runs next to the MOCHA nodes of one robot (same container, same ROS domain):

* publishes the robot's own topics (from topic_configs.yaml) at 1 Hz with a
  sequence number, DEMO_NUM_MSGS messages per topic, starting at DEMO_T0;
* publishes the emulated radio RSSI on mocha/rajant/rssi/<peer> (what
  interface_rajant does with real Rajant radios): high while the link is up,
  0 while DEMO_OFFLINE_ROBOT is out of range (DEMO_OFFLINE_START/END seconds
  after DEMO_T0);
* subscribes to /<other robot><topic> for every other robot, i.e. the data
  that MOCHA's topic_publisher republishes after synchronization;
* at DEMO_T0 + DEMO_DURATION prints one "[agent] REPORT {json}" line with,
  per received stream, the count, the missing sequence numbers (and which of
  them are not explained by the disconnection), and the latencies.

The message timestamp is the publication time at the source, so the receiver
can compute end-to-end delivery latency (all containers share the host clock).
"""
import json
import os
import time

import rclpy
import yaml
from geometry_msgs.msg import PointStamped, Pose, PoseArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32

QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                 history=HistoryPolicy.KEEP_ALL)
MSG_TYPES = {
    "geometry_msgs/PointStamped": PointStamped,
    "geometry_msgs/PoseArray": PoseArray,
    "nav_msgs/Odometry": Odometry,
}
RSSI_UP = 60
RSSI_DOWN = 0


def make_msg(msg_cls, seq, stamp):
    """Build a message of msg_cls that carries seq and stamp."""
    msg = msg_cls()
    if msg_cls is PointStamped:
        msg.header.stamp = stamp
        msg.point.x = float(seq)
    elif msg_cls is Odometry:
        msg.header.stamp = stamp
        msg.pose.pose.position.x = float(seq)
    elif msg_cls is PoseArray:
        msg.header.stamp = stamp
        pose = Pose()
        pose.position.x = float(seq)
        msg.poses.append(pose)
    return msg


def read_msg(msg):
    """Return (seq, stamp seconds) of a message built by make_msg."""
    if isinstance(msg, PointStamped):
        seq = msg.point.x
    elif isinstance(msg, Odometry):
        seq = msg.pose.pose.position.x
    else:
        seq = msg.poses[0].position.x
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    return int(round(seq)), stamp


class DemoAgent(Node):
    def __init__(self):
        super().__init__("mocha_demo_agent")
        env = os.environ
        self.robot = env["ROBOT"]
        self.t0 = float(env["DEMO_T0"])
        self.duration = float(env.get("DEMO_DURATION", "60"))
        self.num_msgs = int(env.get("DEMO_NUM_MSGS", "30"))
        self.offline_robot = env.get("DEMO_OFFLINE_ROBOT", "")
        self.off_start = float(env.get("DEMO_OFFLINE_START", "1e9"))
        self.off_end = float(env.get("DEMO_OFFLINE_END", "1e9"))
        with open(env["ROBOT_CONFIGS"], "r", encoding="utf-8") as f:
            self.robots = yaml.safe_load(f)
        with open(env["TOPIC_CONFIGS"], "r", encoding="utf-8") as f:
            self.topics = yaml.safe_load(f)
        self.peers = self.robots[self.robot]["clients"]

        # Own topics: publishers
        self.own = []
        for t in self.topics[self.robots[self.robot]["node-type"]]:
            cls = MSG_TYPES[t["msg_type"]]
            pub = self.create_publisher(cls, t["msg_topic"], QOS)
            self.own.append((t["msg_topic"], cls, pub))
        self.sent = 0

        # Emulated radio RSSI
        self.rssi_pubs = {p: self.create_publisher(
            Int32, f"mocha/rajant/rssi/{p}", 10) for p in self.peers}

        # Data of the other robots, republished by MOCHA
        self.received = {}
        self._subs = []
        for other, cfg in self.robots.items():
            if other == self.robot:
                continue
            for t in self.topics[cfg["node-type"]]:
                name = f"/{other}{t['msg_topic']}"
                self.received[name] = {}
                self._subs.append(self.create_subscription(
                    MSG_TYPES[t["msg_type"]], name,
                    lambda m, n=name: self.on_msg(n, m), QOS))

        self.create_timer(1.0, self.tick)
        self.done = False
        self.get_logger().info(
            f"{self.robot}: peers={self.peers}, publishing "
            f"{[o[0] for o in self.own]}, listening to {list(self.received)}")

    def rel(self):
        return time.time() - self.t0

    def offline(self, a, b, t):
        if self.offline_robot not in (a, b):
            return False
        return self.off_start <= t < self.off_end

    def on_msg(self, name, msg):
        seq, stamp = read_msg(msg)
        if seq not in self.received[name]:
            now = time.time()
            self.received[name][seq] = {
                "sent": stamp - self.t0, "arrived": now - self.t0,
                "latency": now - stamp}

    def tick(self):
        t = self.rel()
        if t < 0:
            return
        for p, pub in self.rssi_pubs.items():
            up = not self.offline(self.robot, p, t)
            pub.publish(Int32(data=RSSI_UP if up else RSSI_DOWN))
        if self.sent < self.num_msgs:
            stamp = self.get_clock().now().to_msg()
            for _, cls, pub in self.own:
                pub.publish(make_msg(cls, self.sent, stamp))
            self.sent += 1
        if t >= self.duration:
            self.report()
            self.done = True

    def expected_loss(self, name, seq):
        """True if seq of stream name was produced while its path was down.

        MOCHA only exchanges the latest message of each (robot, topic) at
        every sync (get_header_list(filter_latest=True)), so messages
        produced and superseded during a disconnection are not backfilled.
        Message seq is published at about T0 + seq s (1 s margin each side).
        """
        if self.offline_robot not in (self.robot, name.split("/")[1]):
            return False
        return self.off_start - 1 <= seq <= self.off_end + 1

    def report(self):
        recv = {}
        for name, msgs in self.received.items():
            lat = sorted(v["latency"] for v in msgs.values())
            missing = sorted(set(range(self.num_msgs)) - set(msgs))
            after = [v["arrived"] - self.off_end for v in msgs.values()
                     if v["arrived"] >= self.off_end]
            recv[name] = {
                "count": len(msgs),
                "last_seq": max(msgs) if msgs else None,
                "missing": missing,
                "unexpected_missing": [k for k in missing
                                       if not self.expected_loss(name, k)],
                "lat_median": lat[len(lat) // 2] if lat else None,
                "lat_max": lat[-1] if lat else None,
                "first_after_reconnect": min(after) if after else None,
            }
        out = {"robot": self.robot, "sent_per_topic": self.sent,
               "topics": [o[0] for o in self.own], "received": recv,
               "offline_robot": self.offline_robot,
               "offline_window": [self.off_start, self.off_end]}
        print("[agent] REPORT " + json.dumps(out), flush=True)


def main():
    rclpy.init()
    node = DemoAgent()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
