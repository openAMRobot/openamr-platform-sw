# SPDX-License-Identifier: MIT
"""Record lossless ROS messages and basic readiness counts in a bounded window."""

import argparse
import base64
import collections
import gzip
import json
import time

from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

MIN_PAIRED_SCANS = 16
MIN_FRESH_GRIDS = 5


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def window(pairs, grids, clocks):
    scans = sorted(t for t in pairs if clocks and clocks[0] <= t <= clocks[-1])
    fresh = sorted(t for t in grids if scans and scans[0] <= t <= scans[-1])
    return scans, fresh[-MIN_FRESH_GRIDS:]


def covered(stamps, grids):
    return bool(stamps and grids and min(stamps) <= grids[0] and max(stamps) >= grids[-1])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output')
    parser.add_argument('--seconds', type=float, default=22)
    args = parser.parse_args()
    rclpy.init()
    node = Node('openamr165_e2_capture')
    readings = collections.defaultdict(list)
    pairs = {'/scan': set(), '/scan_filtered': set()}
    tf = set()
    odom_tf = []
    grid_stamps = set()
    clocks = []
    sensor = qos_profile_sensor_data
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topics = [
        ('/clock', Clock, sensor),
        ('/scan', LaserScan, sensor),
        ('/scan_filtered', LaserScan, sensor),
        ('/tf', TFMessage, sensor),
        ('/tf_static', TFMessage, latched),
        ('/odom', Odometry, sensor),
        ('/local_costmap/costmap', OccupancyGrid, latched),
    ]

    def callback(topic, msg):
        readings[topic].append(serialize_message(msg))
        if topic == '/clock':
            clocks.append(ns(msg.clock))
        if topic in pairs:
            pairs[topic].add(ns(msg.header.stamp))
        if topic in ('/tf', '/tf_static'):
            odom_tf.extend(ns(t.header.stamp) for t in msg.transforms
                           if (t.header.frame_id, t.child_frame_id) == ('odom', 'base_footprint'))
            tf.update((transform.header.frame_id, transform.child_frame_id)
                      for transform in msg.transforms)
        if topic == '/local_costmap/costmap':
            grid_stamps.add(ns(msg.header.stamp))

    for topic, msg_type, qos in topics:
        node.create_subscription(msg_type, topic, lambda msg, t=topic: callback(t, msg), qos)

    start = time.monotonic()
    ready = False
    while time.monotonic() - start < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
        shared = pairs['/scan'] & pairs['/scan_filtered']
        shared, fresh = window(shared, grid_stamps, clocks)
        if len(shared) < MIN_PAIRED_SCANS:
            continue
        new_grids = len(fresh)
        transform_chain = {('odom', 'base_footprint'),
                           ('base_footprint', 'base_link'), ('base_link', 'lidar_link')}
        ready = (new_grids >= MIN_FRESH_GRIDS and len(readings['/clock']) >= 20
                 and bool(readings['/odom']) and transform_chain <= tf and covered(odom_tf, fresh))
        if ready:
            break
    elapsed = time.monotonic() - start
    types = {topic: msg_type.__module__.split('.')[0] + '/msg/' + msg_type.__name__
             for topic, msg_type, _ in topics}
    with gzip.open(args.output, 'wt', encoding='utf-8') as file:
        json.dump({
            'capture_wall_seconds': elapsed,
            'ready': ready,
            'paired_scans': len(pairs['/scan'] & pairs['/scan_filtered']),
            'topics': {topic: {'type': types[topic], 'cdr_base64': [
                base64.b64encode(message).decode('ascii') for message in readings[topic]]}
                for topic, _, _ in topics},
        }, file, separators=(',', ':'))
    print(json.dumps({'capture_wall_seconds': elapsed, 'ready': ready,
                      'counts': {topic: len(readings[topic]) for topic, _, _ in topics},
                      'paired_scans': len(pairs['/scan'] & pairs['/scan_filtered'])}, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ready else 20


if __name__ == '__main__':
    raise SystemExit(main())
