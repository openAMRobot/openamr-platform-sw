# SPDX-License-Identifier: MIT
"""Assess both live captures against the same direction assertions."""

import argparse
import base64
import gzip
import json
import math
from pathlib import Path
import re
import statistics
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

if __package__:
    from .capture import window, MIN_FRESH_GRIDS, MIN_PAIRED_SCANS, ns
else:
    from capture import window, MIN_FRESH_GRIDS, MIN_PAIRED_SCANS, ns


class DataBlocked(Exception):
    """A prerequisite for classifying a direction assertion was absent."""


def require(condition, reason):
    if not condition:
        raise DataBlocked(reason)


def read_capture(path):
    require(path.is_file(), f'missing {path.name}')
    with gzip.open(path, 'rt', encoding='utf-8') as file:
        dataset = json.load(file)
    require(dataset['ready'], f'{path.name} did not reach capture readiness')
    messages = {}
    for topic, records in dataset['topics'].items():
        message_type = get_message(records['type'])
        messages[topic] = [deserialize_message(base64.b64decode(record), message_type)
                           for record in records['cdr_base64']]
    return dataset['capture_wall_seconds'], messages


def xyz(position):
    return [position.x, position.y, position.z]


def yaw_of(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)))


def transform_summary(records):
    transforms = {}
    for message in records:
        for item in message.transforms:
            p, q = item.transform.translation, item.transform.rotation
            transforms[(item.header.frame_id, item.child_frame_id)] = {
                'xyz_m': xyz(p), 'quaternion_xyzw': [q.x, q.y, q.z, q.w],
                'yaw_deg': yaw_of(q),
            }
    return transforms


def scan_windows(message):
    start, step, end = message.angle_min, message.angle_increment, message.angle_max
    require(all(map(math.isfinite, (start, step, end))) and step != 0 and
            math.isclose(start + (len(message.ranges) - 1) * step, end,
                         rel_tol=0, abs_tol=1e-5), 'invalid scan angles')
    windows = {'near_pi': [], 'near_zero': []}
    for index, distance in enumerate(message.ranges):
        if not math.isfinite(distance):
            continue
        angle = math.degrees(message.angle_min + index * message.angle_increment)
        if 0.66 <= distance <= 0.68:
            if abs(math.remainder(angle - 180, 360)) <= 3:
                windows['near_pi'].append([angle, distance])
            if abs(math.remainder(angle, 360)) <= 3:
                windows['near_zero'].append([angle, distance])
    return {'stamp_s': ns(message.header.stamp) / 1e9, **windows}


def rotate(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c*x - s*y, s*x + c*y


def costmap_summary(grid, buffer):
    from rclpy.time import Time
    from tf2_ros import TransformException
    try:
        pose = buffer.lookup_transform(
            'base_link', 'odom', Time.from_msg(grid.header.stamp)).transform
    except TransformException as exc:
        raise DataBlocked(str(exc)) from exc
    angle = math.radians(yaw_of(grid.info.origin.orientation))
    yaw = math.radians(yaw_of(pose.rotation))
    origin = grid.info.origin.position
    front, rear = [], []
    for index, value in enumerate(grid.data):
        if value != 100:
            continue
        x = (index % grid.info.width + 0.5) * grid.info.resolution
        y = (index // grid.info.width + 0.5) * grid.info.resolution
        x, y = rotate(x, y, angle)
        x, y = rotate(x + origin.x, y + origin.y, yaw)
        x += pose.translation.x
        y += pose.translation.y
        if abs(y) <= 0.22:
            if 0.87 <= x <= 1.15:
                front.append([x, y])
            if -1.15 <= x <= -0.87:
                rear.append([x, y])
    return {'stamp_s': ns(grid.header.stamp) / 1e9, 'frame': grid.header.frame_id,
            'shape_cells': [grid.info.width, grid.info.height],
            'resolution_m': grid.info.resolution, 'origin_xy_m': xyz(origin)[:2],
            'front_xy_m': front, 'rear_xy_m': rear,
            'all_lethal': sum(value == 100 for value in grid.data)}


def sample(path, expected_mount):
    elapsed, data = read_capture(path)
    clock = [ns(message.clock) for message in data['/clock']]
    require(len(clock) >= 20 and clock[-1] > clock[0] and
            all(a <= b for a, b in zip(clock, clock[1:])), 'clock missing, frozen or regressed')
    transforms = transform_summary(data['/tf_static'] + data['/tf'])
    chain = [('odom', 'base_footprint'),
             ('base_footprint', 'base_link'), ('base_link', 'lidar_link')]
    require(all(link in transforms for link in chain), 'TF chain incomplete')
    mount = transforms[('base_link', 'lidar_link')]
    require(mount['xyz_m'] == [0.33, 0.0, 0.124], 'LiDAR translation differs from E1')
    if expected_mount == 0:
        require(math.isclose(abs(mount['yaw_deg']), expected_mount, abs_tol=0.1),
                'wrong model loaded')
    odom = data['/odom']
    require(bool(odom) and all(math.hypot(*xyz(m.pose.pose.position)[:2]) < 0.004 and
            abs(yaw_of(m.pose.pose.orientation)) < 1 for m in odom),
            'odometry missing or robot moved')
    raw = {ns(msg.header.stamp): msg for msg in data['/scan']}
    filtered = {ns(msg.header.stamp): msg for msg in data['/scan_filtered']}
    from tf2_ros import Buffer
    buffer = Buffer()
    for topic, insert in (('/tf_static', buffer.set_transform_static),
                          ('/tf', buffer.set_transform)):
        for msg in data[topic]:
            for transform in msg.transforms:
                insert(transform, 'simulation')
    grids = {ns(m.header.stamp): m for m in data['/local_costmap/costmap']}
    paired, fresh = window(raw.keys() & filtered.keys(), grids, clock)
    require(len(paired) >= MIN_PAIRED_SCANS and paired[-1] > paired[0],
            f'fewer than {MIN_PAIRED_SCANS} fresh paired scans')
    for stream in (raw, filtered):
        require(all(stream[t].header.frame_id == 'lidar_link' and len(stream[t].ranges) == 360 and
                    math.isclose(stream[t].range_min, 0.05, abs_tol=1e-6) and
                    stream[t].range_max == 10.0 and
                    any(math.isfinite(r) for r in stream[t].ranges)
                    for t in paired), 'missing finite ranges or scan geometry differs from E1')
    selected = [grids[t] for t in fresh]
    require(len(selected) == MIN_FRESH_GRIDS and all(
        m.header.frame_id == 'odom' and (m.info.width, m.info.height) == (60, 60) and
        math.isclose(m.info.resolution, 0.05, abs_tol=1e-6) and len(m.data) == 3600
        for m in selected), 'fewer than five fresh 3 × 3 m local costmaps')
    return {
        'capture_wall_seconds': elapsed,
        'messages': {topic: len(messages) for topic, messages in data.items()},
        'clock_span_s': [clock[0] / 1e9, clock[-1] / 1e9],
        'tf': {'->'.join(pair): transforms[pair] for pair in chain},
        'paired': len(paired),
        'raw': [scan_windows(raw[t]) for t in paired],
        'filtered': [scan_windows(filtered[t]) for t in paired],
        'costmaps': [costmap_summary(grid, buffer) for grid in selected],
    }


def inspect_scene(run):
    for file in ('spawn-robot.log', 'spawn-obstacle.log', 'controller-state.log',
                 'gz-pose-after.log', 'obstacle-pose.log'):
        require((run / file).is_file(), f'missing {file}')
    for file in ('spawn-robot.log', 'spawn-obstacle.log'):
        require('Entity creation successful' in (run / file).read_text(),
                f'spawn failed in {file}')
    require("label='active'" in (run / 'controller-state.log').read_text(), 'controller inactive')

    def model_pose(file, name):
        content = (run / file).read_text().split(f'- Name: {name}\n')
        require(len(content) == 2, f'Gazebo pose missing for {name}')
        values = [list(map(float, s.split()))
                  for s in re.findall(r'^\s*\[([-0-9. ]+)\]$', content[1], re.M)]
        require(len(values) == 2 and all(len(vector) == 3 for vector in values),
                f'invalid Gazebo pose for {name}')
        return values

    robot, obstacle = (
        model_pose('gz-pose-after.log', 'openamrobot'),
        model_pose('obstacle-pose.log', 'e2_obstacle'),
    )
    require(math.isclose(obstacle[0][0], 1.15, abs_tol=0.001) and abs(obstacle[0][1]) < 0.001 and
            math.hypot(*robot[0][:2]) < 0.004 and abs(robot[1][2]) < math.radians(1),
            'scene pose outside tolerance')
    return {'robot_xyz_rpy': robot, 'box_xyz_rpy': obstacle}


def assess(run, expected_mount):
    world = inspect_scene(run)
    before = sample(run / 'before.cdr.json.gz', expected_mount)
    after = sample(run / 'after.cdr.json.gz', expected_mount)
    require(after['clock_span_s'][0] > before['clock_span_s'][1],
            'after window is not later than before')
    require(all(not hits['near_pi'] and not hits['near_zero'] for hits in before['raw']),
            'target-distance band already present in the empty scene')
    require(all(not grid['front_xy_m'] and not grid['rear_xy_m'] for grid in before['costmaps']),
            'target costmap regions occupied before obstacle spawn')
    checks = {
        'mount_at_pi': all(math.isclose(abs(s['tf']['base_link->lidar_link']['yaw_deg']),
                                        180, abs_tol=0.1) for s in (before, after)),
        'raw_scan_box_at_pi': all(
            frame['near_pi'] and not frame['near_zero'] for frame in after['raw']),
        'filtered_scan_preserves_box_at_pi': all(r['near_pi'] and r['near_pi'] == f['near_pi']
                                                 for r, f in zip(after['raw'], after['filtered'])),
        'local_costmap_marks_forward_box': all(
            g['front_xy_m'] and not g['rear_xy_m'] for g in after['costmaps']),
    }
    relocated = all(frame['near_zero'] and not frame['near_pi'] for frame in after['raw'])
    filtered_zero = sum(len(frame['near_zero']) for frame in after['filtered'])
    box_ranges = [r for frame in after['raw'] for _, r in frame['near_pi'] + frame['near_zero']]
    metrics = {
        'obstacle_ranges_min_median_max_m': [min(box_ranges),
                                             statistics.median(box_ranges), max(box_ranges)]
        if box_ranges else [],
        'raw_near_pi_hits_each': [len(frame['near_pi']) for frame in after['raw']],
        'raw_near_zero_hits_each': [len(frame['near_zero']) for frame in after['raw']],
        'filtered_near_zero_hits_total': filtered_zero,
        'costmap_front_cells_each': [len(grid['front_xy_m']) for grid in after['costmaps']],
        'costmap_rear_cells_each': [len(grid['rear_xy_m']) for grid in after['costmaps']],
    }
    return {'world_pose': world, 'before': before, 'after': after, 'checks': checks,
            'verdict': 'GREEN' if all(checks.values()) else 'RED',
            'expected_yaw_zero_signature': relocated and filtered_zero == 0
            and all(not g['front_xy_m'] and not g['rear_xy_m'] for g in after['costmaps']),
            'metrics': metrics}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('case_dir', type=Path)
    parser.add_argument('--mount', type=float, required=True, choices=[0, 180])
    args = parser.parse_args()
    try:
        report = assess(args.case_dir, args.mount)
    except DataBlocked as error:
        print(json.dumps({'verdict': 'BLOCKED', 'reason': str(error)}))
        return 20
    except Exception as error:
        print(json.dumps({'verdict': 'ERROR', 'reason': f'{type(error).__name__}: {error}'}))
        return 30
    if args.mount == 0 and not (
            report['verdict'] == 'RED' and
            report['expected_yaw_zero_signature']):
        report.update(verdict='ERROR', reason='invalid yaw-zero control')
        print(json.dumps(report, indent=2))
        return 30
    print(json.dumps(report, indent=2))
    return 0 if report['verdict'] == 'GREEN' else 10


if __name__ == '__main__':
    sys.exit(main())
