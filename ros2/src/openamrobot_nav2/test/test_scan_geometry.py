# SPDX-License-Identifier: MIT
"""Check timing and cell transforms without launching a simulator."""

import fcntl
import math
import os
from pathlib import Path
import subprocess

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import pytest
from scan_orientation.assess import costmap_summary, DataBlocked, scan_windows
from scan_orientation.capture import covered, window
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer


def test_window():
    assert window({1, 3, 5, 7, 9}, range(10), [2, 8]) == ([3, 5, 7], [3, 4, 5, 6, 7])


def test_tf_bounds():
    assert not covered([1, 5], [2, 6])
    assert not covered([3, 7], [2, 6])
    assert covered([2, 6], [2, 6])


def test_rotated_cell():
    # Vehicle at (2, 3) faces +Y. The first cell center is at (2, 4).
    buffer = Buffer()
    tf = TransformStamped()
    tf.header.frame_id = 'odom'
    tf.child_frame_id = 'base_link'
    tf.header.stamp.sec = 10
    tf.transform.translation.x = 2.0
    tf.transform.translation.y = 3.0
    tf.transform.rotation.w = tf.transform.rotation.z = math.sqrt(0.5)
    buffer.set_transform(tf, 'test')
    grid = OccupancyGrid()
    grid.header = tf.header
    grid.info.width = grid.info.height = 60
    grid.info.resolution = 0.05
    grid.info.origin.orientation = tf.transform.rotation
    grid.info.origin.position.x = 2.025
    grid.info.origin.position.y = 3.975
    grid.data = [100] + [0] * 3599
    result = costmap_summary(grid, buffer)
    assert len(result['front_xy_m']) == 1
    assert math.dist(result['front_xy_m'][0], [1, 0]) < 1e-6
    assert not result['rear_xy_m']


@pytest.mark.parametrize('angle, expected', [
    (180, 'near_pi'), (-180, 'near_pi'), (360, 'near_zero'), (441, None)])
def test_periodic_angles(angle, expected):
    start = math.radians(angle)
    scan = LaserScan(angle_min=start, angle_max=start, angle_increment=0.01, ranges=[0.67])
    hits = scan_windows(scan)
    for key in ('near_pi', 'near_zero'):
        assert bool(hits[key]) == (key == expected)


@pytest.mark.parametrize('step, end', [(0.0, 0.0), (math.nan, 0.0), (0.1, 0.5)])
def test_invalid_angles(step, end):
    scan = LaserScan(angle_increment=step, angle_max=end, ranges=[0.67, 0.67])
    with pytest.raises(DataBlocked):
        scan_windows(scan)


def test_busy_domain(tmp_path):
    runner = Path(__file__).parent / 'scan_orientation' / 'run-case.sh'
    with open('/tmp/scan165-domain-97.lock', 'a') as lock:
        fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
        result = subprocess.run(
            ['bash', runner.resolve(), tmp_path, 'original'],
            env=dict(os.environ, SCAN165_DOMAIN_ID='97', PATH='/usr/bin:/bin'),
            capture_output=True, timeout=5)
    assert result.returncode == 20
    assert b'Domain 97 locked' in result.stdout
    assert not (tmp_path / 'inputs').exists()
