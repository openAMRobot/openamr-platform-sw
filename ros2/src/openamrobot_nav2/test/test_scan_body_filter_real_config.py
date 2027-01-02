# SPDX-License-Identifier: MIT
"""The real-robot body mask removes what the S3 sees of the robot, and nothing farther (platform-sw #252).
Pure Python over scan_body_filter_real.yaml: no ROS."""
import os

import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', '..', 'openamrobot_perception', 'config',
                      'scan_body_filter_real.yaml')

# Release 1 robot, 17 Dec 2026, raw /scan, robot still, returns under 0.45 m
# (bags NAV7_s3-body-mask-204025 and NAV7-after_s3-body-mask-231652).
# (from deg, to deg, longest range m)
S3_BODY_RETURNS = (
    (-100.6, -82.7, 0.185),   # left posts
    (-50.6, -45.0, 0.318),    # left column: the one that held collision_monitor at zero
    (-45.0, 47.2, 0.427),     # body around the mount
    (76.3, 95.4, 0.197),      # right posts
)
# Scan angle 0 points to the rear (lidar yaw pi), so the direction of travel is at +/-180 deg.
FORWARD_CONE_DEG = 150.0


def _params():
    with open(CONFIG) as f:
        return yaml.safe_load(f)['scan_body_filter']['ros__parameters']


def _pairs(flat):
    return [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]


def _removed(p, deg, rng):
    """Same rule as scan_body_filter.py."""
    if any(lo <= deg <= hi for lo, hi in _pairs(p['full_mask_sectors_deg'])):
        return True
    return rng < p['close_max'] and any(lo <= deg <= hi for lo, hi in _pairs(p['close_mask_sectors_deg']))


def test_every_measured_body_return_is_removed():
    p = _params()
    for lo, hi, rng in S3_BODY_RETURNS:
        for deg in (lo, (lo + hi) / 2, hi):
            assert _removed(p, deg, rng), f'body return at {deg} deg, {rng} m reaches /scan_filtered'


def test_the_close_sectors_keep_obstacles_from_0_40_m():
    p = _params()
    assert p['close_max'] <= 0.40
    for lo, hi in _pairs(p['close_mask_sectors_deg']):
        for deg in (lo + 1.0, (lo + hi) / 2, hi - 1.0):
            if not any(a <= deg <= b for a, b in _pairs(p['full_mask_sectors_deg'])):
                assert not _removed(p, deg, 0.40), f'an obstacle at {deg} deg, 0.40 m is removed'


def test_no_mask_reaches_the_direction_of_travel():
    p = _params()
    for lo, hi in _pairs(p['full_mask_sectors_deg']) + _pairs(p['close_mask_sectors_deg']):
        assert -FORWARD_CONE_DEG < lo <= hi < FORWARD_CONE_DEG, f'sector {lo}..{hi} deg masks the front'
