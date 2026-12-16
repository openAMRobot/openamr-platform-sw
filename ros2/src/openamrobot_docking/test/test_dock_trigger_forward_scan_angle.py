#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""The docking sequencer's forward scan cone must point where the robot drives.

dock_trigger reads its forward obstacle check and its final lidar stop in the scan frame,
around `obstacle_scan_forward_angle`. The LiDAR is mounted with a yaw (lidar_joint), so the
angle has to match that yaw. With 0 on a mount rotated by pi the cone looks at the masked
rear sector: the lidar stop never fires and the approach ends in a timeout at the dock.

Read from the launch source and the xacro, so it runs without a ROS graph.
"""
import ast
import math
import os
import re

import pytest

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LAUNCH_DIR = os.path.join(PKG_DIR, 'launch')
XACRO = os.path.join(os.path.dirname(PKG_DIR), 'openamrobot_description', 'urdf',
                     'robo_urdf.urdf.xacro')

# Every launch file that starts dock_trigger.
PROFILES = ['openamrobot_docking.launch.py', 'docking_real.launch.py',
            'docking_composed.launch.py']


def _lidar_mount_yaw():
    text = open(XACRO, encoding='utf-8').read()
    joint = re.search(r'<joint\s+name="lidar_joint".*?</joint>', text, re.S)
    assert joint, 'lidar_joint not found in the description'
    # Comments quote older origins; only the live <origin> counts.
    body = re.sub(r'<!--.*?-->', '', joint.group(0), flags=re.S)
    rpy = re.search(r'<origin[^>]*rpy="([^"]+)"', body, re.S)
    assert rpy, 'lidar_joint has no rpy'
    yaw = rpy.group(1).split()[2]
    named = {'${pi}': math.pi, '${-pi}': -math.pi}
    return named[yaw] if yaw in named else float(yaw)


def _dock_trigger_forward_angle(profile):
    """The literal obstacle_scan_forward_angle given to dock_trigger, or None if not set."""
    path = os.path.join(LAUNCH_DIR, profile)
    tree = ast.parse(open(path, encoding='utf-8').read(), filename=path)
    nodes = []
    for call in ast.walk(tree):
        if not isinstance(call, ast.Call):
            continue
        kwargs = {kw.arg: kw.value for kw in call.keywords if kw.arg}
        exe = kwargs.get('executable')
        if isinstance(exe, ast.Constant) and exe.value == 'dock_trigger.py':
            nodes.append(kwargs)
    assert len(nodes) == 1, f'{profile}: expected one dock_trigger node, found {len(nodes)}'
    for item in ast.walk(nodes[0]['parameters']):
        if not isinstance(item, ast.Dict):
            continue
        for key, value in zip(item.keys, item.values):
            if isinstance(key, ast.Constant) and key.value == 'obstacle_scan_forward_angle':
                return ast.literal_eval(value)
    return None


def _angle_diff(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def test_lidar_mount_yaw_is_read_from_the_description():
    assert _angle_diff(_lidar_mount_yaw(), math.pi) < 1e-6


@pytest.mark.parametrize('profile', PROFILES)
def test_forward_scan_angle_matches_the_lidar_mount(profile):
    angle = _dock_trigger_forward_angle(profile)
    assert angle is not None, (
        f'{profile}: obstacle_scan_forward_angle is not set, so dock_trigger uses 0 rad')
    assert _angle_diff(angle, _lidar_mount_yaw()) < 0.01, (
        f'{profile}: forward scan angle {angle} rad, LiDAR mount yaw {_lidar_mount_yaw():.5f} rad')
