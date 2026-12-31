# SPDX-License-Identifier: MIT
"""Prepare the E1 scene and the single-joint E2 model variant."""

import difflib
import math
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from openamrobot_clearance_trials.scene import model_sdf, world_sdf


def main():
    root = Path(sys.argv[1])
    output = root / 'inputs'
    output.mkdir()
    description = Path(__file__).resolve().parents[3] / 'openamrobot_description/urdf'
    original = subprocess.check_output(
        ['xacro', str(description / 'robo_urdf.urdf.xacro'),
         'legacy_camera:=false', 'base_tilt:=bt10'],
        text=True,
    )
    joint = ET.fromstring(original).find("./joint[@name='lidar_joint']")
    origin = joint.find('origin')
    assert joint.find('parent').get('link') == 'base_link'
    assert joint.find('child').get('link') == 'lidar_link'
    xyz = tuple(map(float, origin.get('xyz').split()))
    roll, pitch, yaw = map(float, origin.get('rpy').split())
    if xyz != (0.33, 0, 0.124) or roll or pitch or not math.isfinite(yaw):
        raise ValueError('unexpected lidar geometry')
    # Keep the original unchanged even if the shipped yaw regresses.
    tree = ET.fromstring(original)
    tree.find("./joint[@name='lidar_joint']/origin").set('rpy', '0 0 0')
    modified = ET.tostring(tree, encoding='unicode')
    original_xml = ET.tostring(ET.fromstring(original), encoding='unicode')
    (output / 'original.urdf').write_text(original)
    (output / 'yaw-zero.urdf').write_text(modified)
    diff = difflib.unified_diff(
        original_xml.splitlines(keepends=True), modified.splitlines(keepends=True),
        fromfile='original.urdf', tofile='yaw-zero.urdf',
    )
    (output / 'model.diff').write_text(''.join(diff))
    (output / 'clearance.sdf').write_text(world_sdf())
    (output / 'obstacle.sdf').write_text(model_sdf(
        'e2_obstacle', 'box', ((0.30, 0.40), (1.15, 0.0, 0.0)), 0.50,
    ))
    (output / 'sim_time.yaml').write_text('/**:\n  ros__parameters:\n    use_sim_time: true\n')


if __name__ == '__main__':
    main()
