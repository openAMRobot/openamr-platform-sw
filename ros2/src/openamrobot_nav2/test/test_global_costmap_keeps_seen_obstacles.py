# SPDX-License-Identifier: MIT
"""
The global costmap must not drop an obstacle that is still there (platform-sw#251).

Bench session 15 Dec 2026, test C4, reproduced in simulation with an unmapped wall
across the room. Two ways the wall left the global costmap:

1. Recovery cleared the global costmap around the robot. Cells in the lidar's
   masked sector were not marked again until the base turned, and the next plan
   went through them, 1.2 to 1.4 m from the base.
2. raytrace_max_range (3.0 m) was above obstacle_max_range (2.5 m). A wall between
   the two ranges is cleared by rays and never marked again.

Configuration checks only. The measurement is the simulation run described on #251.
"""
import os
import xml.etree.ElementTree as ET

import yaml

_PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_TREES = ('navigate_to_pose.xml', 'navigate_through_poses.xml')


def test_no_default_tree_clears_the_global_costmap():
    for filename in _TREES:
        root = ET.parse(os.path.join(_PKG, 'behavior_trees', filename)).getroot()
        clears = [node.get('name') or node.tag for node in root.iter()
                  if 'global_costmap' in (node.get('service_name') or '')]
        assert clears == [], (
            f'{filename}: {clears} clears the global costmap. An obstacle the lidar cannot '
            'see at that moment is erased and the next plan goes through it (#251)')


def test_global_costmap_does_not_raytrace_beyond_its_marking_range():
    with open(os.path.join(_PKG, 'config', 'nav2_params.yaml'), encoding='utf-8') as f:
        params = yaml.safe_load(f)['global_costmap']['global_costmap']['ros__parameters']
    layer = params['obstacle_layer']
    sources = layer['observation_sources'].split()
    assert sources, 'the global obstacle layer has no observation source'
    for name in sources:
        source = layer[name]
        if not source.get('clearing', False):
            continue
        assert source['raytrace_max_range'] <= source['obstacle_max_range'], (
            f'global costmap source {name}: raytrace_max_range {source["raytrace_max_range"]} m is '
            f'above obstacle_max_range {source["obstacle_max_range"]} m. Obstacles between the two '
            'are cleared and never marked again (#251)')
