# SPDX-License-Identifier: MIT
"""bt_navigator waits long enough for its servers on a loaded machine (platform-sw #165, OpenRAL review audits #88).
Pure Python over nav2_params.yaml: no ROS, no Nav2 start."""
import os

import yaml

PARAMS = os.path.join(os.path.dirname(__file__), '..', 'config', 'nav2_params.yaml')


def test_bt_navigator_waits_30_s_for_its_action_servers():
    with open(PARAMS) as f:
        bt = yaml.safe_load(f)['bt_navigator']['ros__parameters']
    assert bt['wait_for_service_timeout'] >= 30000, 'milliseconds; 1000 aborted Nav2 on a loaded machine (#165)'


def test_global_costmap_waits_for_the_operator_to_set_the_pose():
    # Bench 17 and 18 Dec 2026: the pose came 114 s, 250 s and 56 min after the stack start.
    with open(PARAMS) as f:
        gc = yaml.safe_load(f)['global_costmap']['global_costmap']['ros__parameters']
    assert gc.get('initial_transform_timeout', 60.0) >= 600.0, 'seconds; 60 aborted Nav2 before the pose was set'


def test_local_costmap_still_fails_fast_without_odometry():
    # odom -> base_link comes from the robot itself; a missing one is a fault, not an operator step.
    with open(PARAMS) as f:
        lc = yaml.safe_load(f)['local_costmap']['local_costmap']['ros__parameters']
    assert lc.get('initial_transform_timeout', 60.0) <= 60.0
