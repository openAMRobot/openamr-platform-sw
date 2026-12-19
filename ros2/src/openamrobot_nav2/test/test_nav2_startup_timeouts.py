# SPDX-License-Identifier: MIT
"""bt_navigator waits long enough for its servers on a loaded machine (platform-sw #165, #254,
OpenRAL review audits #88). Pure Python over nav2_params.yaml: no ROS, no Nav2 start."""
import os

import yaml

PARAMS = os.path.join(os.path.dirname(__file__), '..', 'config', 'nav2_params.yaml')


# Release 1 Pi, 18 Dec 2026 (#254): longest goal acknowledgement in 720 planner requests.
SLOWEST_ACK_ON_THE_PI_MS = 42.5
# A goal still failed at this value while a full bag recording loaded the Pi (18 Dec 2026, 00:06).
FAILED_UNDER_BAG_RECORDING_MS = 100


def _bt_navigator():
    with open(PARAMS) as f:
        return yaml.safe_load(f)['bt_navigator']['ros__parameters']


def test_bt_navigator_waits_30_s_for_its_action_servers():
    bt = _bt_navigator()
    assert bt['wait_for_service_timeout'] >= 30000, 'milliseconds; 1000 aborted Nav2 on a loaded machine (#165)'


def test_goal_acknowledgement_wait_covers_the_delay_measured_on_the_pi():
    bt = _bt_navigator()
    timeout = bt['default_server_timeout']
    # The node listens for half a tree loop per tick, so an answer in the last half loop is not read.
    usable = timeout - bt['bt_loop_duration'] / 2
    assert usable >= 2 * SLOWEST_ACK_ON_THE_PI_MS, 'less than twice the slowest answer measured (#254)'
    assert timeout > FAILED_UNDER_BAG_RECORDING_MS, 'this value failed a goal on the loaded Pi (#254)'


def test_goal_acknowledgement_wait_stays_short():
    # The same value is the cancel wait when the tree halts a node; it blocks the tree for that long.
    assert _bt_navigator()['default_server_timeout'] <= 500
