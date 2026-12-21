# Copyright (c) 2026 OpenAMRobot (Botshare LTD)
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""Tests for the real-robot navigation_status_profile_real.yaml config (#250)."""
import os

import pytest
import yaml


CONFIG_DIR = os.path.normpath(
    os.path.join(os.path.dirname(__file__), '..', 'config'))
REAL_PROFILE_PATH = os.path.join(
    CONFIG_DIR, 'navigation_status_profile_real.yaml')
REQUIRED_SENSOR_KEYS = (
    'id', 'kind', 'topic', 'frame_id', 'required', 'nominal_period_s')


def _load_real_profile():
    with open(REAL_PROFILE_PATH, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_real_profile_watches_real_imu_topic():
    """Real-robot profile monitors /imu/data at 50 Hz instead of sim /imu."""
    profile = _load_real_profile()
    assert isinstance(profile, dict)
    assert profile['profile_id'] == 'real'
    assert profile['thresholds_id'] == 'real-v1'
    sensors = {}
    for sensor in profile['sensors']:
        for key in REQUIRED_SENSOR_KEYS:
            assert key in sensor
        sensors[sensor['id']] = sensor
    assert 'imu' in sensors
    assert sensors['imu']['topic'] == '/imu/data'
    assert sensors['imu']['nominal_period_s'] == 0.02


def test_real_profile_passes_validate_profile():
    """Real-robot profile passes status_rules.validate_profile when msgs exist."""
    pytest.importorskip('openamr_nav_msgs')
    from openamrobot_nav2.status_rules import validate_profile

    profile = _load_real_profile()
    assert validate_profile(profile) == []
