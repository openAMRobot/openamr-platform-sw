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

"""The workspace raises the CycloneDDS participant limit for every sourced shell (#230)."""

import json
import os
import subprocess
import xml.etree.ElementTree as ET

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(PACKAGE, 'config', 'cyclonedds.xml')
HOOK = os.path.join(PACKAGE, 'hooks', 'cyclonedds_uri.sh')
INSTALLED_CONFIG = 'share/openamrobot_bringup/config/cyclonedds.xml'
INSTALLED_HOOK = 'share/openamrobot_bringup/hook/cyclonedds_uri.sh'
# CycloneDDS default: index 0 to 31, so 32 participants on one host.
CYCLONEDDS_DEFAULT_MAX_INDEX = 31


def _uri_after_hook(preset=None):
    env = {'PATH': os.environ['PATH'], 'COLCON_CURRENT_PREFIX': '/ws/install/openamrobot_bringup'}
    if preset is not None:
        env['CYCLONEDDS_URI'] = preset
    out = subprocess.run(
        ['sh', '-c', f'. "{HOOK}"; printf %s "$CYCLONEDDS_URI"'],
        env=env, capture_output=True, text=True, check=True)
    return out.stdout


def test_the_config_raises_the_limit_for_every_domain():
    domain = ET.parse(CONFIG).getroot().find('Domain')
    assert domain.get('Id') == 'any'
    limit = int(domain.find('Discovery/MaxAutoParticipantIndex').text)
    assert limit > CYCLONEDDS_DEFAULT_MAX_INDEX


def test_the_hook_points_an_empty_variable_at_the_installed_config():
    assert _uri_after_hook() == 'file:///ws/install/openamrobot_bringup/' + INSTALLED_CONFIG


def test_the_hook_leaves_a_site_setting_alone():
    assert _uri_after_hook(preset='file:///etc/site.xml') == 'file:///etc/site.xml'


def test_colcon_sources_the_hook():
    with open(os.path.join(PACKAGE, 'colcon.pkg')) as f:
        assert INSTALLED_HOOK in json.load(f)['hooks']


def test_setup_installs_the_config_and_the_hook():
    with open(os.path.join(PACKAGE, 'setup.py')) as f:
        setup_py = f.read()
    assert "['config/cyclonedds.xml']" in setup_py
    assert "['hooks/cyclonedds_uri.sh']" in setup_py
