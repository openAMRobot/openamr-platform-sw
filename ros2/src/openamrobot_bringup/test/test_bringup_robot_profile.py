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

"""robot_profile selects a Nav2 parameter overlay; the default changes nothing (#237)."""

import importlib.util
import os

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import perform_substitutions
import pytest
import yaml

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LAUNCH_FILE = os.path.join(PACKAGE, 'launch', 'bringup.launch.py')
NAV2_CONFIG = os.path.join(os.path.dirname(PACKAGE), 'openamrobot_nav2', 'config')
# Parameters the shipped lab profile is allowed to change. Empty until #237 decides values.
LAB_OVERRIDES = set()

BASE = {
    'map_server': {'ros__parameters': {}},
    'amcl': {'ros__parameters': {}},
    'controller_server': {'ros__parameters': {'FollowPath': {'acc_lim_theta': 3.0, 'x': 1}}},
}


def _module(tmp_path, base=None, overlay=None):
    spec = importlib.util.spec_from_file_location('bringup_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    config = tmp_path / 'openamrobot_nav2' / 'config'
    (config / 'profiles').mkdir(parents=True)
    (config / 'nav2_params.yaml').write_text(yaml.safe_dump(base or BASE))
    (config / 'profiles' / 'lab.yaml').write_text(yaml.safe_dump(overlay or {}))
    maps = tmp_path / 'openamrobot_nav2' / 'maps'
    maps.mkdir()
    (maps / 'my_map.yaml').write_text('')
    (tmp_path / 'openamrobot_bringup').mkdir()
    module.get_package_share_directory = lambda pkg: str(tmp_path / pkg)
    return module


def _params(module, tmp_path, profile):
    path = module._params_with_map(str(tmp_path / 'openamrobot_nav2'), 'm.yaml', True, profile)
    with open(path) as f:
        return yaml.safe_load(f)


def _leaves(tree, path=()):
    for key, value in (tree or {}).items():
        if isinstance(value, dict):
            yield from _leaves(value, path + (key,))
        else:
            yield '.'.join(path + (key,))


def test_the_default_profile_leaves_the_parameters_as_they_are(tmp_path):
    overlay = {'controller_server': {'ros__parameters': {'FollowPath': {'acc_lim_theta': 0.5}}}}
    params = _params(_module(tmp_path, overlay=overlay), tmp_path, '2.0')
    assert params['controller_server'] == BASE['controller_server']


def test_the_lab_profile_changes_only_what_its_overlay_lists(tmp_path):
    overlay = {'controller_server': {'ros__parameters': {'FollowPath': {'acc_lim_theta': 0.5}}}}
    params = _params(_module(tmp_path, overlay=overlay), tmp_path, 'lab')
    assert params['controller_server']['ros__parameters']['FollowPath'] == {
        'acc_lim_theta': 0.5, 'x': 1}


def test_an_overlay_key_the_base_does_not_have_is_refused(tmp_path):
    overlay = {'controller_server': {'ros__parameters': {'FollowPath': {'acc_lim_thta': 0.5}}}}
    with pytest.raises(RuntimeError, match='acc_lim_thta'):
        _params(_module(tmp_path, overlay=overlay), tmp_path, 'lab')


def test_an_unknown_profile_is_refused(tmp_path):
    with pytest.raises(RuntimeError, match='unknown robot_profile'):
        _params(_module(tmp_path), tmp_path, 'other')


def test_navigation_gets_the_same_parameter_file_as_localization(tmp_path):
    module = _module(tmp_path)
    context = LaunchContext()
    context.launch_configurations.update({
        'sim': 'true', 'use_rviz': 'false', 'gui': 'false', 'use_camera': 'true',
        'use_docking': 'false', 'map': '', 'robot_profile': 'lab'})
    files = {}
    for action in module.launch_setup(context):
        if not isinstance(action, IncludeLaunchDescription):
            continue
        source = action.launch_description_source
        name = os.path.basename(perform_substitutions(
            LaunchContext(), source._LaunchDescriptionSource__location))
        args = dict(action.launch_arguments)
        if 'params_file' in args:
            files[name] = args['params_file']
    assert files['navigation_launch.py'] == files['localization_launch.py']


def test_the_argument_offers_the_two_profiles_and_defaults_to_2_0(tmp_path):
    module = _module(tmp_path)
    declared = [a for a in module.generate_launch_description().entities
                if isinstance(a, DeclareLaunchArgument) and a.name == 'robot_profile']
    assert len(declared) == 1
    assert declared[0].choices == ['2.0', 'lab']
    assert perform_substitutions(LaunchContext(), declared[0].default_value) == '2.0'


def test_the_shipped_lab_profile_sets_only_agreed_parameters():
    with open(os.path.join(NAV2_CONFIG, 'profiles', 'lab.yaml')) as f:
        overlay = yaml.safe_load(f)
    assert set(_leaves(overlay)) == LAB_OVERRIDES


def test_the_shipped_lab_profile_applies_to_the_shipped_parameters(tmp_path):
    with open(os.path.join(NAV2_CONFIG, 'nav2_params.yaml')) as f:
        base = yaml.safe_load(f)
    with open(os.path.join(NAV2_CONFIG, 'profiles', 'lab.yaml')) as f:
        overlay = yaml.safe_load(f)
    _module(tmp_path)._apply_overlay(base, overlay)
