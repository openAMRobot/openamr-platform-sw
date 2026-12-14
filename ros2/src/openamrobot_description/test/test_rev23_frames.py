# Copyright 2026 OpenAMRobot contributors
# SPDX-License-Identifier: MIT
"""Hardware rev23 in the base description (data pack issue 2, 14 Dec 2026).

- imu_link is 4.2 mm higher (bridge deck content) and lidar_link 0.7 mm higher (S3 on the bridge
  tongue), x, y and orientation unchanged (cad/frames_changed_rev22_to_rev23.json).
- xacro arg compute_variant: A (default) adds compute_j401_link only; B adds compute_thor_link,
  dcdc_ddr240_link and lower_panel_lwp01_link only; never both; any other value fails.
- Every expansion is one tree: one root (base_footprint), unique names, every joint's parent and
  child declared.
Values are design data from the CAD pack, not measurements.
"""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

PKG = Path(__file__).resolve().parents[1]
URDF = PKG / 'urdf' / 'robo_urdf.urdf.xacro'

VARIANT_A = {'compute_j401_link'}
VARIANT_B = {'compute_thor_link', 'dcdc_ddr240_link', 'lower_panel_lwp01_link'}

# Pack boxes (cad/frames_rev23_A.json, cad/frames_rev23_B.json), floor frame = base_footprint.
BOXES = {
    'compute_j401_link': ((0.1579, 0.1115, 0.1982), (0.2761, 0.2265, 0.2305)),
    'compute_thor_link': ((0.141, -0.1016, 0.057), (0.2534, 0.1416, 0.1139)),
    'dcdc_ddr240_link': ((0.1545, -0.1856, 0.057), (0.268, -0.1456, 0.1822)),
    'lower_panel_lwp01_link': ((0.137, -0.2, 0.054), (0.258, 0.216, 0.14)),
}
BASE_LINK_Z = 0.098
ORANGE = [1.0, 0.584, 0.0, 1.0]


def expand(**mappings):
    import xacro
    return ET.fromstring(xacro.process_file(str(URDF), mappings=mappings).toxml())


@pytest.fixture(scope='module')
def robots():
    return {'default': expand(), 'A': expand(compute_variant='A'), 'B': expand(compute_variant='B')}


def links(robot):
    return [link.get('name') for link in robot.findall('link')]


def joint_to(robot, child):
    found = [j for j in robot.findall('joint') if j.find('child').get('link') == child]
    assert len(found) == 1, child
    return found[0]


def xyz(joint):
    return [float(v) for v in joint.find('origin').get('xyz').split()]


@pytest.mark.parametrize('key', ['default', 'A', 'B'])
def test_one_tree_unique_names_and_declared_ends(robots, key):
    robot = robots[key]
    names = links(robot)
    joints = [j.get('name') for j in robot.findall('joint')]
    assert len(names) == len(set(names)), 'duplicate link names'
    assert len(joints) == len(set(joints)), 'duplicate joint names'
    children = []
    for joint in robot.findall('joint'):
        parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
        assert parent in names and child in names, joint.get('name')
        children.append(child)
    assert len(children) == len(set(children)), 'a link with two parents'
    assert [n for n in names if n not in children] == ['base_footprint']


@pytest.mark.parametrize('key', ['default', 'A'])
def test_variant_a_has_the_j401_carrier_only(robots, key):
    names = set(links(robots[key]))
    assert VARIANT_A <= names
    assert not VARIANT_B & names


def test_variant_b_has_thor_converter_and_lower_panel_only(robots):
    names = set(links(robots['B']))
    assert VARIANT_B <= names
    assert not VARIANT_A & names


def test_an_unknown_variant_fails_the_expansion():
    with pytest.raises(Exception, match='compute_variant'):
        expand(compute_variant='AB')


@pytest.mark.parametrize('key', ['A', 'B'])
def test_variant_links_are_the_pack_boxes_fixed_to_base_link(robots, key):
    robot = robots[key]
    for name in (VARIANT_A if key == 'A' else VARIANT_B):
        lo, hi = BOXES[name]
        joint = joint_to(robot, name)
        assert joint.get('type') == 'fixed'
        assert joint.find('parent').get('link') == 'base_link'
        centre = [(a + b) / 2 for a, b in zip(lo, hi)]
        centre[2] -= BASE_LINK_Z
        assert xyz(joint) == pytest.approx(centre, abs=1e-6), name
        link = robot.find("link[@name='%s']" % name)
        size = [b - a for a, b in zip(lo, hi)]
        for tag in ('visual', 'collision'):
            box = link.find('%s/geometry/box' % tag)
            assert [float(v) for v in box.get('size').split()] == pytest.approx(size, abs=1e-6), (name, tag)


def test_materials_follow_the_colour_scheme(robots):
    robot = robots['B']
    colours = {m.get('name'): m.find('color') for m in robot.findall('material') if m.find('color') is not None}
    panel = robot.find("link[@name='lower_panel_lwp01_link']/visual/material").get('name')
    assert [float(v) for v in colours[panel].get('rgba').split()] == pytest.approx(ORANGE)
    for name in ('compute_thor_link', 'dcdc_ddr240_link'):
        assert robot.find("link[@name='%s']/visual/material" % name).get('name') == 'equipment_dark'
    assert robots['A'].find("link[@name='compute_j401_link']/visual/material").get('name') == 'equipment_dark'


def test_no_variant_link_carries_a_hand_written_mass(robots):
    # One mass source (config/roadmap_mass_export.yaml): the Orin, J401 and DDR-240B-24 are on base_link there,
    # the Thor has no source and LWP-01 is not in the export yet.
    for key, names in (('A', VARIANT_A), ('B', VARIANT_B)):
        for name in names:
            assert robots[key].find("link[@name='%s']/inertial" % name) is None, name


@pytest.mark.parametrize('key', ['default', 'B'])
def test_imu_and_lidar_at_their_rev23_heights(robots, key):
    robot = robots[key]
    imu, lidar = joint_to(robot, 'imu_link'), joint_to(robot, 'lidar_link')
    assert xyz(imu) == pytest.approx([0.0544, 0.0, 0.1210 + 0.0042], abs=1e-9)
    assert xyz(lidar) == pytest.approx([0.330, 0.0, 0.124 + 0.0007], abs=1e-9)
    assert float(imu.find('origin').get('rpy').split()[2]) == pytest.approx(-math.pi / 2)
    assert float(lidar.find('origin').get('rpy').split()[2]) == pytest.approx(math.pi)
