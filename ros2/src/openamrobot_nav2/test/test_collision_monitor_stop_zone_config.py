"""
Stop zone of the collision_monitor, checked against the sensor geometry (#35, #83).

Nikolai's measurement on main (platform-sw#83, #35): the only configured polygon
is `action_type: approach`, which slows the robot in proportion and never commands
zero, and its projected edge lies inside the LiDAR's blind zone. Gate A's A1
criterion needs a zone that commands zero and that a sensor can actually see.

This file holds the shipped nav2_params.yaml to those two properties. It is a
configuration check: it reads the shipped files and does not run collision_monitor.
The behavioural check (a real collision_monitor commanding zero for a scan point in
the zone, including the rotation/stopped sub-polygons) is a separate ROS test
(BotshareAI's 8 Nov comment on #113).

The numbers come from the repository, not from this file:
  - LiDAR mounting x: config/sensor_frames.yaml (lidar_link);
  - effective minimum range: max of the gpu_lidar <range><min> in
    urdf/gazebo_control.xacro and collision_monitor's own scan.min_range in
    config/nav2_params.yaml (D-16, #35) - whichever is larger is the actual limit
    on what the monitor can see, regardless of what the sensor itself reports;
  - robot footprint: the local costmap footprint in config/nav2_params.yaml.

Acceptance criteria this test encodes (accepted, D-16, #35; changing a constant
below changes what the test accepts):
  1. at least one polygon has action_type "stop";
  2. its geometry is fixed (explicit points), in base_link, and it is enabled;
  3. it applies at the configured maximum forward speed;
  4. a scan point just beyond the effective minimum range, on the centre line, lies
     inside it, so the sensor can see something inside the zone at all;
  5. the same point offset to either side by the footprint's half-width lies inside
     it, so the zone covers the width the robot sweeps;
  6. min_points is low enough that an obstacle of OBSTACLE_MIN_WIDTH_M produces at
     least that many scan returns, at EVERY one of those three probe positions, not
     only the centre line - a side probe is farther from the LiDAR than the centre
     probe at the same forward distance, so it sees fewer returns for the same
     obstacle (Mohamed's review on #113: centre-line min_points alone does not show
     the zone works across the width it claims to cover);
  7. collision_monitor's source_timeout is at most 0.5 s (D-16: a frozen scan for 1 s
     at 0.2 m/s is 20 cm unmonitored);
  8. FootprintStop.min_points is exactly the approved D-16 value, 2. Any other value
     fails, also one that is still below the old threshold of 6;
  9. the rotation and stopped shapes are the costmap footprint polygon as written,
     without Nav2's footprint_padding. The costmap pads that polygon (0.01 m by
     default, #223); collision_monitor does not pad its polygons.

This is a configuration check. It is not physical safety acceptance and says
nothing about stopping distance or the real sensor.
Simulation results and configuration checks are not safety evidence.
"""
import math
from pathlib import Path
import re

import pytest
import yaml

_NAV2_ROOT = Path(__file__).resolve().parents[1]
_PARAMS_PATH = _NAV2_ROOT / 'config' / 'nav2_params.yaml'
_DESCRIPTION_ROOT = _NAV2_ROOT.parent / 'openamrobot_description'
_SENSOR_FRAMES_PATH = _DESCRIPTION_ROOT / 'config' / 'sensor_frames.yaml'
_GAZEBO_CONTROL_PATH = _DESCRIPTION_ROOT / 'urdf' / 'gazebo_control.xacro'

pytestmark = pytest.mark.skipif(
    not (_SENSOR_FRAMES_PATH.is_file() and _GAZEBO_CONTROL_PATH.is_file()),
    reason='needs openamrobot_description in the same source tree [#83]')

# Offset beyond the minimum range for the probe point (scan resolution is 0.01 m).
PROBE_MARGIN_M = 0.02
# Smallest obstacle the zone must be able to see (accepted criterion, D-16).
OBSTACLE_MIN_WIDTH_M = 0.05
# Angular resolution of the simulated scan: 360 samples over 2*pi (gazebo_control.xacro).
SCAN_ANGULAR_RESOLUTION_RAD = math.radians(1.0)
# Approved value (D-16, Alex, 8 Nov 2026). Was 6 before D-16.
D16_MIN_POINTS = 2


def _load_yaml(path):
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)


def _lidar_x_in_base_link():
    frames = _load_yaml(_SENSOR_FRAMES_PATH)
    # The file nests sensors under a top-level key; find lidar_link wherever it is.
    stack = [frames]
    while stack:
        node = stack.pop()
        if isinstance(node, dict):
            if 'lidar_link' in node:
                return float(node['lidar_link']['xyz'][0])
            stack.extend(node.values())
    raise AssertionError('lidar_link not found in sensor_frames.yaml')


def _lidar_sensor_range_min():
    text = _GAZEBO_CONTROL_PATH.read_text(encoding='utf-8')
    start = text.index('name="lidar_sensor"')
    end = text.index('</lidar>', start)
    # The <min> can follow an explanatory XML comment rather than <range> directly
    # (#156/#83 changed the value and added one), so match <min> on its own - the
    # lidar_sensor block has exactly one.
    match = re.search(r'<min>\s*([0-9.]+)\s*</min>', text[start:end])
    assert match, 'no <range><min> found in the lidar_sensor block'
    return float(match.group(1))


def _effective_range_min(monitor):
    """
    Return the effective minimum range the monitor can see.

    The farther of the sensor's own minimum range and collision_monitor's scan
    source min_range (D-16, #35) - whichever is larger is what the monitor can
    actually see, no matter what the sensor itself is capable of.
    """
    return max(_lidar_sensor_range_min(), float(monitor['scan']['min_range']))


def _footprint_points(params):
    footprint = params['local_costmap']['local_costmap']['ros__parameters']['footprint']
    return yaml.safe_load(footprint)


def _contains(polygon, x, y):
    """Ray casting; points exactly on an edge count as outside, so margins matter."""
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            x_cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_cross:
                inside = not inside
    return inside


def _stop_zones(monitor):
    """
    Return (name, points, min_points, linear_range) for every stop zone.

    linear_range is (min, max) for velocity_polygon sub-polygons and None for a plain
    polygon, which applies at every speed.
    """
    zones = []
    for name in monitor.get('polygons', []):
        block = monitor.get(name, {})
        if block.get('action_type') != 'stop':
            continue
        if not block.get('enabled', True):
            continue
        min_points = int(block.get('min_points', 4))
        if block.get('type') == 'velocity_polygon':
            for sub in block.get('velocity_polygons', []):
                sub_block = block[sub]
                zones.append((
                    f'{name}.{sub}', yaml.safe_load(sub_block['points']), min_points,
                    (float(sub_block['linear_min']), float(sub_block['linear_max']))))
        elif 'points' in block:
            zones.append((name, yaml.safe_load(block['points']), min_points, None))
        else:
            zones.append((name, None, min_points, None))
    return zones


class TestStopZone:

    @classmethod
    def setup_class(cls):
        cls.params = _load_yaml(_PARAMS_PATH)
        cls.monitor = cls.params['collision_monitor']['ros__parameters']
        cls.lidar_x = _lidar_x_in_base_link()
        cls.range_min = _effective_range_min(cls.monitor)
        cls.footprint = _footprint_points(cls.params)
        cls.half_width = max(abs(p[1]) for p in cls.footprint)
        cls.max_forward_speed = float(
            cls.params['controller_server']['ros__parameters']['FollowPath']['max_vel_x'])
        cls.stop_zones = _stop_zones(cls.monitor)

    def _require_stop_zone(self):
        assert self.stop_zones, (
            'no enabled collision_monitor polygon has action_type "stop": only a '
            'slowdown ("approach") is configured, so nothing ever commands zero')

    def test_a_stop_zone_exists(self):
        self._require_stop_zone()

    def test_stop_zone_has_fixed_geometry_in_base_link(self):
        self._require_stop_zone()
        for name, points, _, _ in self.stop_zones:
            assert points is not None and len(points) >= 3, (
                f'stop zone {name} has no explicit points; a stop zone built from '
                f'the live footprint topic is the footprint itself, so it contains '
                f'nothing the robot has not already hit')
        assert self.monitor['base_frame_id'] == 'base_link'

    def test_stop_zone_applies_at_the_configured_forward_speed(self):
        self._require_stop_zone()
        applicable = [
            name for name, _, _, rng in self.stop_zones
            if rng is None or rng[0] <= self.max_forward_speed <= rng[1]]
        assert applicable, (
            f'no stop zone applies at the maximum forward speed '
            f'({self.max_forward_speed} m/s): {[z[0] for z in self.stop_zones]}')

    def test_every_forward_speed_selects_the_forward_zone(self):
        """A forward command above the forward range would fall into the shorter catch-all."""
        self._require_stop_zone()
        ranges = {name.split('.')[-1]: rng for name, _, _, rng in self.stop_zones if rng}
        assert 'forward' in ranges and 'stopped' in ranges, sorted(ranges)
        assert ranges['forward'][1] >= ranges['stopped'][1], (
            f"forward ends at {ranges['forward'][1]} m/s but the catch-all reaches "
            f"{ranges['stopped'][1]} m/s: a faster forward command gets the bare "
            f'footprint, not the forward zone')

    def _applicable_zones(self):
        self._require_stop_zone()
        return [
            (name, points, min_points) for name, points, min_points, rng in self.stop_zones
            if points and (rng is None or rng[0] <= self.max_forward_speed <= rng[1])]

    def test_a_scan_point_just_beyond_minimum_range_is_inside_the_zone(self):
        x = self.lidar_x + self.range_min + PROBE_MARGIN_M
        zones = self._applicable_zones()
        assert zones
        assert any(_contains(points, x, 0.0) for _, points, _ in zones), (
            f'no stop zone contains ({x:.3f}, 0.0) in base_link, the nearest centre-line '
            f'point the LiDAR can report (lidar x {self.lidar_x} m + minimum range '
            f'{self.range_min} m + {PROBE_MARGIN_M} m): the sensor can never see an '
            f'obstacle inside the zone')

    def test_the_zone_covers_the_width_the_robot_sweeps(self):
        x = self.lidar_x + self.range_min + PROBE_MARGIN_M
        zones = self._applicable_zones()
        assert zones
        for name, points, _ in zones:
            if _contains(points, x, 0.0):
                for y in (self.half_width, -self.half_width):
                    assert _contains(points, x, y), (
                        f'stop zone {name} does not contain ({x:.3f}, {y:+.3f}): it '
                        f'is narrower than the footprint half-width ({self.half_width} m)')
                return
        pytest.fail('no zone contains the centre-line probe point (see the test above)')

    def _worst_case_returns(self, range_from_lidar):
        """
        Return the fewest scan returns OBSTACLE_MIN_WIDTH_M can produce.

        Checked across the three probe positions the width test above requires
        inside the zone (centre line AND both sides): a side probe is FARTHER
        from the LiDAR than the centre probe at the same forward distance
        (hypot(range_from_lidar, y) > range_from_lidar for y != 0), so the same
        obstacle width produces fewer scan returns there.
        """
        def returns_at(y):
            distance = math.hypot(range_from_lidar, y)
            return math.floor(OBSTACLE_MIN_WIDTH_M / (distance * SCAN_ANGULAR_RESOLUTION_RAD))

        return min(returns_at(y) for y in (0.0, self.half_width, -self.half_width))

    def test_min_points_is_reachable_by_the_smallest_obstacle(self):
        x = self.lidar_x + self.range_min + PROBE_MARGIN_M
        range_from_lidar = self.range_min + PROBE_MARGIN_M
        zones = self._applicable_zones()
        assert zones
        for name, points, min_points in zones:
            if _contains(points, x, 0.0):
                # Check every probe position the width test above requires inside
                # the zone (centre line AND both sides), not only the centre - taking
                # only the centre-line distance could accept a zone that satisfies
                # min_points at the centre but not across the width it claims to
                # cover (Mohamed's review on platform-sw#113, P2).
                worst_returns = self._worst_case_returns(range_from_lidar)
                assert min_points <= worst_returns, (
                    f'stop zone {name} needs {min_points} scan returns, but a '
                    f'{OBSTACLE_MIN_WIDTH_M} m obstacle at the worst-case probe '
                    f'({x:.3f} m forward), {range_from_lidar:.3f} m from the LiDAR at '
                    f'the centre line, gives only about {worst_returns}: it would not '
                    f'trigger across the full width the zone claims to cover')
                return
        pytest.fail('no zone contains the centre-line probe point (see the test above)')

    def test_configured_min_points_is_the_approved_d16_value(self):
        # Exact match, so a change to 3, 4 or 5 cannot pass for being below the old 6.
        # Not a reachability claim: since #156/#204 a 0.05 m obstacle gives about 8
        # returns at the worst probe, so 6 would be reachable too. 2 is the decision.
        min_points = int(self.monitor['FootprintStop']['min_points'])
        assert min_points == D16_MIN_POINTS, (
            f'FootprintStop.min_points is {min_points}, D-16 approves '
            f'{D16_MIN_POINTS} (#113). Changing it needs a new decision')

    def test_rotation_and_stopped_shapes_are_the_unpadded_footprint(self):
        # The costmap pads this polygon by footprint_padding (0.01 m default, #223).
        # collision_monitor does not pad, so these zones are the bare footprint.
        block = self.monitor['FootprintStop']
        for sub in ('rotation', 'stopped'):
            points = yaml.safe_load(block[sub]['points'])
            assert points == self.footprint, (
                f'FootprintStop.{sub} is not the local costmap footprint polygon: '
                f'{points} != {self.footprint}')

    def test_source_timeout_is_half_a_second_or_less(self):
        # D-16, #35: a frozen scan for 1 s at the configured max forward speed
        # (0.2 m/s) is 20 cm travelled unmonitored - too long to accept.
        source_timeout = float(self.monitor['source_timeout'])
        assert source_timeout <= 0.5, (
            f'collision_monitor source_timeout is {source_timeout} s, above the '
            f'0.5 s accepted in D-16 (#35): a frozen scan source would go unnoticed '
            f'for too long at the configured maximum forward speed')
