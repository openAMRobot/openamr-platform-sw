# Copyright 2026 OpenAMRobot contributors
# SPDX-License-Identifier: MIT
"""
The carry speed cap against the real nav2_velocity_smoother (Proposed, interfaces #49).

Runs the real smoother with the shipped nav2_params.yaml and the CarrySpeedCap node in this
process. Arm statuses are handed to the node's rule object directly: the ArmStatus message
package is still a proposal and is not built here.

The CARRY values below are test inputs taken from the proposal. They are not approved
limits and are not shipped in any configuration.

Measured on the smoother's output topic. No simulator, no robot. Not safety evidence.
"""
import time
import unittest

import pytest

rclpy = pytest.importorskip('rclpy')  # tracking: #35

from geometry_msgs.msg import Twist  # noqa: E402,I100
from nav2_msgs.msg import SpeedLimit  # noqa: E402
from openamrobot_nav2 import arm_speed_profile as rules  # noqa: E402
from openamrobot_nav2.carry_speed_cap_node import CarrySpeedCap, check_limits  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
import test_velocity_smoother_publisher_loss_distance as bench  # noqa: E402

pytestmark = bench.pytestmark

CARRY_MAX = [0.10, 0.0, 0.25]
CARRY_MIN = [0.0, 0.0, -0.25]
FRESHNESS_S = 0.5
EPS = 1e-3
STOWED_ARM = rules.Arm(pose=rules.POSE_STOWED, valid=True)
CARRY_ARM = rules.Arm(pose=rules.POSE_CARRY, valid=True, holding=True)


def test_limits_are_checked_before_the_node_runs():
    good = {'stowed_max_velocity': [0.20, 0.0, 0.5], 'stowed_min_velocity': [0.0, 0.0, -0.5],
            'carry_max_velocity': CARRY_MAX, 'carry_min_velocity': CARRY_MIN}
    check_limits(good)
    for name, bad in (('carry_max_velocity', [0.30, 0.0, 0.25]),     # above STOWED
                      ('carry_min_velocity', [0.0, 0.0, -0.6]),      # below STOWED
                      ('carry_max_velocity', [0.0, 0.0, 0.25]),      # 0.0 is "no limit"
                      ('carry_max_velocity', [0.10, 0.25])):         # not x, y, theta
        with pytest.raises(ValueError):
            check_limits({**good, name: bad})


class TestCarrySpeedCap(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[])
        cls.shipped = bench._load_shipped_smoother_params()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.proc = bench._start_smoother(bench._SHIPPED_PARAMS_PATH)
        self.cap = CarrySpeedCap(parameter_overrides=[
            Parameter('smoother_node', value='/' + bench._NODE_NAME),
            Parameter('freshness_timeout_s', value=FRESHNESS_S),
            Parameter('stowed_max_velocity', value=list(self.shipped['max_velocity'])),
            Parameter('stowed_min_velocity', value=list(self.shipped['min_velocity'])),
            Parameter('carry_max_velocity', value=CARRY_MAX),
            Parameter('carry_min_velocity', value=CARRY_MIN)])
        self.probe = rclpy.create_node('carry_cap_probe')
        self.cmd_pub = self.probe.create_publisher(Twist, bench._IN_TOPIC, 10)
        self.out, self.limits = [], []
        self.probe.create_subscription(
            Twist, bench._OUT_TOPIC, lambda m: self.out.append((m.linear.x, m.angular.z)), 10)
        self.probe.create_subscription(
            SpeedLimit, 'speed_limit', lambda m: self.limits.append(m), 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.cap)
        self.executor.add_node(self.probe)
        self.arms = None          # None: no status is sent at all
        self.sequence = 0
        self.command = (0.0, 0.0)
        self._activate()

    def tearDown(self):
        bench._stop_smoother(self.proc)
        self.executor.shutdown()
        self.cap.destroy_node()
        self.probe.destroy_node()

    def _activate(self):
        bench._lifecycle_transition('configure', proc=self.proc)
        bench._lifecycle_transition('activate', proc=self.proc)

    def _run(self, seconds, until=None):
        """Spin, sending the current command and arm status at 20 Hz."""
        end = time.monotonic() + seconds
        next_send = 0.0
        while time.monotonic() < end:
            if time.monotonic() >= next_send:
                next_send = time.monotonic() + 0.05
                msg = Twist()
                msg.linear.x, msg.angular.z = self.command
                self.cmd_pub.publish(msg)
                if self.arms is not None:
                    self.sequence += 1
                    self.cap.selector.accept(rules.Status(
                        stamp_s=self.cap.get_clock().now().nanoseconds * 1e-9, session_id=1,
                        sequence=self.sequence, left=self.arms[0], right=self.arms[1]))
            self.executor.spin_once(timeout_sec=0.01)
            if until is not None and until():
                return True
        return until is None

    def _steady_output(self):
        """Largest linear and angular magnitude over one second of settled output."""
        self._run(1.5)
        self.out.clear()
        self._run(1.0)
        self.assertTrue(self.out, 'the smoother produced no output')
        return max(x for x, _ in self.out), max(abs(z) for _, z in self.out)

    def _confirmed(self, profile, timeout_s=15.0):
        self.assertTrue(self._run(timeout_s, until=lambda: self.cap.confirmed == profile),
                        'limits never read back as %s: %s\n%s' % (
                            profile, self.cap.reason, bench._smoother_diagnostics(self.proc)))

    def test_limits_follow_the_arm_status_in_both_directions(self):
        stowed_x, stowed_z = self.shipped['max_velocity'][0], self.shipped['max_velocity'][2]
        self.command = (stowed_x, stowed_z)

        # No arm status at all: the lower limits, before anything is known.
        self._confirmed(rules.CARRY)
        linear, angular = self._steady_output()
        self.assertLessEqual(linear, CARRY_MAX[0] + EPS)
        self.assertLessEqual(angular, CARRY_MAX[2] + EPS)
        self.assertGreater(linear, CARRY_MAX[0] - 0.01)
        self.assertEqual(self.limits[-1].speed_limit, CARRY_MAX[0])
        self.assertFalse(self.limits[-1].percentage)

        # Both arms stowed and fresh: the shipped limits are back.
        self.arms = (STOWED_ARM, STOWED_ARM)
        self._confirmed(rules.STOWED)
        linear, angular = self._steady_output()
        self.assertAlmostEqual(linear, stowed_x, delta=0.01)
        self.assertAlmostEqual(angular, stowed_z, delta=0.02)
        self.assertEqual(self.limits[-1].speed_limit, 0.0)     # Nav2: no limit

        # One arm carries: capped again, and in the other turning direction too.
        self.arms = (STOWED_ARM, CARRY_ARM)
        self.command = (stowed_x, -stowed_z)
        self._confirmed(rules.CARRY)
        linear, angular = self._steady_output()
        self.assertLessEqual(linear, CARRY_MAX[0] + EPS)
        self.assertLessEqual(angular, CARRY_MAX[2] + EPS)

        # The status stops arriving while stowed: back to the lower limits on its own.
        self.arms = (STOWED_ARM, STOWED_ARM)
        self._confirmed(rules.STOWED)
        self.arms = None
        self._confirmed(rules.CARRY, timeout_s=FRESHNESS_S + 5.0)

    def test_a_restarted_smoother_gets_the_cap_again(self):
        self.arms = (CARRY_ARM, STOWED_ARM)
        self.command = (self.shipped['max_velocity'][0], self.shipped['max_velocity'][2])
        self._confirmed(rules.CARRY)
        sets_before = self.cap.sets_sent

        bench._stop_smoother(self.proc)
        self.proc = bench._start_smoother(bench._SHIPPED_PARAMS_PATH)   # start-up limits again
        self._activate()
        self.cap.confirmed = None
        self._confirmed(rules.CARRY)
        self.assertGreater(self.cap.sets_sent, sets_before)
        linear, angular = self._steady_output()
        self.assertLessEqual(linear, CARRY_MAX[0] + EPS)
        self.assertLessEqual(angular, CARRY_MAX[2] + EPS)
