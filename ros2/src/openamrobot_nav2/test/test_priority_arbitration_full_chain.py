"""
Full-chain priority-ordering test for the three live (non-lock) twist_mux
inputs, through the REAL mux (rc.2 ENG-06, "one arbitration point").

Every existing real-mux test in this package proves something narrower than
"the priority order in config/twist_mux.yaml is what actually comes out of
the mux":

  - test_twist_mux_startup_and_restart.py covers the lock (priority 255)
    across startup order, restart, and sim-clock cold start - never two
    live-duty inputs contending against each other.
  - test_docking_full_chain_through_real_mux.py proves cmd_vel_dock reaches
    cmd_vel_gated when nothing else is publishing, and is zeroed by the
    lock - it never publishes alongside cmd_vel_nav or cmd_vel_joy, so it
    cannot tell "docking wins because of priority" apart from "docking wins
    because it was the only input".

Nothing anywhere in this package has ever put navigation (cmd_vel_nav,
priority 10), docking (cmd_vel_dock, priority 20) and manual (cmd_vel_joy,
priority 100) on the wire AT THE SAME TIME and checked that the REAL
twist_mux binary actually honours the declared priority order between them,
unlocked, start to finish through cmd_vel_gated. That is exactly what this
file closes, using three distinct, easily-told-apart linear.x values so a
wrong winner cannot be mistaken for a right one.

Needs a full ROS 2 Jazzy workspace with the real twist_mux package installed
and ros2 on PATH - skipped everywhere else, same convention as the rest of
this test package (test_docking_full_chain_through_real_mux.py's own
subprocess-managed real-mux infrastructure, mirrored here rather than
reinventing it). Run for real with:

    colcon build --packages-select openamrobot_nav2
    source install/setup.bash
    python3 -m pytest -v -s \
        src/openamrobot_nav2/test/test_priority_arbitration_full_chain.py
"""
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import unittest

import pytest
import yaml

rclpy = pytest.importorskip('rclpy')  # tracking: ENG-06


def _twist_mux_available():
    if shutil.which('ros2') is None:
        return False
    try:
        result = subprocess.run(
            ['ros2', 'pkg', 'prefix', 'twist_mux'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=10.0)
    except (OSError, subprocess.TimeoutExpired):
        return False
    return result.returncode == 0


pytestmark = pytest.mark.skipif(
    not _twist_mux_available(),
    reason='needs the real ros2 CLI AND the twist_mux package installed [ENG-06]')

from geometry_msgs.msg import Twist  # noqa: E402,I100
from openamrobot_nav2.safety_stop_gate_node import SafetyStopGateNode  # noqa: E402

_SHIPPED_PARAMS_PATH = Path(__file__).resolve().parents[1] / 'config' / 'twist_mux.yaml'

# Distinct enough that no two could be confused for each other, and each
# within that input's own real-world envelope (nav/manual bounded by
# nav2_params.yaml's max_vel_x=0.20; docking matches dock_trigger's own
# drive_speed order, same value test_docking_full_chain_through_real_mux.py
# uses).
_NAV_X = 0.15
_DOCK_X = 0.10
_MANUAL_X = 0.18


def _twist(x):
    t = Twist()
    t.linear.x = x
    return t


def _start_mux(params_path):
    # Own process group: see test_docking_full_chain_through_real_mux.py for
    # why (a bare SIGINT to `ros2 run` alone leaves the real twist_mux child
    # running after the test).
    return subprocess.Popen(
        ['ros2', 'run', 'twist_mux', 'twist_mux',
         '--ros-args', '--params-file', str(params_path),
         '-r', 'cmd_vel_out:=cmd_vel_mux'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)


def _stop_mux(proc):
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=3.0)
        except (subprocess.TimeoutExpired, ProcessLookupError):
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait(timeout=3.0)


def _load_shipped_topics():
    with open(_SHIPPED_PARAMS_PATH, encoding='utf-8') as f:
        params = yaml.safe_load(f)
    return params['twist_mux']['ros__parameters']['topics']


class PriorityArbitrationLiveTestCase(unittest.TestCase):
    """Real mux + real gate, probing cmd_vel_nav/cmd_vel_dock/cmd_vel_joy ->
    cmd_vel_mux -> cmd_vel_gated, unlocked."""

    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[])
        # Tie this file to the shipped priority order, the same way
        # test_docking_full_chain_through_real_mux.py ties itself to the
        # shipped docking topic/priority - a revert of any of these three
        # values should fail loudly HERE, not pass silently against a
        # hand-copied config.
        topics = _load_shipped_topics()
        assert topics['navigation']['topic'] == 'cmd_vel_nav'
        assert topics['navigation']['priority'] == 10
        assert topics['docking']['topic'] == 'cmd_vel_dock'
        assert topics['docking']['priority'] == 20
        assert topics['manual']['topic'] == 'cmd_vel_joy'
        assert topics['manual']['priority'] == 100

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.gate = SafetyStopGateNode()
        self.gate.release_lock()  # every test here is the unlocked case
        self.probe = rclpy.create_node('priority_arbitration_full_chain_probe')
        self._nav_pub = self.probe.create_publisher(Twist, 'cmd_vel_nav', 10)
        self._dock_pub = self.probe.create_publisher(Twist, 'cmd_vel_dock', 10)
        self._joy_pub = self.probe.create_publisher(Twist, 'cmd_vel_joy', 10)
        self._gated_out = []
        self.probe.create_subscription(
            Twist, 'cmd_vel_gated', self._gated_out.append, 10)
        self._mux_proc = None

    def tearDown(self):
        if self._mux_proc is not None:
            _stop_mux(self._mux_proc)
        self.gate.destroy_node()
        self.probe.destroy_node()

    def _publish_for(self, seconds, pubs_and_twists):
        """pubs_and_twists: {publisher: Twist} published together, every
        tick, for `seconds`, while spinning both real nodes."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for pub, twist in pubs_and_twists.items():
                pub.publish(twist)
            rclpy.spin_once(self.gate, timeout_sec=0.01)
            rclpy.spin_once(self.probe, timeout_sec=0.01)

    def _assert_mux_alive_and_discoverable(self):
        self.assertIsNotNone(self._mux_proc, 'no mux process was ever started')
        self.assertIsNone(
            self._mux_proc.poll(),
            f'the mux process exited early (code {self._mux_proc.poll()}) - '
            f'a dead process trivially forwards nothing, which must not be '
            f'confused with a live mux correctly selecting one input')
        deadline = time.monotonic() + 3.0
        names = []
        while time.monotonic() < deadline:
            names = self.probe.get_node_names()
            if 'twist_mux' in names:
                break
            rclpy.spin_once(self.probe, timeout_sec=0.05)
        self.assertIn(
            'twist_mux', names,
            f'the twist_mux node never became discoverable (saw {names})')

    def _start_mux_and_settle(self, pubs_and_twists, settle_s=1.0):
        """Start the real mux, confirm it is up, then publish every input in
        `pubs_and_twists` for `settle_s` BEFORE the real measurement window
        starts - this is a discovery-grace race, the same class of issue
        this package's own real-mux tests have hit before (startup-order
        races in test_twist_mux_startup_and_restart.py): a publisher
        matching the mux's subscription a beat later than another's lets an
        early, lower-priority value through for one tick, purely as a
        discovery-timing artifact, before the higher-priority publisher is
        even connected yet - not a real arbitration failure. Settling here
        and then clearing `_gated_out` keeps that startup transient out of
        the actual measurement."""
        self._mux_proc = _start_mux(_SHIPPED_PARAMS_PATH)
        self._assert_mux_alive_and_discoverable()
        self._publish_for(settle_s, pubs_and_twists)
        self._gated_out.clear()

    def _distinct_nonzero_values_seen(self):
        return {round(m.linear.x, 6) for m in self._gated_out if m != Twist()}


class TestManualWinsOverDockingAndNavigation(PriorityArbitrationLiveTestCase):
    """The actual ENG-06 ask: with all three live-duty inputs contending at
    once, the highest-priority one (manual, 100) must be the only one that
    ever reaches cmd_vel_gated - never navigation (10) or docking (20), and
    never a value that could only have come from either of them."""

    def test_manual_is_the_only_value_forwarded_with_all_three_active(self):
        inputs = {
            self._nav_pub: _twist(_NAV_X),
            self._dock_pub: _twist(_DOCK_X),
            self._joy_pub: _twist(_MANUAL_X),
        }
        self._start_mux_and_settle(inputs)
        self._publish_for(2.0, inputs)
        self._assert_mux_alive_and_discoverable()
        seen = self._distinct_nonzero_values_seen()
        self.assertEqual(
            seen, {_MANUAL_X},
            f'cmd_vel_gated carried {seen} while navigation, docking and '
            f'manual were all commanding simultaneously - expected only the '
            f'manual value ({_MANUAL_X}, priority 100); navigation (10) or '
            f'docking (20) leaking through means the real mux is not '
            f"honouring config/twist_mux.yaml's declared priority order")


class TestDockingWinsOverNavigationWhenManualAbsent(PriorityArbitrationLiveTestCase):
    """One level down: with manual absent, docking (20) must win over
    navigation (10) - proves the ordering is a real priority chain, not
    just "whichever of the three happens to be manual always wins"."""

    def test_docking_is_the_only_value_forwarded_with_manual_absent(self):
        inputs = {
            self._nav_pub: _twist(_NAV_X),
            self._dock_pub: _twist(_DOCK_X),
        }
        self._start_mux_and_settle(inputs)
        self._publish_for(2.0, inputs)
        self._assert_mux_alive_and_discoverable()
        seen = self._distinct_nonzero_values_seen()
        self.assertEqual(
            seen, {_DOCK_X},
            f'cmd_vel_gated carried {seen} with only navigation and docking '
            f'active - expected only the docking value ({_DOCK_X}, priority '
            f'20); navigation (10) leaking through means docking is not '
            f'actually outranking it')


class TestNavigationForwardedWhenSoleActiveInput(PriorityArbitrationLiveTestCase):
    """Positive control: navigation alone must still reach cmd_vel_gated
    unchanged. Without this, a mux that (incorrectly) masked navigation
    outright would make the two tests above pass for the wrong reason -
    "navigation never shows up" is not evidence of priority order if
    navigation never gets through under any circumstance."""

    def test_navigation_is_forwarded_when_nothing_else_is_active(self):
        inputs = {self._nav_pub: _twist(_NAV_X)}
        self._start_mux_and_settle(inputs)
        self._publish_for(2.0, inputs)
        self._assert_mux_alive_and_discoverable()
        seen = self._distinct_nonzero_values_seen()
        self.assertEqual(
            seen, {_NAV_X},
            f'cmd_vel_gated carried {seen} with only navigation active - '
            f'expected only the navigation value ({_NAV_X}); navigation is '
            f'not reaching cmd_vel_gated at all when it is the sole input')
