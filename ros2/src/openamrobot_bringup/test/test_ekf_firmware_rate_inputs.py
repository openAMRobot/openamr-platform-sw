# SPDX-License-Identifier: MIT
"""
The EKF runs on inputs at the firmware rate (PB-NAV-06).

Starts robot_localization's ekf_node with config/ekf.yaml and replays wheel odometry and the IMU
at 50 Hz, the rate the Release 1 Teensy publishes (measured on the bench, 18 Dec 2026). No robot,
no simulator. Runs on its own ROS domain, on this machine only, so a robot on the same network
never receives the replayed odometry.
"""
import math
import os
import signal
import subprocess
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster

EKF_YAML = os.path.join(os.path.dirname(__file__), '..', 'config', 'ekf.yaml')
FIRMWARE_HZ = 50.0
VX, WZ = 0.20, 0.30          # commissioning speed limit and a moderate turn
DRIVE_S, TOTAL_S = 4.3, 6.5  # the stop falls between two messages
TEST_DOMAIN_ID = '87'         # not the robot's domain (0)


class Replay:
    """Publish odometry and IMU at fixed rates and record what the EKF publishes."""

    def __init__(self, odom_hz, imu_hz):
        self.ekf = subprocess.Popen(
            ['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args',
             '--params-file', EKF_YAML, '-r', '__node:=ekf_filter_node'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        self.node = rclpy.create_node('ekf_rate_replay')
        self.static = StaticTransformBroadcaster(self.node)
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'base_link', 'imu_link'
        t.transform.rotation.w = 1.0
        self.static.sendTransform(t)
        self.odom_pub = self.node.create_publisher(Odometry, '/odom/unfiltered', 10)
        self.imu_pub = self.node.create_publisher(Imu, '/imu/data_raw', 10)
        self.out, self.tf = [], 0
        self.node.create_subscription(Odometry, '/odometry/filtered', self._on_out, 50)
        self.node.create_subscription(TFMessage, '/tf', self._on_tf, 50)
        self.start = None
        if odom_hz:
            self.node.create_timer(1.0 / odom_hz, self._odom)
        if imu_hz:
            self.node.create_timer(1.0 / imu_hz, self._imu)

    def _moving(self):
        return time.monotonic() - self.start < DRIVE_S

    def _odom(self):
        m = Odometry()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id, m.child_frame_id = 'odom', 'base_link'
        if self._moving():
            m.twist.twist.linear.x, m.twist.twist.angular.z = VX, WZ
        m.twist.covariance[0], m.twist.covariance[35] = 1e-3, 1e-2
        self.odom_pub.publish(m)

    def _imu(self):
        m = Imu()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = 'imu_link'
        m.angular_velocity.z = WZ if self._moving() else 0.0
        m.angular_velocity_covariance[8] = 1e-3
        m.orientation_covariance[0] = -1.0   # no orientation, as the firmware sends it
        self.imu_pub.publish(m)

    def _on_out(self, m):
        twist = m.twist.twist
        self.out.append((time.monotonic() - self.start, twist.linear.x, twist.angular.z))

    def _on_tf(self, m):
        self.tf += sum(1 for t in m.transforms
                       if t.header.frame_id == 'odom' and t.child_frame_id == 'base_link')

    def run(self):
        self.start = time.monotonic()
        while time.monotonic() - self.start < TOTAL_S:
            rclpy.spin_once(self.node, timeout_sec=0.01)
        return self

    def close(self):
        try:
            os.killpg(self.ekf.pid, signal.SIGINT)
            self.ekf.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            os.killpg(self.ekf.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass  # the ekf_node had already ended
        self.node.destroy_node()


@pytest.fixture(scope='module')
def firmware_rate_run():
    # Before rclpy.init() and before the ekf_node starts: both read these.
    os.environ['ROS_DOMAIN_ID'] = TEST_DOMAIN_ID
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init()
    replay = Replay(FIRMWARE_HZ, FIRMWARE_HZ)
    try:
        yield replay.run()
    finally:
        replay.close()
        rclpy.shutdown()


def _driving(run):
    return [o for o in run.out if 2.0 < o[0] < DRIVE_S - 0.2]


def test_the_ekf_publishes_at_its_configured_rate(firmware_rate_run):
    late = _driving(firmware_rate_run)
    assert late, 'the EKF published nothing on /odometry/filtered'
    rate = (len(late) - 1) / (late[-1][0] - late[0][0])
    assert rate >= 27.0, f'{rate:.1f} Hz, ekf.yaml asks for 30'
    assert firmware_rate_run.tf > 0, 'no odom -> base_link transform'


def test_the_ekf_follows_the_wheel_speed_and_the_yaw_rate(firmware_rate_run):
    late = _driving(firmware_rate_run)
    assert all(math.isclose(o[1], VX, abs_tol=0.02) for o in late), \
        'linear speed is off by more than 0.02 m/s'
    assert all(math.isclose(o[2], WZ, abs_tol=0.03) for o in late), \
        'yaw rate is off by more than 0.03 rad/s'


def test_the_ekf_reports_a_stop_within_200_ms(firmware_rate_run):
    # The inputs go to zero and keep coming. Inputs that end are the sensor_timeout case,
    # which this test does not cover.
    stopped = [o[0] - DRIVE_S for o in firmware_rate_run.out
               if o[0] > DRIVE_S and abs(o[1]) < 0.02 and abs(o[2]) < 0.03]
    assert stopped, 'the EKF never reported the stop'
    assert stopped[0] <= 0.2, f'the stop showed {stopped[0]:.2f} s late, the limit is 0.2 s'
