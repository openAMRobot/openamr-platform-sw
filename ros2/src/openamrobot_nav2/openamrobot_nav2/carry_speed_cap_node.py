#!/usr/bin/env python3
# Copyright 2026 OpenAMRobot contributors
# SPDX-License-Identifier: MIT
"""
Base speed limits that follow the arm status (Proposed, interfaces #49).

Sets the velocity smoother's max_velocity and min_velocity at run time: the STOWED values
while both arms are stowed and empty, the lower CARRY values otherwise. Every command
source passes the smoother (twist_mux, stop gate, smoother, collision monitor), so the limit
covers Nav2, docking and manual driving alike.

It also publishes nav2_msgs/SpeedLimit so the Nav2 controller plans at the limited speed.
The smoother clips linear and angular speed separately; without this the base would turn
tighter than the planned path. The smoother stays the hard limit.

The limit is read back from the smoother every period and set again when it differs, so a
restarted smoother does not keep its start-up values while the arms carry.

No limit value lives in this file. All four vectors are required parameters, and the node
does not start without them. The CARRY values need an approved SAFETY-PROPOSAL.

Not started by any launch file yet: ArmStatus is still a proposed contract.
A software limit. Not a safety function and not evidence for one.
"""
from nav2_msgs.msg import SpeedLimit
from openamrobot_nav2 import arm_speed_profile as rules
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

_VECTORS = ('stowed_max_velocity', 'stowed_min_velocity',
            'carry_max_velocity', 'carry_min_velocity')


def to_status(msg):
    """Convert an ArmStatus message into the plain record the rules use."""
    def arm(a):
        return rules.Arm(pose=int(a.pose), valid=bool(a.valid),
                         motion_active=bool(a.motion_active), fault=bool(a.fault),
                         holding=bool(a.holding))
    stamp = msg.header.stamp
    return rules.Status(stamp_s=stamp.sec + stamp.nanosec * 1e-9,
                        session_id=int(msg.session_id), sequence=int(msg.sequence),
                        left=arm(msg.left), right=arm(msg.right))


def check_limits(limits):
    """Raise ValueError unless the four vectors are usable and CARRY is inside STOWED."""
    for name in _VECTORS:
        if len(limits[name]) != 3:
            raise ValueError('%s needs three values: x, y, theta' % name)
    for profile in ('stowed', 'carry'):
        low, high = limits[profile + '_min_velocity'], limits[profile + '_max_velocity']
        if any(lo > hi for lo, hi in zip(low, high)):
            raise ValueError('%s_min_velocity is above %s_max_velocity' % (profile, profile))
    if any(c > s for c, s in zip(limits['carry_max_velocity'], limits['stowed_max_velocity'])):
        raise ValueError('carry_max_velocity is above stowed_max_velocity')
    if any(c < s for c, s in zip(limits['carry_min_velocity'], limits['stowed_min_velocity'])):
        raise ValueError('carry_min_velocity is below stowed_min_velocity')
    if not limits['carry_max_velocity'][0] > 0.0:
        raise ValueError('carry_max_velocity x must be positive: 0.0 means "no limit" to Nav2')


class CarrySpeedCap(Node):
    """Keeps the smoother and the Nav2 controller at the limits the arm status allows."""

    def __init__(self, arm_status_type=None, **kwargs):
        super().__init__('carry_speed_cap', **kwargs)
        self.declare_parameter('smoother_node', 'velocity_smoother')
        self.declare_parameter('arm_status_topic', '/manipulation/arm_status')
        self.declare_parameter('speed_limit_topic', 'speed_limit')
        self.declare_parameter('freshness_timeout_s', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('period_s', 0.2)
        for name in _VECTORS:
            self.declare_parameter(name, rclpy.Parameter.Type.DOUBLE_ARRAY)
        # A required parameter that is not set raises here: no built-in limit to fall back on.
        self.limits = {name: [float(v) for v in self.get_parameter(name).value]
                       for name in _VECTORS}
        check_limits(self.limits)
        self.selector = rules.ProfileSelector(self.get_parameter('freshness_timeout_s').value)

        smoother = self.get_parameter('smoother_node').value
        self._set = self.create_client(SetParametersAtomically,
                                       smoother + '/set_parameters_atomically')
        self._get = self.create_client(GetParameters, smoother + '/get_parameters')
        self._limit_pub = self.create_publisher(
            SpeedLimit, self.get_parameter('speed_limit_topic').value, 1)
        if arm_status_type is not None:
            # Contract QoS: reliable, keep last 1, volatile.
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(
                arm_status_type, self.get_parameter('arm_status_topic').value,
                lambda msg: self.selector.accept(to_status(msg)), qos)

        self.profile = None       # what the rules ask for now
        self.reason = ''
        self.confirmed = None     # profile the smoother was last read back at
        self.sets_sent = 0
        self._busy = False
        self.create_timer(self.get_parameter('period_s').value, self._step)

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _step(self):
        profile, reason = self.selector.profile(self._now_s())
        if profile != self.profile:
            self.get_logger().info('speed limits: %s (%s)' % (profile, reason))
        self.profile, self.reason = profile, reason
        self._publish_limit(profile)
        if self._busy:
            return
        if not self._get.service_is_ready() or not self._set.service_is_ready():
            self.confirmed = None
            return
        self._busy = True
        request = GetParameters.Request(names=['max_velocity', 'min_velocity'])
        self._get.call_async(request).add_done_callback(self._on_read)

    def _publish_limit(self, profile):
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        # 0.0 is Nav2's "no limit": the controller is back on its own configured maximum.
        msg.speed_limit = self.limits['carry_max_velocity'][0] if profile == rules.CARRY else 0.0
        self._limit_pub.publish(msg)

    def _wanted(self):
        return (self.limits[self.profile + '_max_velocity'],
                self.limits[self.profile + '_min_velocity'])

    def _on_read(self, future):
        try:
            values = [list(v.double_array_value) for v in future.result().values]
        except Exception as error:  # noqa: B902 - a failed call is retried next period
            self.get_logger().warn('reading the smoother limits failed: %s' % error)
            self.confirmed, self._busy = None, False
            return
        wanted_max, wanted_min = self._wanted()
        if len(values) == 2 and _same(values[0], wanted_max) and _same(values[1], wanted_min):
            self.confirmed, self._busy = self.profile, False
            return
        self.confirmed = None
        request = SetParametersAtomically.Request(parameters=[
            _vector('max_velocity', wanted_max), _vector('min_velocity', wanted_min)])
        self.sets_sent += 1
        self._set.call_async(request).add_done_callback(self._on_set)

    def _on_set(self, future):
        try:
            result = future.result().result
            if not result.successful:
                self.get_logger().error('the smoother refused the limits: %s' % result.reason)
        except Exception as error:  # noqa: B902 - a failed call is retried next period
            self.get_logger().warn('setting the smoother limits failed: %s' % error)
        self._busy = False   # the next period reads back and confirms, or sets again


def _same(a, b):
    return len(a) == len(b) and all(abs(x - y) < 1e-9 for x, y in zip(a, b))


def _vector(name, values):
    return Parameter(name=name, value=ParameterValue(
        type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=list(values)))


def main(args=None):
    rclpy.init(args=args)
    # Imported here so the rules and this module load without the proposed interface package.
    from openamrobot_manipulation_interfaces.msg import ArmStatus
    node = CarrySpeedCap(arm_status_type=ArmStatus)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
