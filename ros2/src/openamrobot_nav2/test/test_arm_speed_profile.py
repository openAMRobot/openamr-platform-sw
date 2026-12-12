# Copyright 2026 OpenAMRobot contributors
# SPDX-License-Identifier: MIT
"""Which speed limits apply for which arm status (Proposed, interfaces #49). No ROS needed."""
from openamrobot_nav2 import arm_speed_profile as rules
import pytest

TIMEOUT = 0.5
STOWED_ARM = rules.Arm(pose=rules.POSE_STOWED, valid=True)


def status(left=STOWED_ARM, right=STOWED_ARM, stamp=10.0, session=7, sequence=1):
    return rules.Status(stamp_s=stamp, session_id=session, sequence=sequence,
                        left=left, right=right)


def selector(*accepted):
    s = rules.ProfileSelector(TIMEOUT)
    for item in accepted:
        s.accept(item)
    return s


def test_without_any_status_the_carry_limits_apply():
    profile, reason = selector().profile(10.0)
    assert profile == rules.CARRY and 'no arm status' in reason


def test_both_arms_stowed_and_fresh_gives_the_stowed_limits():
    assert selector(status()).profile(10.2)[0] == rules.STOWED


@pytest.mark.parametrize('arm', [
    rules.Arm(pose=rules.POSE_CARRY, valid=True),
    rules.Arm(pose=rules.POSE_OTHER, valid=True),
    rules.Arm(pose=rules.POSE_UNKNOWN, valid=True),
    rules.Arm(pose=rules.POSE_STOWED, valid=False),
    rules.Arm(pose=rules.POSE_STOWED, valid=True, holding=True),
    rules.Arm(pose=rules.POSE_STOWED, valid=True, fault=True),
    rules.Arm(pose=rules.POSE_STOWED, valid=True, motion_active=True),
    rules.Arm(),                                    # a default, zero-filled arm
])
@pytest.mark.parametrize('side', ['left', 'right'])
def test_one_arm_not_stowed_at_rest_and_empty_gives_the_carry_limits(arm, side):
    profile, reason = selector(status(**{side: arm})).profile(10.1)
    assert profile == rules.CARRY and side in reason


def test_a_stale_status_falls_back_to_the_carry_limits():
    s = selector(status(stamp=10.0))
    assert s.profile(10.0 + TIMEOUT)[0] == rules.STOWED
    profile, reason = s.profile(10.0 + TIMEOUT + 0.01)
    assert profile == rules.CARRY and 'old' in reason


def test_a_status_stamped_ahead_of_the_clock_is_not_trusted():
    profile, reason = selector(status(stamp=12.0)).profile(10.0)
    assert profile == rules.CARRY and 'ahead' in reason


def test_a_repeated_or_older_sequence_is_dropped():
    s = selector(status(sequence=5))
    carry = status(left=rules.Arm(pose=rules.POSE_CARRY, valid=True), sequence=5)
    assert s.accept(carry) is False and s.accept(status(sequence=4)) is False
    assert s.dropped == 2 and s.profile(10.1)[0] == rules.STOWED


def test_a_gap_in_the_sequence_is_accepted_and_counted():
    s = selector(status(sequence=1))
    assert s.accept(status(sequence=4, stamp=10.3)) is True
    assert s.sequence_gaps == 1 and s.profile(10.4)[0] == rules.STOWED


def test_a_new_session_replaces_what_was_held():
    s = selector(status(session=7, sequence=40))
    new = status(session=8, sequence=0, left=rules.Arm(pose=rules.POSE_CARRY, valid=True))
    assert s.accept(new) is True and s.sessions == 2
    assert s.profile(10.1)[0] == rules.CARRY


def test_the_timeout_must_be_positive():
    with pytest.raises(ValueError):
        rules.ProfileSelector(0.0)
