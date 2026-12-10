# Copyright 2026 OpenAMRobot contributors
# SPDX-License-Identifier: MIT
"""
Which base speed limits apply for a given arm status (Proposed, interfaces #49).

Pure rules, no ROS. The base runs at the STOWED limits only while a fresh, in-order
ArmStatus shows both arms valid, at rest, without fault, STOWED and not holding. In every
other case the lower CARRY limits apply: no status yet, a stale one, a new session, an arm
in CARRY, a held item, or anything unknown.

This selects a speed limit. It does not stop the base: blocking on an arm that is neither
STOWED nor CARRY is the stop gate's job, not this module's.

A software limit. Not a safety function and not evidence for one.
"""
from dataclasses import dataclass

# ArmState.pose values of the proposed contract.
POSE_UNKNOWN = 0
POSE_STOWED = 1
POSE_CARRY = 2
POSE_OTHER = 3

STOWED = 'stowed'
CARRY = 'carry'


@dataclass(frozen=True)
class Arm:
    """One arm, as ArmState reports it."""

    pose: int = POSE_UNKNOWN
    valid: bool = False
    motion_active: bool = False
    fault: bool = False
    holding: bool = False


@dataclass(frozen=True)
class Status:
    """One ArmStatus message. stamp_s is header.stamp, the time of the joint data."""

    stamp_s: float
    session_id: int
    sequence: int
    left: Arm
    right: Arm


def _arm_allows_stowed_limits(arm):
    return (arm.valid and not arm.fault and not arm.motion_active
            and not arm.holding and arm.pose == POSE_STOWED)


class ProfileSelector:
    """Keeps the last accepted status and says which limits apply now."""

    def __init__(self, freshness_timeout_s):
        if not freshness_timeout_s > 0.0:
            raise ValueError('freshness_timeout_s must be positive')
        self._timeout_s = float(freshness_timeout_s)
        self._status = None
        self.dropped = 0          # out-of-order or repeated messages
        self.sequence_gaps = 0    # accepted, but messages were missing before them
        self.sessions = 0

    def accept(self, status):
        """Take a received status. Returns False when it is dropped as out of order."""
        last = self._status
        if last is not None and status.session_id == last.session_id:
            if status.sequence <= last.sequence:
                self.dropped += 1
                return False
            if status.sequence > last.sequence + 1:
                self.sequence_gaps += 1
        else:
            self.sessions += 1
        self._status = status
        return True

    def profile(self, now_s):
        """Return (profile, reason) for the time now_s, in the clock of header.stamp."""
        status = self._status
        if status is None:
            return CARRY, 'no arm status received'
        age = now_s - status.stamp_s
        if age > self._timeout_s:
            return CARRY, 'arm status is %.2f s old' % age
        if age < -self._timeout_s:
            return CARRY, 'arm status is stamped %.2f s ahead of the clock' % -age
        for name, arm in (('left', status.left), ('right', status.right)):
            if not _arm_allows_stowed_limits(arm):
                return CARRY, '%s arm is not stowed, at rest and empty' % name
        return STOWED, 'both arms stowed'
