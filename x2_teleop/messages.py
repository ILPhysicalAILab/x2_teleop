"""aimdk_msgs builders (no rclpy; unit-tested with the message classes passed in).

The field layout is the vendor contract (AimDK 1.1.x):

* ``UpperBodyCommandArray`` on ``/mc/upper_body_command`` (mode ``UPPERBODY_REMOTE_SPLIT``):
  ``header``, ``source``, ``hand_sub_mode``, ``head_pos[2]``, ``arm_pos[14]`` (left 7 + right 7, rad),
  ``hand_pos[]`` (``hand_sub_mode`` 2: 20 rad OmniHand joints, left 10 + right 10; ``hand_sub_mode`` 1:
  OmniPicker opening per hand, left then right, 1.0 open … 0.0 closed).  ``header.stamp`` must be within
  200 ms of the MC's receive time or the command is dropped; stamp 0 makes the MC use its own clock.
* ``McLocomotionVelocity`` on ``/aima/mc/locomotion/velocity``: ``source`` must be a registered input
  source (``SetMcInputSource``), velocities in m/s, m/s, rad/s (forward +, left +, CCW +).  The MC
  zeroes the command 200 ms after the last message and returns to stable standing 2 s later.
"""
from __future__ import annotations

HAND_SUB_MODE_OMNIHAND_JOINTS = 2       # UpperBodyCommandArray.HAND_DEXTEROUS_JOINT
HAND_SUB_MODE_CLAW = 1                  # UpperBodyCommandArray.HAND_CLAW_OPEN_CLOSE (OmniPicker)
HAND_POS_LEN = {HAND_SUB_MODE_OMNIHAND_JOINTS: 20, HAND_SUB_MODE_CLAW: 2}


def _stamp(header, now_ns: int):
    header.stamp.sec = int(now_ns // 1_000_000_000)
    header.stamp.nanosec = int(now_ns % 1_000_000_000)


def build_command_msg(msg_cls, header_cls, *, source: str, seq: int, stamp_mode: str, now_ns: int,
                      hand_sub_mode: int, arm_pos, hand_pos):
    """Fill an UpperBodyCommandArray.  ``hand_pos`` must match ``hand_sub_mode`` (2 → 20 rad, 1 → [left, right] opening)."""
    msg = msg_cls()
    msg.header = header_cls()
    if stamp_mode == "now":
        _stamp(msg.header, now_ns)
    else:                                   # 'zero': MC substitutes its receive time (no clock-skew drops)
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
    msg.header.frame_id = "mc_upper_body"
    msg.header.sequence = int(seq) & 0xFFFFFFFF
    msg.source = source
    msg.hand_sub_mode = int(hand_sub_mode)
    msg.head_pos = [0.0, 0.0]               # ignored in UPPERBODY_REMOTE_SPLIT; the head is never driven
    arm = [float(v) for v in arm_pos]
    if len(arm) != 14:
        raise ValueError(f"arm_pos must have 14 values, got {len(arm)}")
    msg.arm_pos = arm
    hp = [float(v) for v in hand_pos] if int(hand_sub_mode) else []
    want = HAND_POS_LEN.get(int(hand_sub_mode))
    if want is not None and len(hp) != want:
        raise ValueError(f"hand_sub_mode {int(hand_sub_mode)} needs {want} hand_pos values, got {len(hp)}")
    msg.hand_pos = hp
    return msg


def build_locomotion_msg(msg_cls, header_cls, *, source: str, now_ns: int, forward: float, lateral: float, angular: float):
    """Fill an McLocomotionVelocity (m/s, m/s, rad/s; forward +, left +, counter-clockwise +)."""
    msg = msg_cls()
    msg.header = header_cls()
    _stamp(msg.header, now_ns)
    msg.header.frame_id = "mc_locomotion"
    msg.source = source
    msg.forward_velocity = float(forward)
    msg.lateral_velocity = float(lateral)
    msg.angular_velocity = float(angular)
    return msg
