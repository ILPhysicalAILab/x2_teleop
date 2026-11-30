"""aimdk_msgs builders (needs the aimdk_msgs build sourced; skipped otherwise)."""
import numpy as np
import pytest

aimdk = pytest.importorskip("aimdk_msgs.msg")

from x2_teleop.messages import build_command_msg, build_locomotion_msg  # noqa: E402


def test_upper_body_command_matches_vendor_contract():
    q = np.linspace(-0.5, 0.5, 14)
    msg = build_command_msg(aimdk.UpperBodyCommandArray, aimdk.MessageHeader, source="x2_teleop", seq=5, stamp_mode="zero",
                            now_ns=10**18, hand_sub_mode=2, arm_pos=q, hand_pos=list(range(20)))
    assert msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0 and msg.header.sequence == 5
    assert msg.source == "x2_teleop" and msg.hand_sub_mode == aimdk.UpperBodyCommandArray.HAND_DEXTEROUS_JOINT
    assert list(msg.head_pos) == [0.0, 0.0] and np.allclose(msg.arm_pos, q) and len(msg.hand_pos) == 20
    msg2 = build_command_msg(aimdk.UpperBodyCommandArray, aimdk.MessageHeader, source="s", seq=1, stamp_mode="now",
                             now_ns=1_500_000_000, hand_sub_mode=0, arm_pos=q, hand_pos=[1, 1])
    assert msg2.header.stamp.sec == 1 and msg2.header.stamp.nanosec == 500_000_000 and list(msg2.hand_pos) == []
    with pytest.raises(ValueError):
        build_command_msg(aimdk.UpperBodyCommandArray, aimdk.MessageHeader, source="s", seq=1, stamp_mode="zero", now_ns=0,
                          hand_sub_mode=2, arm_pos=q, hand_pos=[0.0] * 10)
    with pytest.raises(ValueError):
        build_command_msg(aimdk.UpperBodyCommandArray, aimdk.MessageHeader, source="s", seq=1, stamp_mode="zero", now_ns=0,
                          hand_sub_mode=0, arm_pos=q[:7], hand_pos=[])
    claw = build_command_msg(aimdk.UpperBodyCommandArray, aimdk.MessageHeader, source="s", seq=2, stamp_mode="zero", now_ns=0,
                             hand_sub_mode=1, arm_pos=q, hand_pos=[1.0, 0.25])          # OmniPicker: one opening per gripper
    assert claw.hand_sub_mode == aimdk.UpperBodyCommandArray.HAND_CLAW_OPEN_CLOSE and list(claw.hand_pos) == [1.0, 0.25]
    with pytest.raises(ValueError):
        build_command_msg(aimdk.UpperBodyCommandArray, aimdk.MessageHeader, source="s", seq=1, stamp_mode="zero", now_ns=0,
                          hand_sub_mode=1, arm_pos=q, hand_pos=[1.0])


def test_locomotion_velocity_builder():
    m = build_locomotion_msg(aimdk.McLocomotionVelocity, aimdk.MessageHeader, source="sdk_x2_teleop", now_ns=3_000_000_001,
                             forward=0.3, lateral=-0.1, angular=0.25)
    assert m.source == "sdk_x2_teleop" and m.header.stamp.sec == 3 and m.header.stamp.nanosec == 1
    assert (m.forward_velocity, m.lateral_velocity, m.angular_velocity) == (0.3, -0.1, 0.25)
