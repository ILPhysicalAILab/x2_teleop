import numpy as np
import pytest

from x2_teleop.arm_ik import ARM_JOINT_NAMES, SIDES, ArmIK, ArmIKConfig
from x2_teleop.config import load_config, resolve_model_xml

try:
    XML = resolve_model_xml(load_config())
except FileNotFoundError:
    XML = None

pytestmark = pytest.mark.skipif(XML is None, reason="no X2 MJCF available")


@pytest.fixture(scope="module")
def ik():
    return ArmIK(XML, ArmIKConfig())


def test_reduced_model_matches_arm_pos_order(ik):
    assert [ik.model.joint(i).name for i in range(ik.model.njnt)] == ARM_JOINT_NAMES
    assert ik.model.nq == 14 and 0.35 < ik.reach < 0.5
    assert np.allclose(ik.shoulder_pos_torso["left"][1], -ik.shoulder_pos_torso["right"][1])


def _solve_to(ik, targets, steps=150, dt=0.02):
    for side, T in targets.items():
        ik.set_target_torso(side, T)
    for _ in range(steps):
        ik.step(dt)
    return ik.status()


def test_reaches_forward_targets_within_limits(ik):
    import mink
    ik.set_q(np.zeros(14))
    for s in SIDES:                                      # position-only reachability check
        ik.frame_tasks[s].set_orientation_cost(0.0)
    try:
        targets = {}
        for side in SIDES:
            sh = ik.shoulder_pos_torso[side]
            p = sh + np.array([0.25, 0.0, -0.15])        # forward, slightly below the shoulder
            targets[side] = mink.SE3.from_rotation_and_translation(mink.SO3.identity(), p)
        st = _solve_to(ik, targets)
        for side in SIDES:
            assert st.pos_err_m[side] < 0.02, st
            assert np.allclose(ik.wrist_pose_torso(side).translation(), targets[side].translation(), atol=0.02)
        q = ik.q
        assert np.all(q >= ik.lower - 1e-6) and np.all(q <= ik.upper + 1e-6)
    finally:
        for s in SIDES:
            ik.frame_tasks[s].set_orientation_cost(ik.cfg.orientation_cost)


def test_unreachable_target_saturates_without_limit_violation(ik):
    import mink
    ik.set_q(np.zeros(14))
    far = ik.shoulder_pos_torso["left"] + np.array([1.0, 0.3, 0.2])
    _solve_to(ik, {"left": mink.SE3.from_rotation_and_translation(mink.SO3.identity(), far)}, steps=100)
    q = ik.q
    assert np.all(q >= ik.lower - 1e-6) and np.all(q <= ik.upper + 1e-6)
    assert np.all(np.isfinite(q))


def test_hold_target_keeps_wrist_pose(ik):
    ik.set_q(np.zeros(14))
    ik.hold_targets()
    p0 = {s: ik.wrist_pose_torso(s).translation().copy() for s in SIDES}
    for _ in range(100):
        ik.step(0.02)
    # the posture prior may move the redundant DoF, but the frozen wrist targets must hold
    for s in SIDES:
        assert np.linalg.norm(ik.wrist_pose_torso(s).translation() - p0[s]) < 0.01
