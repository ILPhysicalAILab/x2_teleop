"""Clutch + relative-motion retargeting (needs the X2 MJCF for the IK model)."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation as R

from x2_teleop.arm_ik import ArmIK, ArmIKConfig
from x2_teleop.config import clutch_config, load_config, resolve_model_xml
from x2_teleop.upper_body_retarget import ClutchConfig, RetargetConfig, UpperBodyRetargeter
from x2_teleop.xr_source import MAX_TRACKERS, N_BODY_JOINTS, N_HAND_JOINTS, XRFrame

try:
    XML = resolve_model_xml(load_config())
except FileNotFoundError:
    XML = None

pytestmark = pytest.mark.skipif(XML is None, reason="no X2 MJCF available")
STAND = [0.4, 0.0, 0.0, -1.2, 0.0, 0.0, 0.0] * 2       # vendor STAND arm pose: wrists in front, elbows bent


def xr_pose(pos, yaw_deg=0.0):
    """XR pose7 (right-handed: x right, y up, z back) with a yaw about +y."""
    q = R.from_rotvec([0, np.deg2rad(yaw_deg), 0]).as_quat()
    return np.array([*pos, *q], dtype=float)


def frame(head, ctrl_l, ctrl_r, grip=(0.0, 0.0), trig=(0.0, 0.0), t_ns=1):
    nan = np.full((N_BODY_JOINTS, 7), np.nan)
    return XRFrame(wall_t=0.0, t_ns=t_ns, head=head, ctrl_l=ctrl_l, ctrl_r=ctrl_r,
                   trig=np.array(trig, float), grip=np.array(grip, float), axis_l=np.zeros(2), axis_r=np.zeros(2),
                   buttons=np.zeros(8, bool), hand_active=np.zeros(2, int),
                   hand_l=np.zeros((N_HAND_JOINTS, 7)), hand_r=np.zeros((N_HAND_JOINTS, 7)),
                   body_available=False, body=nan, body_t_ns=0, tracker_count=0,
                   trackers=np.full((MAX_TRACKERS, 7), np.nan), tracker_t_ns=0, tracker_sn=[])


HEAD = xr_pose([0, 1.6, 0])
CL0, CR0 = xr_pose([-0.2, 1.2, -0.3]), xr_pose([0.2, 1.2, -0.3])


@pytest.fixture
def rt():
    ik = ArmIK(XML, ArmIKConfig(orientation_cost=0.1))
    r = UpperBodyRetargeter(ik, RetargetConfig(), ClutchConfig(source="grip", scale=1.0))
    ik.set_q(STAND)
    ik.hold_targets()
    return r


def settle(rt, f, n=200):
    out = None
    for _ in range(n):
        out = rt.update(f, 0.02)
    return out


def test_config_validation():
    with pytest.raises(ValueError):
        ClutchConfig(source="none")
    with pytest.raises(ValueError):
        ClutchConfig(press_at=0.3, release_at=0.5)
    with pytest.raises(ValueError):
        ClutchConfig(scale=0.0)
    cfg = load_config()
    c = clutch_config(cfg)
    assert c.source == "grip" and cfg["hand"]["source"] == "trigger"       # default: arm = side grip, hand = index trigger
    bad = dict(cfg)
    bad["clutch"] = {**cfg["clutch"], "source": "trigger"}
    with pytest.raises(ValueError):
        clutch_config(bad)                                                  # same analog as the hand → rejected


def test_released_clutch_holds_wrist_while_hand_moves(rt):
    out = settle(rt, frame(HEAD, CL0, CR0), 50)
    assert out.clutch == {"left": False, "right": False} and out.valid == {"left": True, "right": True}
    p0 = {s: rt.ik.wrist_pose_torso(s).translation().copy() for s in ("left", "right")}
    settle(rt, frame(HEAD, xr_pose([-0.2, 1.4, -0.6]), xr_pose([0.4, 1.0, -0.1])), 100)   # hands move 30 cm
    for s in ("left", "right"):
        assert np.linalg.norm(rt.ik.wrist_pose_torso(s).translation() - p0[s]) < 0.01


def test_relative_motion_from_current_wrist(rt):
    rt.update(frame(HEAD, CL0, CR0), 0.02)
    p0 = rt.ik.wrist_pose_torso("right").translation().copy()
    out = rt.update(frame(HEAD, CL0, CR0, grip=(0.0, 1.0)), 0.02)      # press: latches, target = current wrist
    assert out.clutch == {"left": False, "right": True}
    assert np.linalg.norm(rt.ik.wrist_pose_torso("right").translation() - p0) < 1e-3
    d_xr = np.array([0.0, 0.05, -0.10])                                # 10 cm forward (XR −z), 5 cm up (XR +y)
    out = settle(rt, frame(HEAD, CL0, xr_pose(CR0[:3] + d_xr), grip=(0.0, 1.0)))
    p1 = rt.ik.wrist_pose_torso("right").translation()
    assert np.allclose(p1 - p0, [0.10, 0.0, 0.05], atol=0.015), p1 - p0
    assert out.pos_err_m["right"] < 0.01 and out.clutch["left"] is False


def test_regrasp_continues_without_jump(rt):
    rt.update(frame(HEAD, CL0, CR0), 0.02)
    rt.update(frame(HEAD, CL0, CR0, grip=(0.0, 1.0)), 0.02)
    settle(rt, frame(HEAD, CL0, xr_pose(CR0[:3] + [0.0, 0.0, -0.10]), grip=(0.0, 1.0)))
    p_rel = rt.ik.wrist_pose_torso("right").translation().copy()
    settle(rt, frame(HEAD, CL0, CR0, grip=(0.0, 0.2)), 50)             # release, hand back to the start: robot stays
    assert np.linalg.norm(rt.ik.wrist_pose_torso("right").translation() - p_rel) < 0.005
    out = settle(rt, frame(HEAD, CL0, CR0, grip=(0.0, 1.0)), 50)       # press again: no jump
    assert out.clutch["right"] is True
    assert np.linalg.norm(rt.ik.wrist_pose_torso("right").translation() - p_rel) < 0.005
    settle(rt, frame(HEAD, CL0, xr_pose(CR0[:3] + [0.0, 0.0, -0.05]), grip=(0.0, 1.0)))
    assert np.isclose((rt.ik.wrist_pose_torso("right").translation() - p_rel)[0], 0.05, atol=0.015)


def test_far_displacement_is_clamped_to_reach(rt):
    rt.update(frame(HEAD, CL0, CR0), 0.02)
    rt.update(frame(HEAD, CL0, CR0, grip=(0.0, 1.0)), 0.02)            # press here, then move 60 cm forward
    out = settle(rt, frame(HEAD, CL0, xr_pose(CR0[:3] + [0.0, 0.0, -0.60]), grip=(0.0, 1.0)), 100)
    assert out.clamped["right"]
    import mink
    sh = rt.ik.shoulder_pos_torso["right"]
    tgt = rt.ik.frame_tasks["right"].transform_target_to_world.translation()
    sh_w = (rt.ik.T_world_torso @ mink.SE3.from_rotation_and_translation(mink.SO3.identity(), sh)).translation()
    assert np.linalg.norm(tgt - sh_w) <= rt.cfg.workspace_radius_ratio * rt.ik.reach + 1e-6


def test_hysteresis_and_scale(rt):
    rt.clutch.scale = 0.5
    rt.update(frame(HEAD, CL0, CR0), 0.02)
    assert rt.clutch_states(frame(HEAD, CL0, CR0, grip=(0.5, 0.5)))["left"] is False     # between thresholds: stays released
    assert rt.clutch_states(frame(HEAD, CL0, CR0, grip=(0.7, 0.0)))["left"] is True
    assert rt.clutch_states(frame(HEAD, CL0, CR0, grip=(0.5, 0.0)))["left"] is True      # still held
    assert rt.clutch_states(frame(HEAD, CL0, CR0, grip=(0.3, 0.0)))["left"] is False
    p0 = rt.ik.wrist_pose_torso("left").translation().copy()
    rt.update(frame(HEAD, CL0, CR0, grip=(1.0, 0.0)), 0.02)
    settle(rt, frame(HEAD, xr_pose(CL0[:3] + [0.0, 0.0, -0.20]), CR0, grip=(1.0, 0.0)))
    assert np.isclose((rt.ik.wrist_pose_torso("left").translation() - p0)[0], 0.10, atol=0.015)   # 20 cm × 0.5


def test_relative_rotation_turns_wrist(rt):
    rt.update(frame(HEAD, CL0, CR0), 0.02)
    R0 = rt.ik.wrist_pose_torso("right").rotation().as_matrix().copy()
    rt.update(frame(HEAD, CL0, CR0, grip=(0.0, 1.0)), 0.02)
    q = R.from_rotvec([0, 0, -np.deg2rad(40)]).as_quat()               # roll 40° about the pointing axis (XR −z)
    out = settle(rt, frame(HEAD, CL0, np.array([*CR0[:3], *q]), grip=(0.0, 1.0)), 300)
    R1 = rt.ik.wrist_pose_torso("right").rotation().as_matrix()
    ang = np.degrees(np.arccos(np.clip((np.trace(R0.T @ R1) - 1) / 2, -1, 1)))
    assert 25.0 < ang < 55.0, ang
    assert np.degrees(out.rot_err_rad["right"]) < 10.0


def test_heading_calibration_aligns_hand_motion_with_robot_axes(rt):
    # Operator body faces XR −x (yaw +90°); hands side by side fix the heading from the controller pair
    rot = R.from_rotvec([0, np.deg2rad(90), 0])
    head = xr_pose([0, 1.6, 0], 30.0)                                  # head turned elsewhere: must not matter
    cl, cr = xr_pose(rot.apply([-0.16, 1.36, -0.40])), xr_pose(rot.apply([0.16, 1.36, -0.40]))
    f0 = frame(head, cl, cr)
    assert rt.calibrate(f0, use_controllers=True) and rt.yaw_source == "controllers"
    assert np.isclose(np.degrees(rt.yaw0), 90.0, atol=1e-6)
    rt.update(f0, 0.02)
    p0 = rt.ik.wrist_pose_torso("right").translation().copy()
    rt.update(frame(head, cl, cr, grip=(0.0, 1.0)), 0.02)
    fwd = rot.apply([0.0, 0.0, -0.10])                                 # 10 cm forward in the operator's own frame
    settle(rt, frame(head, cl, xr_pose(cr[:3] + fwd), grip=(0.0, 1.0)))
    d = rt.ik.wrist_pose_torso("right").translation() - p0
    assert np.allclose(d, [0.10, 0.0, 0.0], atol=0.015), d           # robot +x, not sideways


def test_operator_step_does_not_move_robot_with_head_origin(rt):
    rt.clutch.origin = "head"
    rt.update(frame(HEAD, CL0, CR0), 0.02)
    p0 = rt.ik.wrist_pose_torso("right").translation().copy()
    rt.update(frame(HEAD, CL0, CR0, grip=(0.0, 1.0)), 0.02)
    shift = np.array([0.3, 0.0, -0.2])                                 # operator walks with the hand held still relative to the body
    settle(rt, frame(xr_pose(HEAD[:3] + shift), xr_pose(CL0[:3] + shift), xr_pose(CR0[:3] + shift), grip=(0.0, 1.0)), 100)
    assert np.linalg.norm(rt.ik.wrist_pose_torso("right").translation() - p0) < 0.01


def test_untracked_controller_holds(rt):
    rt.update(frame(HEAD, CL0, CR0, grip=(1.0, 1.0)), 0.02)
    p0 = rt.ik.wrist_pose_torso("left").translation().copy()
    out = settle(rt, frame(HEAD, np.zeros(7), xr_pose(CR0[:3] + [0.0, 0.0, -0.1]), grip=(1.0, 1.0)), 100)
    assert out.valid == {"left": False, "right": True}
    assert np.linalg.norm(rt.ik.wrist_pose_torso("left").translation() - p0) < 0.01       # dropped controller: wrist frozen
    assert (rt.ik.wrist_pose_torso("right").translation() - rt.ik.shoulder_pos_torso["right"])[0] > 0.05
