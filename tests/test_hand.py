import numpy as np
import pytest

from x2_teleop.hand import (HAND_SUB_MODE, HAND_SUB_MODE_PICKER, OMNIHAND_GRASP_CLOSED_RIGHT, OMNIHAND_GRASP_OPEN_RIGHT,
                            OMNIHAND_JOINT_ORDER, OMNIHAND_LIMITS, OMNIHAND_MIRROR, HandConfig, HandController, clamp_omnihand,
                            mirror_omnihand, omnihand_joint_names)


def test_binary_hysteresis_and_slew():
    h = HandController(HandConfig(mode="binary", close_at=0.6, open_at=0.4, slew_per_s=4.0))
    g = h.update(0.5, 0.0, 0.1)                 # between thresholds from open → stays open
    assert g == {"left": 0.0, "right": 0.0}
    g = h.update(0.7, 0.0, 0.1)                 # above close_at → closing, slewed 0.4 per 0.1 s
    assert np.isclose(g["left"], 0.4) and g["right"] == 0.0
    for _ in range(5):
        g = h.update(0.7, 0.0, 0.1)
    assert g["left"] == 1.0
    g = h.update(0.5, 0.0, 0.1)                 # between thresholds while closed → stays closed
    assert g["left"] == 1.0
    for _ in range(3):
        g = h.update(0.3, 1.0, 0.1)             # below open_at → opening; right closing
    assert g["left"] < 0.01 and g["right"] == 1.0


def test_analog_mode_and_source_selection():
    h = HandController(HandConfig(mode="analog", slew_per_s=100.0))
    g = h.update(0.25, 0.75, 0.1)
    assert np.isclose(g["left"], 0.25) and np.isclose(g["right"], 0.75)

    class F:
        trig = np.array([0.1, 0.2]); grip = np.array([0.8, 0.9])
    assert HandController(HandConfig(source="trigger")).analog(F()) == (0.1, 0.2)
    assert HandController(HandConfig(source="grip")).analog(F()) == (0.8, 0.9)
    with pytest.raises(ValueError):
        HandConfig(source="axis")
    with pytest.raises(ValueError):
        HandConfig(close_at=0.3, open_at=0.5)


def test_sdk_limits_and_mirror():
    lo_r, hi_r = OMNIHAND_LIMITS["right"]
    lo_l, hi_l = OMNIHAND_LIMITS["left"]
    assert np.isclose(lo_r[1], -1.64) and np.isclose(hi_l[1], 1.64) and np.isclose(hi_r[4], 1.48) and np.isclose(hi_l[4], 1.48)
    assert np.all(lo_r <= hi_r) and np.all(lo_l <= hi_l)
    assert list(OMNIHAND_MIRROR) == [-1, -1, -1, -1, 1, 1, -1, 1, -1, 1]
    assert mirror_omnihand([0.28, -1.57, 0.86, -0.21, 1.57, 1.57, 0.10, 1.57, 0.17, 1.57])[:4] == [-0.28, 1.57, -0.86, 0.21]
    assert omnihand_joint_names("left")[0] == "L_thumb_roll_joint" and omnihand_joint_names("right")[-1] == "R_pinky_pip_joint"
    assert len(OMNIHAND_JOINT_ORDER) == 10
    with pytest.raises(ValueError):
        clamp_omnihand("left", [0.0] * 9)


def test_urs_payload_is_vendor_grasp_inside_limits():
    h = HandController(HandConfig(mode="analog", slew_per_s=100.0))
    assert h.hand_sub_mode == 0 and h.urs_hand_pos() == []       # type 'auto' not resolved yet → nothing on the wire
    assert h.resolve(1, 1) == "omnihand"
    h.update(0.0, 1.0, 1.0)                     # left open, right fully closed
    assert h.hand_sub_mode == HAND_SUB_MODE == 2
    j = h.urs_hand_pos()
    assert len(j) == 20
    left, right = np.array(j[:10]), np.array(j[10:])
    lo_l, hi_l = OMNIHAND_LIMITS["left"]
    lo_r, hi_r = OMNIHAND_LIMITS["right"]
    assert np.all(left >= lo_l - 1e-9) and np.all(left <= hi_l + 1e-9)
    assert np.all(right >= lo_r - 1e-9) and np.all(right <= hi_r + 1e-9)
    assert np.allclose(left, clamp_omnihand("left", mirror_omnihand(OMNIHAND_GRASP_OPEN_RIGHT)))
    assert np.allclose(right, clamp_omnihand("right", OMNIHAND_GRASP_CLOSED_RIGHT))
    assert np.isclose(right[4], 1.48) and np.isclose(right[2], 0.84)       # vendor 1.57 / 0.86 clamped to the SDK limits
    assert np.isclose(right[1], -1.57) and np.isclose(left[1], 1.57)       # thumb stays abducted in both postures
    off = HandController(HandConfig(enabled=False))
    assert off.urs_hand_pos() == [] and off.hand_sub_mode == 0


def test_closed_scale_halves_grip():
    h = HandController(HandConfig(mode="analog", slew_per_s=100.0, closed_scale=0.5, type="omnihand"))
    h.resolve(None, None)
    h.update(1.0, 1.0, 1.0)
    j = np.array(h.urs_hand_pos())
    o = clamp_omnihand("right", OMNIHAND_GRASP_OPEN_RIGHT)
    c = clamp_omnihand("right", OMNIHAND_GRASP_CLOSED_RIGHT)
    assert np.allclose(j[10:], o + 0.5 * (c - o))
    assert np.allclose(j[:10], mirror_omnihand(o + 0.5 * (c - o)))


def test_custom_posture_validated():
    with pytest.raises(ValueError):
        HandController(HandConfig(omnihand_open={"left": [0.0] * 10, "right": [0.0] * 3}))


def test_default_config_file_builds_hand_config():
    from x2_teleop.config import hand_config, load_config
    cfg = load_config()
    h = hand_config(cfg)
    assert h.enabled and h.source == "trigger" and "sink" not in cfg["hand"]


def test_toggle_mode_one_pull_holds_next_pull_opens():
    h = HandController(HandConfig(mode="toggle", close_at=0.6, open_at=0.4, slew_per_s=100.0))
    assert h.update(0.9, 0.0, 0.1)["left"] == 1.0            # pull → closed
    for _ in range(5):
        g = h.update(0.0, 0.0, 0.1)                         # released → stays closed
    assert g["left"] == 1.0
    assert h.update(0.9, 0.0, 0.1)["left"] == 0.0            # second pull → open
    assert h.update(0.9, 0.0, 0.1)["left"] == 0.0            # holding does not re-toggle
    assert h.update(0.5, 0.0, 0.1)["left"] == 0.0            # between thresholds: not released yet
    assert h.update(0.9, 0.0, 0.1)["left"] == 0.0            # still not re-armed → no toggle
    h.update(0.3, 0.0, 0.1)                                 # released below open_at → armed
    assert h.update(0.9, 0.0, 0.1)["left"] == 1.0            # third pull → closed again
    assert HandConfig().mode == "toggle"                    # repository default
    with pytest.raises(ValueError):
        HandConfig(mode="latch")


def test_end_effector_resolution_and_omnipicker_payload():
    # auto + robot says OmniPicker (HandType 2) → hand_sub_mode 1 with one opening value per gripper
    h = HandController(HandConfig(mode="analog", slew_per_s=100.0))
    assert h.resolve(2, 2) == "omnipicker" and h.hand_sub_mode == HAND_SUB_MODE_PICKER == 1 and h.detected == (2, 2)
    assert h.urs_hand_pos() == [1.0, 1.0]                       # grip 0 = picker_open (vendor: 1.0 fully open)
    h.update(1.0, 0.5, 1.0)
    assert h.urs_hand_pos() == [0.0, 0.5] and "OmniPicker" in h.describe() and "hand_sub_mode 1" in h.describe()
    half = HandController(HandConfig(mode="analog", slew_per_s=100.0, closed_scale=0.5, picker_open=0.9, picker_closed=0.1))
    half.resolve(2, 0)                                          # one gripper reported → still OmniPicker
    half.update(1.0, 0.0, 1.0)
    assert np.allclose(half.urs_hand_pos(), [0.9 + (0.1 - 0.9) * 0.5, 0.9])
    # mixed answer: OmniHand wins (the 20-value layout); explicit hand.type always wins over the robot's answer
    assert HandController(HandConfig()).resolve(1, 2) == "omnihand"
    forced = HandController(HandConfig(type="omnipicker"))
    assert forced.resolve(1, 1) == "omnipicker" and forced.hand_sub_mode == 1 and "L OmniHand" in forced.describe()
    # nothing mounted / error → hand commands off for the session; no answer → caller falls back
    none = HandController(HandConfig())
    assert none.resolve(0, 0) == "none" and none.hand_sub_mode == 0 and none.urs_hand_pos() == [] and "off" in none.describe()
    assert HandController(HandConfig()).resolve(255, 0) == "none"
    fb = HandController(HandConfig(fallback_type="omnipicker"))
    assert fb.resolve(None, None) is None and fb.use_fallback() == "omnipicker" and fb.hand_sub_mode == 1
    assert HandController(HandConfig(enabled=False, type="omnipicker")).hand_sub_mode == 0
    with pytest.raises(ValueError):
        HandConfig(type="gripper")
    with pytest.raises(ValueError):
        HandConfig(fallback_type="auto")
    with pytest.raises(ValueError):
        HandConfig(picker_open=1.5)
    from x2_teleop.config import hand_config, load_config
    assert hand_config(load_config()).type == "auto"
