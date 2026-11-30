import numpy as np
import pytest

from x2_teleop.locomotion import JoystickLocomotion, LocomotionConfig, shape_axis


def test_shape_axis_deadzone_and_square_law():
    assert shape_axis(0.1, 0.15) == 0.0 and shape_axis(-0.14, 0.15) == 0.0
    assert shape_axis(1.0, 0.15) == 1.0 and shape_axis(-1.0, 0.15) == -1.0
    mid = shape_axis(0.575, 0.15)                       # halfway through the live range → 0.25 (square law)
    assert np.isclose(mid, 0.25) and np.isclose(shape_axis(-0.575, 0.15), -0.25)
    assert shape_axis(5.0, 0.15) == 1.0                 # clipped


def test_stick_directions_and_limits():
    cfg = LocomotionConfig(deadzone=0.1, max_forward=0.4, max_backward=0.25, max_lateral=0.25, max_angular=0.6, accel=100.0)
    j = JoystickLocomotion(cfg)
    assert np.allclose(j.update([0.0, 1.0], [0.0, 0.0], 0.02), [0.4, 0.0, 0.0])        # stick forward → +forward, full speed
    assert np.allclose(j.update([0.0, -1.0], [0.0, 0.0], 0.02), [-0.25, 0.0, 0.0])     # stick back → backward limit
    assert np.allclose(j.update([-1.0, 0.0], [0.0, 0.0], 0.02), [0.0, 0.25, 0.0])      # stick left → +lateral (left)
    assert np.allclose(j.update([0.0, 0.0], [-1.0, 0.0], 0.02), [0.0, 0.0, 0.6])       # right stick left → +yaw (CCW)
    assert np.allclose(j.update([0.0, 0.0], [1.0, 0.0], 0.02), [0.0, 0.0, -0.6])
    assert np.allclose(j.update([0.05, -0.05], [0.05, 0.0], 0.02), 0.0) and not j.moving   # inside the deadzone → exactly zero
    inv = JoystickLocomotion(LocomotionConfig(invert_forward=True, invert_lateral=True, invert_angular=True, accel=100.0,
                                              max_forward=0.4, max_backward=0.25, max_lateral=0.25, max_angular=0.6))
    assert np.allclose(inv.update([0.0, 1.0], [0.0, 0.0], 0.02), [-0.25, 0.0, 0.0])
    assert np.allclose(inv.update([-1.0, 0.0], [-1.0, 0.0], 0.02), [0.0, -0.25, -0.6])


def test_acceleration_limit_and_zero_timer():
    j = JoystickLocomotion(LocomotionConfig(accel=0.5, max_forward=0.4))
    v = j.update([0.0, 1.0], [0.0, 0.0], 0.1)
    assert np.isclose(v[0], 0.05)                       # 0.5 m/s² × 0.1 s
    for _ in range(20):
        v = j.update([0.0, 1.0], [0.0, 0.0], 0.1)
    assert np.isclose(v[0], 0.4) and j.zero_since == 0.0
    for _ in range(8):
        v = j.update([0.0, 0.0], [0.0, 0.0], 0.1)       # stick released: ramps down at 0.05 per tick → zero after 8 ticks
    assert v[0] == 0.0 and not j.moving
    j.update([0.0, 0.0], [0.0, 0.0], 0.1)
    assert np.isclose(j.zero_since, 0.2)
    j.update([0.0, 1.0], [0.0, 0.0], 0.1, enabled=False)        # disabled (stale XR / hold) → target zero
    assert not j.moving
    assert np.allclose(j.stop(), 0.0)


def test_config_guards():
    with pytest.raises(ValueError):
        LocomotionConfig(max_forward=0.9)               # above the MC LOW speed-mode bound
    with pytest.raises(ValueError):
        LocomotionConfig(source="x2_teleop")            # vendor requires the sdk_ prefix
    with pytest.raises(ValueError):
        LocomotionConfig(priority=80)                   # must stay below the remote controller
    with pytest.raises(ValueError):
        LocomotionConfig(deadzone=1.0)
    from x2_teleop.config import buttons_config, load_config, locomotion_config
    cfg = load_config()
    c = locomotion_config(cfg)
    assert c.enabled and c.walk_mode == "STAND_DEFAULT" and c.source.startswith("sdk_") and 20 <= c.priority <= 39
    b = buttons_config(cfg)
    assert b == {"hold_toggle": "A", "calibrate": "X", "walk_toggle": "B"}
    with pytest.raises(ValueError):
        buttons_config({"buttons": {"walk_toggle": "A"}})          # same button as hold_toggle
    with pytest.raises(ValueError):
        buttons_config({"buttons": {"jump": "Y"}})
