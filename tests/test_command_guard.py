import numpy as np
import pytest

from x2_teleop.command_guard import CommandGuard, GuardConfig


@pytest.fixture
def guard():
    g = CommandGuard(GuardConfig(lower=-np.ones(14), upper=np.ones(14), max_joint_vel=1.0, ramp_s=0.0))
    g.reset(np.zeros(14))
    return g


def test_requires_reset():
    g = CommandGuard(GuardConfig(lower=-np.ones(14), upper=np.ones(14)))
    with pytest.raises(RuntimeError):
        g.filter(np.zeros(14), 0.02)


def test_disengaged_holds(guard):
    q, s = guard.filter(np.ones(14), 0.02)
    assert s == "DISENGAGED" and np.allclose(q, 0)


def test_rate_limit_and_clamp(guard):
    guard.set_engaged(True)
    q, s = guard.filter(np.full(14, 5.0), 0.02)      # clamp to 1.0, then rate-limit to 0.02
    assert s == "OK" and np.allclose(q, 0.02)
    for _ in range(100):
        q, _ = guard.filter(np.full(14, 5.0), 0.02)
    assert np.allclose(q, 1.0)


def test_stale_and_tracking_error_hold(guard):
    guard.set_engaged(True)
    q, s = guard.filter(np.ones(14), 0.02, fresh=False)
    assert s == "STALE_XR" and np.allclose(q, 0)
    q, s = guard.filter(np.ones(14), 0.02, q_meas=np.full(14, 0.9))
    assert s == "RESYNC" and np.allclose(q, 0.9)          # re-based on the measured pose
    q, s = guard.filter(np.ones(14), 0.02, q_meas=np.full(14, 0.9))
    assert s == "OK" and np.allclose(q, 0.92)              # continues from there (ramp_s=0 here)


def test_xr_freshness():
    g = CommandGuard(GuardConfig(lower=-np.ones(1), upper=np.ones(1), stale_timeout_s=0.3))
    assert g.xr_fresh(100, 0.0)
    assert g.xr_fresh(100, 0.2)
    assert not g.xr_fresh(100, 0.5)
    assert g.xr_fresh(101, 0.6)


def test_ramp_blends_from_held_command():
    g = CommandGuard(GuardConfig(lower=-np.ones(1), upper=np.ones(1), max_joint_vel=100.0, ramp_s=1.0))
    g.reset(np.zeros(1))
    g.set_engaged(True)
    q1, s1 = g.filter(np.ones(1), 0.25)
    q2, s2 = g.filter(np.ones(1), 0.25)
    assert s1 == "RAMP" and s2 == "RAMP" and 0 < q1[0] < q2[0] < 1
    for _ in range(4):
        q, s = g.filter(np.ones(1), 0.25)
    assert s == "OK" and np.isclose(q[0], 1.0)
