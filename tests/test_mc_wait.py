"""Discovery-aware HAL state wait (fake node + fake clock; no ROS traffic)."""
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("aimdk_msgs")

from x2_teleop.mc_node import mc_in_action, wait_for_joint_states  # noqa: E402


class _Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class _FakeNode:
    """meas_t / count_publishers like McNode; each spin advances the clock 50 ms and delivers data when due."""

    def __init__(self, clock, publisher_at, data_at, groups=("arm",)):
        self.clock, self.publisher_at, self.data_at = clock, publisher_at, data_at
        self.meas_t = {g: 0.0 for g in groups}
        self.spins = 0

    def count_publishers(self, topic):
        return 1 if self.clock() - 100.0 >= self.publisher_at else 0

    def spin(self):
        self.spins += 1
        self.clock.t += 0.05
        if self.clock() - 100.0 >= self.data_at:
            for g in self.meas_t:
                self.meas_t[g] = self.clock()


def _run(publisher_at, data_at, discovery_wait_s, state_wait_s, groups=("arm",)):
    clock = _Clock()
    node = _FakeNode(clock, publisher_at, data_at, groups)
    log = []
    ok = wait_for_joint_states(node, {g: f"/hal/{g}" for g in groups}, discovery_wait_s, state_wait_s,
                               lambda msg, level="info": log.append((level, msg)), spin=node.spin, clock=clock)
    return ok, log, clock.t - 100.0


def test_slow_discovery_then_data_succeeds():
    ok, log, elapsed = _run(publisher_at=12.0, data_at=12.1, discovery_wait_s=30.0, state_wait_s=5.0)
    assert ok and 12.0 <= elapsed < 12.5                       # a 12 s discovery no longer kills the node
    assert sum("waiting for HAL state publishers" in m for _, m in log) == 2   # progress at 5 s and 10 s
    assert any(m.startswith("HAL state publishers discovered after 12.") for _, m in log)
    assert not [m for lvl, m in log if lvl == "error"]


def test_immediate_data_is_quiet():
    ok, log, elapsed = _run(publisher_at=0.0, data_at=0.0, discovery_wait_s=30.0, state_wait_s=5.0)
    assert ok and elapsed <= 0.1 and not any("waiting" in m for _, m in log)


def test_no_publisher_within_discovery_budget_fails():
    ok, log, elapsed = _run(publisher_at=1e9, data_at=1e9, discovery_wait_s=1.0, state_wait_s=5.0)
    assert not ok and 1.0 <= elapsed < 1.2
    assert [m for lvl, m in log if lvl == "error"][0].startswith("no publisher on ['/hal/arm'] within 1s")


def test_publisher_without_data_fails_after_state_budget():
    ok, log, elapsed = _run(publisher_at=0.2, data_at=1e9, discovery_wait_s=30.0, state_wait_s=0.5, groups=("arm", "leg"))
    assert not ok and 0.7 <= elapsed < 0.9                     # 0.2 s discovery + 0.5 s state budget
    assert "no joint state for ['arm', 'leg'] within 0s after discovery" in [m for lvl, m in log if lvl == "error"][0] \
        or "no joint state for ['arm', 'leg'] within 1s after discovery" in [m for lvl, m in log if lvl == "error"][0]


def test_mc_in_action_requires_same_action_running_and_fresh():
    assert mc_in_action("UPPERBODY_REMOTE_SPLIT", 100, 0.3, "UPPERBODY_REMOTE_SPLIT")
    assert not mc_in_action("STAND_DEFAULT", 100, 0.3, "UPPERBODY_REMOTE_SPLIT")       # other mode
    assert not mc_in_action("UPPERBODY_REMOTE_SPLIT", 200, 0.3, "UPPERBODY_REMOTE_SPLIT")   # transition, not RUNNING
    assert not mc_in_action("UPPERBODY_REMOTE_SPLIT", 100, 5.0, "UPPERBODY_REMOTE_SPLIT")   # stale state
    assert not mc_in_action(None, None, 1e9, "UPPERBODY_REMOTE_SPLIT")                  # nothing received yet


def test_refusal_hint_only_for_secure_level():
    from x2_teleop.mc_node import refusal_hint
    assert refusal_hint("current action is playing", {}) is None
    assert refusal_hint("", {"X2606606": 1}) is None
    hint = refusal_hint("Secure level is 2, can not set action: UPPERBODY_REMOTE_SPLIT", {"X2606606": 1, "X2404204": 2})
    assert "X2404204, X2606606" in hint and "reboot" in hint
    assert "no alert codes received yet" in refusal_hint("Secure level is 2, can not set action: STAND_DEFAULT", {})
