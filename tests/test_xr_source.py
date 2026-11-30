"""Recording format round-trip.

Uses a stand-in object with the xrobotoolkit_sdk getter interface (no PC service needed);
the live stream is exercised separately by scripts/xr_record.py --probe.
"""
import json

import numpy as np

from x2_teleop.xr_source import (BUTTON_NAMES, ReplayXRSource, capture_frame, load_recording,
                                 save_recording, summarize)


class _FakeSDK:
    """Test double for the xrobotoolkit_sdk module (same getter names/shapes as the binding)."""

    def __init__(self, t=1, trackers=0, body=False):
        self.t, self.trackers, self.body = t, trackers, body

    def is_body_data_available(self): return self.body
    def get_body_joints_pose(self): return [[1, 2, 3, 0, 0, 0, 1]] * 24
    def get_body_timestamp_ns(self): return 7
    def num_motion_data_available(self): return self.trackers
    def get_motion_tracker_pose(self): return [[i, 0, 0, 0, 0, 0, 1] for i in range(self.trackers)]
    def get_motion_tracker_serial_numbers(self): return [f"SN{i}" for i in range(self.trackers)]
    def get_motion_timestamp_ns(self): return 9
    def get_A_button(self): return True
    def get_B_button(self): return False
    def get_X_button(self): return False
    def get_Y_button(self): return True
    def get_left_menu_button(self): return False
    def get_right_menu_button(self): return False
    def get_left_axis_click(self): return False
    def get_right_axis_click(self): return False
    def get_time_stamp_ns(self): return self.t
    def get_headset_pose(self): return [0.3, 1.6, 0.1, 0, 0, 0, 1]
    def get_left_controller_pose(self): return [0] * 7
    def get_right_controller_pose(self): return [0.2, 1.3, 0.4, 0, 0, 0, 1]
    def get_left_trigger(self): return 0.0
    def get_right_trigger(self): return 0.5
    def get_left_grip(self): return 0.0
    def get_right_grip(self): return 1.0
    def get_left_axis(self): return [0.0, 0.0]
    def get_right_axis(self): return [0.1, -0.1]
    def get_left_hand_is_active(self): return 1
    def get_right_hand_is_active(self): return 0
    def get_left_hand_tracking_state(self): return [[0.1] * 7] * 26
    def get_right_hand_tracking_state(self): return [[0.2] * 7] * 26


def test_capture_and_roundtrip(tmp_path):
    frames = [capture_frame(_FakeSDK(t=i, trackers=(i % 4), body=(i % 2 == 0))) for i in range(1, 9)]
    assert frames[0].button("A") and not frames[0].button("B")
    assert frames[2].tracker_count == 3 and frames[2].tracker_sn == ["SN0", "SN1", "SN2"]   # i=3
    assert np.isnan(frames[0].body).all() and not np.isnan(frames[1].body).any()   # i=1 no body, i=2 body
    path = save_recording(tmp_path / "s.npz", frames, {"tag": "t", **summarize(frames)})
    back = load_recording(path)
    assert len(back) == 8
    for a, b in zip(frames, back):
        assert a.t_ns == b.t_ns and np.allclose(a.ctrl_r, b.ctrl_r) and np.allclose(a.hand_l, b.hand_l)
        assert np.array_equal(a.buttons, b.buttons) and a.tracker_count == b.tracker_count
        assert np.allclose(a.body, b.body, equal_nan=True)
    meta = json.loads((tmp_path / "s.json").read_text())
    assert meta["n_frames"] == 8 and meta["tracker_count_max"] == 3 and meta["ctrl_l_valid_frac"] == 0.0
    assert meta["ctrl_r_valid_frac"] == 1.0 and meta["body_available_frac"] == 0.5
    assert list(load_recording(path)[0].buttons.shape) == [len(BUTTON_NAMES)]


def test_synthetic_source_moves_controllers():
    from x2_teleop.xr_frames import pose7_is_valid
    from x2_teleop.xr_source import SyntheticXRSource, make_source

    src = SyntheticXRSource(amp=0.1, freq=1.0, rate_hz=1000.0, realtime=False)   # deterministic 1 ms steps
    frames = [src.read() for _ in range(300)]
    assert all(pose7_is_valid(f.ctrl_l) and pose7_is_valid(f.ctrl_r) and pose7_is_valid(f.head) for f in frames)
    travel = np.linalg.norm(frames[250].ctrl_l[:3] - frames[0].ctrl_l[:3])
    assert 0.05 < travel < 0.4 and frames[1].t_ns > frames[0].t_ns
    assert isinstance(make_source("synth:0.05,0.2"), SyntheticXRSource)


def test_replay_source_iterates(tmp_path):
    frames = [capture_frame(_FakeSDK(t=i)) for i in range(1, 4)]
    path = save_recording(tmp_path / "r.npz", frames, {})
    src = ReplayXRSource(path, realtime=False)
    got = [src.read() for _ in range(4)]
    assert [g.t_ns if g else None for g in got] == [1, 2, 3, None]


def test_synthetic_controllers_are_in_front_of_the_operator():
    """XRoboToolkit frame is OpenXR (z back): the synthetic controllers must map to +x (forward) in ROS."""
    from x2_teleop.xr_frames import M_XR2ROS
    from x2_teleop.xr_source import SyntheticXRSource
    f = SyntheticXRSource(amp=0.0, freq=0.1).read()
    for c, side_sign in ((f.ctrl_l, +1), (f.ctrl_r, -1)):
        rel = M_XR2ROS @ (c[:3] - f.head[:3])
        assert rel[0] > 0.3                      # forward
        assert rel[1] * side_sign > 0.1          # left controller on the +y (left) side
        assert rel[2] < 0                        # below the headset


def test_synthetic_clutch_period_drives_grip_buttons():
    from x2_teleop.xr_source import SyntheticXRSource, make_source
    s = make_source("synth:0.06,0.08,8,10")
    assert isinstance(s, SyntheticXRSource) and s.grip_period_s == 8.0 and s.clutch_period_s == 10.0
    src = SyntheticXRSource(rate_hz=100.0, clutch_period_s=10.0, realtime=False)
    grip = [src.read().grip[0] for _ in range(1500)]        # t = 0.00 … 14.99 s
    assert all(g == 1.0 for g in grip[:500]) and all(g == 0.0 for g in grip[500:1000]) and all(g == 1.0 for g in grip[1000:])
    assert SyntheticXRSource(rate_hz=100.0, realtime=False).read().grip.tolist() == [1.0, 1.0]   # no clutch period: held permanently


def test_synthetic_walk_script_presses_b_and_moves_sticks():
    from x2_teleop.xr_source import BUTTON_NAMES, SyntheticXRSource, make_source
    s = make_source("synth:0.06,0.08,8,10,20")
    assert isinstance(s, SyntheticXRSource) and s.walk_at_s == 20.0
    src = SyntheticXRSource(rate_hz=10.0, walk_at_s=20.0, realtime=False)
    frames = [src.read() for _ in range(400)]              # t = 0.0 … 39.9 s
    b = BUTTON_NAMES.index("B")
    presses = [i / 10.0 for i, f in enumerate(frames) if f.buttons[b]]
    assert presses == [20.0, 20.1, 34.0, 34.1]            # B at 20 s and again at 34 s (0.2 s each)
    assert all(np.allclose(f.axis_l, [0.0, 0.8]) for f in frames[230:280])      # left stick forward 23–28 s
    assert all(np.allclose(f.axis_r, [-0.7, 0.0]) for f in frames[280:310])     # right stick left 28–31 s
    assert all(not f.axis_l.any() and not f.axis_r.any() for f in frames[:200] + frames[310:])
    assert not SyntheticXRSource(rate_hz=10.0, realtime=False).read().buttons.any()              # no script: no buttons
    rt = SyntheticXRSource(realtime=True)                   # default: wall-clock scenario time (the node paces the reads)
    f0 = rt.read(); f1 = rt.read()
    assert f1.t_ns >= f0.t_ns and rt.realtime
