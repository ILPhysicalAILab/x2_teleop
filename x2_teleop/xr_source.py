"""XR data sources: live XRoboToolkit stream and replay of recorded samples.

One ``XRFrame`` holds everything the PC service exposes for one instant, still in Unity
coordinates (conversion happens downstream).  ``capture_frame`` is the single place that reads
the SDK, so the recorder (``scripts/xr_record.py``) and the live teleop use identical data.
"""
from __future__ import annotations

import json
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterator, Optional

import numpy as np

BUTTON_NAMES = ("A", "B", "X", "Y", "menu_l", "menu_r", "click_l", "click_r")
N_HAND_JOINTS = 26
N_BODY_JOINTS = 24
MAX_TRACKERS = 3
BODY_JOINT_NAMES = (
    "Pelvis", "Left_Hip", "Right_Hip", "Spine1", "Left_Knee", "Right_Knee",
    "Spine2", "Left_Ankle", "Right_Ankle", "Spine3", "Left_Foot", "Right_Foot",
    "Neck", "Left_Collar", "Right_Collar", "Head", "Left_Shoulder", "Right_Shoulder",
    "Left_Elbow", "Right_Elbow", "Left_Wrist", "Right_Wrist", "Left_Hand", "Right_Hand",
)


@dataclass
class XRFrame:
    wall_t: float
    t_ns: int
    head: np.ndarray                      # (7,) XRoboToolkit/OpenXR [x,y,z,qx,qy,qz,qw] (x right, y up, z back)
    ctrl_l: np.ndarray                    # (7,)
    ctrl_r: np.ndarray                    # (7,)
    trig: np.ndarray                      # (2,) left, right  0..1
    grip: np.ndarray                      # (2,)
    axis_l: np.ndarray                    # (2,)
    axis_r: np.ndarray                    # (2,)
    buttons: np.ndarray                   # (8,) bool, order BUTTON_NAMES
    hand_active: np.ndarray               # (2,) int
    hand_l: np.ndarray                    # (26,7)
    hand_r: np.ndarray                    # (26,7)
    body_available: bool
    body: np.ndarray                      # (24,7), NaN when unavailable
    body_t_ns: int
    tracker_count: int
    trackers: np.ndarray                  # (3,7), NaN padded
    tracker_t_ns: int
    tracker_sn: list = field(default_factory=list)

    def button(self, name: str) -> bool:
        return bool(self.buttons[BUTTON_NAMES.index(name)])


def _nan(shape):
    a = np.empty(shape, dtype=float)
    a[:] = np.nan
    return a


def capture_frame(sdk) -> XRFrame:
    """Read one snapshot from an initialised ``xrobotoolkit_sdk`` module."""
    body_available = bool(sdk.is_body_data_available())
    if body_available:
        body = np.asarray(sdk.get_body_joints_pose(), dtype=float).reshape(N_BODY_JOINTS, 7)
        body_t_ns = int(sdk.get_body_timestamp_ns())
    else:
        body, body_t_ns = _nan((N_BODY_JOINTS, 7)), 0

    n_trk = int(sdk.num_motion_data_available())
    trackers = _nan((MAX_TRACKERS, 7))
    tracker_sn: list = []
    tracker_t_ns = 0
    if n_trk > 0:
        poses = np.asarray(sdk.get_motion_tracker_pose(), dtype=float).reshape(-1, 7)
        k = min(len(poses), MAX_TRACKERS)
        trackers[:k] = poses[:k]
        tracker_sn = [str(s) for s in sdk.get_motion_tracker_serial_numbers()][:MAX_TRACKERS]
        tracker_t_ns = int(sdk.get_motion_timestamp_ns())

    buttons = np.array(
        [sdk.get_A_button(), sdk.get_B_button(), sdk.get_X_button(), sdk.get_Y_button(),
         sdk.get_left_menu_button(), sdk.get_right_menu_button(),
         sdk.get_left_axis_click(), sdk.get_right_axis_click()], dtype=bool)

    return XRFrame(
        wall_t=time.time(),
        t_ns=int(sdk.get_time_stamp_ns()),
        head=np.asarray(sdk.get_headset_pose(), dtype=float),
        ctrl_l=np.asarray(sdk.get_left_controller_pose(), dtype=float),
        ctrl_r=np.asarray(sdk.get_right_controller_pose(), dtype=float),
        trig=np.array([sdk.get_left_trigger(), sdk.get_right_trigger()], dtype=float),
        grip=np.array([sdk.get_left_grip(), sdk.get_right_grip()], dtype=float),
        axis_l=np.asarray(sdk.get_left_axis(), dtype=float),
        axis_r=np.asarray(sdk.get_right_axis(), dtype=float),
        buttons=buttons,
        hand_active=np.array([sdk.get_left_hand_is_active(), sdk.get_right_hand_is_active()], dtype=int),
        hand_l=np.asarray(sdk.get_left_hand_tracking_state(), dtype=float).reshape(N_HAND_JOINTS, 7),
        hand_r=np.asarray(sdk.get_right_hand_tracking_state(), dtype=float).reshape(N_HAND_JOINTS, 7),
        body_available=body_available,
        body=body,
        body_t_ns=body_t_ns,
        tracker_count=n_trk,
        trackers=trackers,
        tracker_t_ns=tracker_t_ns,
        tracker_sn=tracker_sn,
    )


# --------------------------------------------------------------------------------------------
# Recording format (npz + json sidecar)
# --------------------------------------------------------------------------------------------
_ARRAY_FIELDS = ("head", "ctrl_l", "ctrl_r", "trig", "grip", "axis_l", "axis_r", "buttons",
                 "hand_active", "hand_l", "hand_r", "body", "trackers")
_SCALAR_FIELDS = ("wall_t", "t_ns", "body_available", "body_t_ns", "tracker_count", "tracker_t_ns")


def frames_to_arrays(frames: list[XRFrame]) -> dict:
    if not frames:
        raise ValueError("no frames to save")
    out = {k: np.stack([getattr(f, k) for f in frames]) for k in _ARRAY_FIELDS}
    for k in _SCALAR_FIELDS:
        out[k] = np.asarray([getattr(f, k) for f in frames])
    sn = [""] * MAX_TRACKERS
    for f in frames:
        for i, s in enumerate(f.tracker_sn[:MAX_TRACKERS]):
            if s:
                sn[i] = s
    out["tracker_sn"] = np.asarray(sn)
    out["button_names"] = np.asarray(BUTTON_NAMES)
    return out


def save_recording(path: Path, frames: list[XRFrame], meta: dict) -> Path:
    path = Path(path)
    arrays = frames_to_arrays(frames)
    np.savez_compressed(path, **arrays)
    with open(path.with_suffix(".json"), "w") as fh:
        json.dump(meta, fh, indent=2, ensure_ascii=False)
    return path


def load_recording(path: Path) -> list[XRFrame]:
    with np.load(Path(path), allow_pickle=False) as npz:
        d = {k: npz[k] for k in npz.files}      # decompress each array once (NpzFile re-reads per access)
    n = int(d["t_ns"].shape[0])
    sn = [str(s) for s in d["tracker_sn"] if str(s)]
    frames = []
    for i in range(n):
        frames.append(XRFrame(
            wall_t=float(d["wall_t"][i]), t_ns=int(d["t_ns"][i]),
            head=d["head"][i], ctrl_l=d["ctrl_l"][i], ctrl_r=d["ctrl_r"][i],
            trig=d["trig"][i], grip=d["grip"][i], axis_l=d["axis_l"][i], axis_r=d["axis_r"][i],
            buttons=d["buttons"][i].astype(bool), hand_active=d["hand_active"][i],
            hand_l=d["hand_l"][i], hand_r=d["hand_r"][i],
            body_available=bool(d["body_available"][i]), body=d["body"][i], body_t_ns=int(d["body_t_ns"][i]),
            tracker_count=int(d["tracker_count"][i]), trackers=d["trackers"][i],
            tracker_t_ns=int(d["tracker_t_ns"][i]), tracker_sn=sn[: int(d["tracker_count"][i])],
        ))
    return frames


def summarize(frames: list[XRFrame]) -> dict:
    """Availability statistics used by the recorder's sidecar and console summary."""
    from .xr_frames import pose7_is_valid  # local import keeps this module import-light

    n = len(frames)
    if n == 0:
        return {"n_frames": 0}
    t = np.asarray([f.t_ns for f in frames], dtype=np.int64)
    dt = np.diff(t[t > 0]) / 1e6 if np.count_nonzero(t) > 1 else np.array([])
    distinct = int(np.count_nonzero(np.diff(t) != 0)) + 1 if n > 1 else 1

    def frac(flags):
        return float(np.mean(flags)) if n else 0.0

    return {
        "n_frames": n,
        "duration_s": float(frames[-1].wall_t - frames[0].wall_t),
        "sdk_distinct_timestamps": distinct,
        "sdk_dt_ms_median": float(np.median(dt)) if dt.size else None,
        "head_valid_frac": frac([pose7_is_valid(f.head) for f in frames]),
        "ctrl_l_valid_frac": frac([pose7_is_valid(f.ctrl_l) for f in frames]),
        "ctrl_r_valid_frac": frac([pose7_is_valid(f.ctrl_r) for f in frames]),
        "hand_l_active_frac": frac([f.hand_active[0] > 0 for f in frames]),
        "hand_r_active_frac": frac([f.hand_active[1] > 0 for f in frames]),
        "body_available_frac": frac([f.body_available for f in frames]),
        "tracker_count_max": int(max(f.tracker_count for f in frames)),
        "tracker_sn": sorted({s for f in frames for s in f.tracker_sn}),
    }


# --------------------------------------------------------------------------------------------
# Sources
# --------------------------------------------------------------------------------------------
class LiveXRSource:
    """Latest-sample reader on the running XRoboToolkit PC service."""

    def __init__(self):
        import xrobotoolkit_sdk as sdk  # requires the PC service to be running

        self._sdk = sdk
        sdk.init()
        self._open = True

    def read(self) -> Optional[XRFrame]:
        return capture_frame(self._sdk)

    def close(self):
        if self._open:
            self._sdk.close()
            self._open = False


class SyntheticXRSource:
    """Headset + two controllers moving on a slow figure, for dry runs without a headset.

    XRoboToolkit/OpenXR frame (x right, y up, **z back**: forward is −z, see xr_frames.M_XR2ROS):
    operator at the origin facing −z, headset 1.6 m up.  Controllers start 0.35 m in front of the
    shoulders, 0.2 m apart, and sweep ±``amp`` m forward/sideways/up at ``freq`` Hz (left and
    right 90° out of phase).  Buttons stay released; with ``grip_period_s`` > 0 both index triggers
    are pulled (1.0) during the first half of every period, so the hands open and close; with
    ``clutch_period_s`` > 0 both side grip buttons are held during the first half of every period
    (arm clutch), else they are held permanently so a clutch-gated arm follows the sweep.  With
    ``walk_at_s`` > 0 a walk episode is scripted: B pressed at ``walk_at_s`` (0.2 s), left stick
    forward 0.8 from +3 s to +8 s, right stick left 0.7 from +8 s to +11 s, B pressed again at +14 s.
    """
    WALK_SCRIPT = {"press_s": 0.2, "forward": (3.0, 8.0, 0.8), "turn": (8.0, 11.0, -0.7), "back_s": 14.0}

    def __init__(self, amp: float = 0.12, freq: float = 0.15, rate_hz: float = 100.0, duration_s: float = 0.0,
                 grip_period_s: float = 0.0, clutch_period_s: float = 0.0, walk_at_s: float = 0.0, realtime: bool = True):
        """``realtime``: the scenario time is wall-clock time since creation (the caller paces the reads, e.g. the
        node at 50 Hz); False: time advances by 1/``rate_hz`` per read (deterministic, for tests)."""
        self.amp, self.freq, self.rate_hz, self.duration_s = amp, freq, rate_hz, duration_s
        self.realtime = realtime
        self.grip_period_s = grip_period_s          # >0: both triggers pressed for the first half of every period
        self.clutch_period_s = clutch_period_s      # >0: both grip buttons held for the first half of every period
        self.walk_at_s = walk_at_s                  # >0: scripted walk episode (B, sticks, B) starting at this time
        self._t0 = time.time()
        self._n = 0

    def read(self) -> Optional[XRFrame]:
        t = (time.time() - self._t0) if self.realtime else self._n / self.rate_hz
        if self.duration_s and t > self.duration_s:
            return None
        self._n += 1
        w = 2.0 * np.pi * self.freq * t
        ident = [0.0, 0.0, 0.0, 1.0]
        head = np.array([0.0, 1.6, 0.0, *ident])
        base_z = 1.6 - 0.22                                  # shoulder height (see head_to_shoulder_center)
        ctrl_l = np.array([-0.20 + self.amp * np.sin(w), base_z + 0.5 * self.amp * np.sin(2 * w),
                           -(0.35 + self.amp * np.cos(w)), *ident])          # −z = in front of the operator
        ctrl_r = np.array([0.20 - self.amp * np.sin(w), base_z + 0.5 * self.amp * np.cos(2 * w),
                           -(0.35 + self.amp * np.sin(w)), *ident])
        nan_body = _nan((N_BODY_JOINTS, 7))
        trig = 1.0 if self.grip_period_s > 0 and (t % self.grip_period_s) < 0.5 * self.grip_period_s else 0.0
        grip = 1.0 if self.clutch_period_s <= 0 or (t % self.clutch_period_s) < 0.5 * self.clutch_period_s else 0.0
        buttons = np.zeros(len(BUTTON_NAMES), bool)
        axis_l, axis_r = np.zeros(2), np.zeros(2)
        if self.walk_at_s > 0:
            w, tw = self.WALK_SCRIPT, t - self.walk_at_s
            eps = 1e-6                                   # half-open windows robust to t = n/rate rounding
            if 0.0 <= tw < w["press_s"] - eps or w["back_s"] <= tw < w["back_s"] + w["press_s"] - eps:
                buttons[BUTTON_NAMES.index("B")] = True
            elif w["forward"][0] <= tw < w["forward"][1]:
                axis_l = np.array([0.0, w["forward"][2]])
            elif w["turn"][0] <= tw < w["turn"][1]:
                axis_r = np.array([w["turn"][2], 0.0])
        return XRFrame(
            wall_t=time.time(), t_ns=int(1e9 * t) + 1, head=head, ctrl_l=ctrl_l, ctrl_r=ctrl_r,
            trig=np.full(2, trig), grip=np.full(2, grip), axis_l=axis_l, axis_r=axis_r,
            buttons=buttons, hand_active=np.zeros(2, int),
            hand_l=np.zeros((N_HAND_JOINTS, 7)), hand_r=np.zeros((N_HAND_JOINTS, 7)),
            body_available=False, body=nan_body, body_t_ns=0, tracker_count=0,
            trackers=_nan((MAX_TRACKERS, 7)), tracker_t_ns=0, tracker_sn=[],
        )

    def close(self):
        pass


def make_source(spec: str):
    """'live' | 'replay:<file.npz>' | 'synth' | 'synth:<amp>,<freq>[,<grip_period_s>[,<clutch_period_s>[,<walk_at_s>]]]'"""
    if spec == "live":
        return LiveXRSource()
    if spec.startswith("replay:"):
        return ReplayXRSource(Path(spec[len("replay:"):]).expanduser(), realtime=True, loop=False)
    if spec == "synth":
        return SyntheticXRSource()
    if spec.startswith("synth:"):
        vals = [float(v) for v in spec[len("synth:"):].split(",")]
        if len(vals) not in (2, 3, 4, 5):
            raise ValueError("synth:<amp_m>,<freq_hz>[,<grip_period_s>[,<clutch_period_s>[,<walk_at_s>]]]")
        vals += [0.0] * (5 - len(vals))
        return SyntheticXRSource(amp=vals[0], freq=vals[1], grip_period_s=vals[2], clutch_period_s=vals[3], walk_at_s=vals[4])
    raise ValueError(f"unknown XR source {spec!r} (use live | replay:<file.npz> | synth | "
                     "synth:<amp>,<freq>[,<grip_period_s>[,<clutch_period_s>[,<walk_at_s>]]])")


class ReplayXRSource:
    """Replays a recording made by ``scripts/xr_record.py`` (optionally paced in real time)."""

    def __init__(self, path: Path, realtime: bool = True, loop: bool = False):
        self.frames = load_recording(path)
        if not self.frames:
            raise ValueError(f"empty recording: {path}")
        self.realtime, self.loop = realtime, loop
        self._it: Iterator[XRFrame] = iter(self.frames)
        self._t0_wall = None
        self._t0_rec = self.frames[0].wall_t

    def read(self) -> Optional[XRFrame]:
        try:
            f = next(self._it)
        except StopIteration:
            if not self.loop:
                return None
            self._it = iter(self.frames)
            self._t0_wall = None
            f = next(self._it)
        if self.realtime:
            if self._t0_wall is None:
                self._t0_wall = time.time()
            due = self._t0_wall + (f.wall_t - self._t0_rec)
            delay = due - time.time()
            if delay > 0:
                time.sleep(delay)
        return f

    def close(self):
        pass
