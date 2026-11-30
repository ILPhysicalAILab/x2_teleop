"""Controller poses (PICO) → wrist targets in the X2 torso frame → arm joint angles.

Clutch + relative motion (the only mapping; verified on the robot):

1. Heading: the operator frame is yaw-aligned with the robot once (``calibrate``: X button with
   both hands held side by side, else the headset yaw of the first frame).  Only the heading is
   used — hand *displacements* are mapped, never absolute positions.
2. Clutch: each arm follows its controller only while that controller's clutch analog
   (``ClutchConfig.source``: side grip button or index trigger) is held (hysteresis).
3. On the press the controller pose (p₀, R₀) and the IK's current wrist pose (w₀, W₀) are latched.
   While held: wrist target = w₀ + scale·(p − p₀) (heading-aligned), orientation = (R·R₀⁻¹)·W₀.
   The target is clamped to the reach sphere around the shoulder so the IK stays feasible.
4. Release freezes the wrist where it is; the next press re-latches from the current wrist, so the
   operator can reposition the hand without moving the robot (no jump, like lifting a mouse).
5. Differential IK (``ArmIK``) turns the two wrist targets into 14 joint angles.

The latch uses the *commanded* wrist pose (IK configuration), not the measured one, so repeated
clutching cannot accumulate the arm's tracking sag; a large command/measured gap is handled by
``CommandGuard`` (RESYNC).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import mink
import numpy as np
from scipy.spatial.transform import Rotation as R

from .arm_ik import ArmIK, SIDES
from .xr_frames import heading_from_controllers, pose7_is_valid, rot_z, se3_matrix, unity_pose7_to_ros, yaw_of
from .xr_source import XRFrame


@dataclass
class RetargetConfig:
    controller_offset: tuple = (0.0, 0.0, 0.0)  # [m] controller origin → wrist centre, controller frame
    workspace_radius_ratio: float = 0.995       # clamp |target − shoulder| ≤ ratio × reach


@dataclass
class ClutchConfig:
    source: str = "grip"            # grip (side button) | trigger (index finger): analog held to let the arm follow
    press_at: float = 0.6           # hysteresis thresholds on the 0..1 analog
    release_at: float = 0.4
    scale: float = 1.0              # wrist displacement [m] per metre of controller displacement
    track_rotation: bool = True     # apply the controller's rotation since the press to the wrist
    origin: str = "world"           # world = controller displacement as is | head = displacement relative to the headset
    SOURCES = ("grip", "trigger")

    def __post_init__(self):
        if self.source not in self.SOURCES:
            raise ValueError(f"clutch.source must be one of {self.SOURCES}, got {self.source!r}")
        if self.origin not in ("world", "head"):
            raise ValueError(f"clutch.origin must be world|head, got {self.origin!r}")
        if not (0.0 <= self.release_at < self.press_at <= 1.0):
            raise ValueError("clutch thresholds need 0 <= release_at < press_at <= 1")
        if self.scale <= 0:
            raise ValueError("clutch.scale must be > 0")


@dataclass
class RetargetOutput:
    q: np.ndarray                                  # (14,) rad, arm_pos order
    valid: dict = field(default_factory=dict)      # side -> controller tracked this frame
    clutch: dict = field(default_factory=dict)     # side -> clutch held
    clamped: dict = field(default_factory=dict)    # side -> target was outside the reach sphere
    pos_err_m: dict = field(default_factory=dict)
    rot_err_rad: dict = field(default_factory=dict)
    calibrated: bool = False


class UpperBodyRetargeter:
    def __init__(self, ik: ArmIK, cfg: RetargetConfig | None = None, clutch: ClutchConfig | None = None):
        self.ik = ik
        self.cfg = cfg or RetargetConfig()
        self.clutch = clutch or ClutchConfig()
        self.calibrated = False
        self.yaw0 = 0.0
        self.yaw_source = "none"
        self.head0 = np.zeros(3)                 # headset position (world, ROS) at the last valid frame
        self._held = {s: True for s in SIDES}    # wrist target frozen (controller not tracked / clutch released)
        self._clutch_on = {s: False for s in SIDES}
        self._latch = {s: None for s in SIDES}   # (controller pos, controller rot, wrist pos, wrist rot) at the press

    # ---- heading calibration ---------------------------------------------------------------
    def calibrate(self, frame: XRFrame, use_controllers: bool = True) -> bool:
        """Fix the operator heading.  With ``use_controllers`` and both controllers tracked the
        heading comes from the controller pair (hands held side by side: right→left = body left),
        else from the headset yaw.  Positions are never used absolutely, so only the heading matters."""
        if not pose7_is_valid(frame.head):
            return False
        p, rot = unity_pose7_to_ros(frame.head)
        self.yaw_source = "head"
        self.yaw0 = yaw_of(rot)
        if use_controllers and pose7_is_valid(frame.ctrl_l) and pose7_is_valid(frame.ctrl_r):
            try:
                self.yaw0 = heading_from_controllers(unity_pose7_to_ros(frame.ctrl_l)[0], unity_pose7_to_ros(frame.ctrl_r)[0])
                self.yaw_source = "controllers"
            except ValueError:
                pass
        self.head0 = p
        self.calibrated = True
        self._latch = {s: None for s in SIDES}   # heading changed: re-latch relative motion
        return True

    def _operator_frame(self, frame: XRFrame):
        if pose7_is_valid(frame.head):
            self.head0 = unity_pose7_to_ros(frame.head)[0]
        return self.yaw0, self.head0

    # ---- clutch ----------------------------------------------------------------------------
    def clutch_states(self, frame: XRFrame) -> dict:
        """Per-side clutch state after applying this frame's analog values (hysteresis)."""
        analog = frame.grip if self.clutch.source == "grip" else frame.trig
        for i, side in enumerate(SIDES):
            a = float(analog[i])
            if self._clutch_on[side] and a < self.clutch.release_at:
                self._clutch_on[side] = False
            elif not self._clutch_on[side] and a > self.clutch.press_at:
                self._clutch_on[side] = True
        return dict(self._clutch_on)

    def release_all(self):
        """Forget the latches (e.g. after the robot's arms were moved by a mode change)."""
        self._latch = {s: None for s in SIDES}
        self._held = {s: True for s in SIDES}

    def _controller_heading_frame(self, pose7, yaw0: float, head: np.ndarray):
        """Controller (position, rotation) in the heading-aligned frame."""
        p_w, rot_w = unity_pose7_to_ros(pose7)
        r_inv = rot_z(-yaw0)
        origin = head if self.clutch.origin == "head" else np.zeros(3)
        rot = r_inv * rot_w
        p = r_inv.apply(p_w - origin) + rot.apply(self.cfg.controller_offset)
        return p, rot

    def relative_target_full(self, side: str, pose7, yaw0: float, head: np.ndarray):
        """(wrist SE3 target, clamped) for one arm; latches on the first call after a press."""
        p, rot = self._controller_heading_frame(pose7, yaw0, head)
        latch = self._latch[side]
        if latch is None:
            T0 = self.ik.wrist_pose_torso(side)
            latch = {"p": p, "rot": rot, "p0": T0.translation().copy(),
                     "rot0": R.from_matrix(np.asarray(T0.rotation().as_matrix(), float))}
            self._latch[side] = latch
        p_t = latch["p0"] + (p - latch["p"]) * self.clutch.scale
        sh = self.ik.shoulder_pos_torso[side]
        v = p_t - sh
        rmax = self.cfg.workspace_radius_ratio * self.ik.reach
        n = float(np.linalg.norm(v))
        clamped = n > rmax
        if clamped:
            p_t = sh + v * (rmax / n)
        rot_t = (rot * latch["rot"].inv()) * latch["rot0"] if self.clutch.track_rotation else latch["rot0"]
        return mink.SE3.from_matrix(se3_matrix(p_t, rot_t)), clamped

    # ---- main update -----------------------------------------------------------------------
    def update(self, frame: XRFrame, dt: float) -> RetargetOutput:
        if not self.calibrated:
            self.calibrate(frame, use_controllers=False)      # headset heading until the operator presses X
        yaw0, head = self._operator_frame(frame)
        clutch = self.clutch_states(frame)
        valid, clamped = {}, {}
        for side, pose7 in (("left", frame.ctrl_l), ("right", frame.ctrl_r)):
            ok = self.calibrated and pose7_is_valid(pose7)
            valid[side] = ok
            clamped[side] = False
            if ok and clutch[side]:
                target, clamped[side] = self.relative_target_full(side, pose7, yaw0, head)
                self.ik.set_target_torso(side, target)
                self._held[side] = False
            else:
                self._latch[side] = None                 # next press re-latches from wherever the wrist is
                if not self._held[side]:
                    # freeze the wrist where it is *once*; re-freezing every tick would let the
                    # posture prior drag the arm away with zero reported tracking error
                    self.ik.hold_target(side)
                    self._held[side] = True
        q = self.ik.step(dt)
        st = self.ik.status()
        return RetargetOutput(q=q, valid=valid, clutch=clutch, clamped=clamped,
                              pos_err_m=st.pos_err_m, rot_err_rad=st.rot_err_rad, calibrated=self.calibrated)
