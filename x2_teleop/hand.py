"""End-effector grip/release from a controller analog: OmniHand 2025 "O10" or OmniPicker gripper.

The operator only needs "grip / release": the index trigger (``HandConfig.source``) is thresholded
with hysteresis — ``mode: toggle`` (default) closes on one pull and holds until the next pull, ``binary``
holds only while pulled — and the resulting 0..1 grip is slewed so the hand closes/opens smoothly.
What the grip becomes on the wire depends on the mounted end effector (``HandConfig.type``, ``auto`` =
ask the robot with ``GetHandType`` at start):

* **OmniHand** (HandType 1): the grip interpolates between an open and a closed 10-joint posture per hand
  → ``UpperBodyCommandArray.hand_pos`` with ``hand_sub_mode`` 2 (20 values, left 10 then right 10, rad).
* **OmniPicker** (HandType 2, "CLAW"): the grip interpolates between ``picker_open`` and ``picker_closed``
  → ``hand_sub_mode`` 1 (HAND_CLAW_OPEN_CLOSE) with two values, left then right.  The vendor HAL example
  uses 1.0 = fully open, 0.0 = fully closed.

The robot's HAL drives the hands on the wrist ports; this module only produces the ``hand_pos`` payload.

Joint vectors
-------------
Order, limits and left/right sign convention come from the agillink OmniHand SDK
(``doc/en/API_PYTHON_O10.md``, joint angle I/O tables).  The default open / closed postures are
the vendor MC's own ``GraspOpen`` / ``GraspFullHandHold`` entries
(``mc_param/.../remote_controller_config/omnihand_config.yaml``, right-hand sign), mirrored for
the left hand and clamped to the SDK limits.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

HAND_SUB_MODE = 2                       # UpperBodyCommandArray.HAND_DEXTEROUS_JOINT: OmniHand joint targets
HAND_SUB_MODE_OMNIHAND = 2
HAND_SUB_MODE_PICKER = 1                # UpperBodyCommandArray.HAND_CLAW_OPEN_CLOSE: gripper opening per hand
# aimdk_msgs/HandType values (GetHandType service, HandStateArray.*_hand_type)
HAND_TYPE_NONE, HAND_TYPE_OMNIHAND, HAND_TYPE_OMNIPICKER, HAND_TYPE_ERROR = 0, 1, 2, 255
HAND_TYPE_NAMES = {0: "none", 1: "OmniHand", 2: "OmniPicker", 3: "Leisai", 4: "Lite S", 255: "error"}
HAND_KINDS = ("auto", "omnihand", "omnipicker")
KIND_BY_TYPE = {HAND_TYPE_OMNIHAND: "omnihand", HAND_TYPE_OMNIPICKER: "omnipicker"}
# Active-joint index order (SDK joint_motor_index 1..10, AimDK HandCommand[] order, HAL/MC/sim names)
OMNIHAND_JOINT_ORDER = ("thumb_roll", "thumb_abad", "thumb_mcp", "index_abad", "index_pip",
                        "middle_pip", "ring_abad", "ring_pip", "pinky_abad", "pinky_pip")
OMNIHAND_SIDE_PREFIX = {"left": "L", "right": "R"}
# Joints whose sign flips between the hands (SDK left table = -right table for these)
OMNIHAND_MIRROR = np.array([-1, -1, -1, -1, 1, 1, -1, 1, -1, 1], dtype=float)
# Active joint limits [rad], right hand (SDK O10 table); left = mirrored
_R_LOWER = np.array([-0.03, -1.64, 0.00, -0.16, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00])
_R_UPPER = np.array([1.12, 0.05, 0.84, 0.00, 1.48, 1.48, 0.17, 1.48, 0.19, 1.48])
OMNIHAND_LIMITS = {
    "right": (_R_LOWER, _R_UPPER),
    "left": (np.minimum(_R_LOWER * OMNIHAND_MIRROR, _R_UPPER * OMNIHAND_MIRROR),
             np.maximum(_R_LOWER * OMNIHAND_MIRROR, _R_UPPER * OMNIHAND_MIRROR)),
}
# Vendor MC grasp postures (right-hand sign).  Open: relaxed flat hand, thumb rotated out of the
# palm; closed: "full hand hold" power grasp.  pip values of 1.57 exceed the SDK limit 1.48 → clamped.
OMNIHAND_GRASP_OPEN_RIGHT = [0.00, -1.57, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00]
OMNIHAND_GRASP_CLOSED_RIGHT = [0.28, -1.57, 0.86, -0.21, 1.57, 1.57, 0.10, 1.57, 0.17, 1.57]


def mirror_omnihand(values_right) -> list:
    """Right-hand joint vector → the same posture on the left hand."""
    return [float(v) for v in np.asarray(values_right, float) * OMNIHAND_MIRROR]


def clamp_omnihand(side: str, values) -> np.ndarray:
    lo, hi = OMNIHAND_LIMITS[side]
    v = np.asarray(values, float)
    if v.shape != (10,):
        raise ValueError(f"OmniHand joint vector must have 10 values, got {v.shape}")
    return np.clip(v, lo, hi)


def omnihand_joint_names(side: str) -> list:
    p = OMNIHAND_SIDE_PREFIX[side]
    return [f"{p}_{j}_joint" for j in OMNIHAND_JOINT_ORDER]


def _default_open():
    return {"left": mirror_omnihand(OMNIHAND_GRASP_OPEN_RIGHT), "right": list(OMNIHAND_GRASP_OPEN_RIGHT)}


def _default_closed():
    return {"left": mirror_omnihand(OMNIHAND_GRASP_CLOSED_RIGHT), "right": list(OMNIHAND_GRASP_CLOSED_RIGHT)}


@dataclass
class HandConfig:
    enabled: bool = True
    type: str = "auto"                  # auto (GetHandType at start) | omnihand | omnipicker
    fallback_type: str = "omnihand"     # used when 'auto' gets no answer from GetHandType
    source: str = "trigger"             # trigger | grip  (controller analog that drives the hand)
    mode: str = "toggle"                # toggle: one pull closes and holds, the next opens | binary: closed while held | analog
    close_at: float = 0.6               # binary thresholds with hysteresis
    open_at: float = 0.4
    slew_per_s: float = 3.0             # max change of the 0..1 grip per second (1/3 s full travel)
    omnihand_open: dict = field(default_factory=_default_open)
    omnihand_closed: dict = field(default_factory=_default_closed)
    picker_open: float = 1.0            # OmniPicker hand_pos at grip 0 (vendor HAL example: 1.0 = fully open)
    picker_closed: float = 0.0          # OmniPicker hand_pos at grip 1 (0.0 = fully closed)
    closed_scale: float = 1.0           # fraction of the way from open to closed at grip 1.0

    def __post_init__(self):
        if self.source not in ("trigger", "grip"):
            raise ValueError(f"hand.source must be trigger|grip, got {self.source!r}")
        if self.mode not in ("toggle", "binary", "analog"):
            raise ValueError(f"hand.mode must be toggle|binary|analog, got {self.mode!r}")
        if self.type not in HAND_KINDS:
            raise ValueError(f"hand.type must be one of {HAND_KINDS}, got {self.type!r}")
        if self.fallback_type not in HAND_KINDS[1:]:
            raise ValueError(f"hand.fallback_type must be omnihand|omnipicker, got {self.fallback_type!r}")
        if not (0.0 <= self.open_at < self.close_at <= 1.0):
            raise ValueError("hand thresholds need 0 <= open_at < close_at <= 1")
        for k in ("picker_open", "picker_closed"):
            if not (0.0 <= float(getattr(self, k)) <= 1.0):
                raise ValueError(f"hand.{k} must be in 0..1")


class HandController:
    """Per-side grip state: analog → (hysteresis) → slew-limited 0..1 (1 = closed) → hand_pos for the mounted end effector."""

    def __init__(self, cfg: HandConfig | None = None):
        self.cfg = cfg or HandConfig()
        self.kind = self.cfg.type           # auto | omnihand | omnipicker | none (resolved at start, see resolve())
        self.detected = None                # (left HandType, right HandType) reported by the robot, when queried
        self.grip = {"left": 0.0, "right": 0.0}
        self.target = {"left": 0.0, "right": 0.0}
        self._closed = {"left": False, "right": False}
        self._armed = {"left": True, "right": True}     # toggle: trigger released since the last pull
        for side in ("left", "right"):          # fail early on a bad config vector
            clamp_omnihand(side, self.cfg.omnihand_open[side])
            clamp_omnihand(side, self.cfg.omnihand_closed[side])

    # ---- end-effector type -----------------------------------------------------------------
    def resolve(self, left_type, right_type) -> str | None:
        """Decide the end effector from the robot's HandType answer (``None`` when the query failed).

        Returns the resolved kind (``omnihand`` / ``omnipicker``), ``"none"`` when the robot reports no usable
        hand (hand commands are then disabled for the session), or ``None`` when ``type: auto`` could not be
        resolved because there was no answer — the caller then picks ``use_fallback()``.  An explicit
        ``hand.type`` always wins; the detected types are kept in ``self.detected`` for the log.
        """
        self.detected = None if left_type is None and right_type is None else (left_type, right_type)
        if self.cfg.type != "auto":
            self.kind = self.cfg.type
            return self.kind
        if self.detected is None:
            return None
        kinds = {KIND_BY_TYPE.get(int(t)) for t in self.detected} - {None}
        if not kinds:
            self.kind = "none"
            return "none"
        self.kind = "omnihand" if "omnihand" in kinds else "omnipicker"
        return self.kind

    def use_fallback(self) -> str:
        self.kind = self.cfg.fallback_type
        return self.kind

    def describe(self) -> str:
        det = "" if self.detected is None else " (robot reports L %s / R %s)" % tuple(HAND_TYPE_NAMES.get(int(t), t) for t in self.detected)
        if not self.cfg.enabled:
            return "hand disabled" + det
        if self.kind == "none":
            return "no usable hand detected — hand commands off" + det
        if self.kind == "auto":
            return "hand type not resolved yet" + det
        mode = HAND_SUB_MODE_OMNIHAND if self.kind == "omnihand" else HAND_SUB_MODE_PICKER
        return f"{HAND_TYPE_NAMES[1] if self.kind == 'omnihand' else HAND_TYPE_NAMES[2]} → hand_sub_mode {mode}{det}"

    # ---- grip ------------------------------------------------------------------------------
    def analog(self, frame) -> tuple:
        a = frame.grip if self.cfg.source == "grip" else frame.trig
        return float(a[0]), float(a[1])

    def update(self, analog_left: float, analog_right: float, dt: float) -> dict:
        for side, a in (("left", float(analog_left)), ("right", float(analog_right))):
            a = float(np.clip(a, 0.0, 1.0))
            if self.cfg.mode == "binary":                       # closed while the trigger is held
                if self._closed[side] and a < self.cfg.open_at:
                    self._closed[side] = False
                elif not self._closed[side] and a > self.cfg.close_at:
                    self._closed[side] = True
                self.target[side] = 1.0 if self._closed[side] else 0.0
            elif self.cfg.mode == "toggle":                     # one pull closes and holds, the next pull opens
                if not self._armed[side] and a < self.cfg.open_at:
                    self._armed[side] = True                    # released → ready for the next pull
                elif self._armed[side] and a > self.cfg.close_at:
                    self._armed[side] = False
                    self._closed[side] = not self._closed[side]
                self.target[side] = 1.0 if self._closed[side] else 0.0
            else:
                self.target[side] = a
            step = self.cfg.slew_per_s * dt
            self.grip[side] += float(np.clip(self.target[side] - self.grip[side], -step, step))
        return dict(self.grip)

    # ---- wire format -----------------------------------------------------------------------
    def omnihand_joints(self, side: str) -> list:
        """10 active joint targets [rad] for ``side`` at the current grip, inside the SDK limits."""
        o = clamp_omnihand(side, self.cfg.omnihand_open[side])
        c = clamp_omnihand(side, self.cfg.omnihand_closed[side])
        v = o + (c - o) * (self.grip[side] * float(self.cfg.closed_scale))
        return [float(x) for x in clamp_omnihand(side, v)]

    def picker_value(self, side: str) -> float:
        """OmniPicker opening for ``side``: picker_open at grip 0 → picker_closed at grip 1 (× closed_scale)."""
        o, c = float(self.cfg.picker_open), float(self.cfg.picker_closed)
        return float(np.clip(o + (c - o) * (self.grip[side] * float(self.cfg.closed_scale)), 0.0, 1.0))

    def urs_hand_pos(self) -> list:
        """``UpperBodyCommandArray.hand_pos`` for the resolved end effector (20 rad OmniHand / 2 values OmniPicker), [] when off."""
        mode = self.hand_sub_mode
        if mode == HAND_SUB_MODE_OMNIHAND:
            return self.omnihand_joints("left") + self.omnihand_joints("right")
        if mode == HAND_SUB_MODE_PICKER:
            return [self.picker_value("left"), self.picker_value("right")]
        return []

    @property
    def hand_sub_mode(self) -> int:
        if not self.cfg.enabled:
            return 0
        return {"omnihand": HAND_SUB_MODE_OMNIHAND, "omnipicker": HAND_SUB_MODE_PICKER}.get(self.kind, 0)
