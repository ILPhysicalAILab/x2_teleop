"""Joystick → walking velocity for the MC locomotion channel.

Left thumbstick = translation (push forward → forward, push left → left), right thumbstick
x = turning (push left → turn left / counter-clockwise).  The sticks are read as the SDK
returns them: ``(x, y)`` in −1..1 with x to the right and y up (verify with
``scripts/xr_record.py --probe`` and flip ``invert_*`` if a stick reads the other way).

Shaping: deadzone, square-law response (fine control near centre), per-axis speed limits well
below the MC's LOW speed mode bounds (forward −1.0..+0.8 m/s, lateral ±1.0 m/s, yaw ±1.0 rad/s),
and an acceleration limit so a flicked stick cannot step the reference.  The output is zero
exactly when both sticks rest inside the deadzone, which lets the MC return to stable
standing on its own (2 s of zero velocity).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class LocomotionConfig:
    enabled: bool = True
    source: str = "sdk_x2_teleop"        # MC input source name (registered with SetMcInputSource) and McLocomotionVelocity.source
    priority: int = 30                   # 20..39 = secondary-development range; the remote controller (80) always wins
    timeout_ms: int = 1000
    topic: str = "/aima/mc/locomotion/velocity"
    service: str = "/aimdk_5Fmsgs/srv/SetMcInputSource"
    walk_mode: str = "STAND_DEFAULT"     # MC action in which the sticks drive the robot (stand/locomotion are unified)
    deadzone: float = 0.15
    max_forward: float = 0.25            # m/s  (the x86 sim MC walked ~2.2× the commanded speed — verify on the robot first)
    max_backward: float = 0.2            # m/s
    max_lateral: float = 0.2             # m/s
    max_angular: float = 0.6             # rad/s
    accel: float = 0.5                   # m/s² (and rad/s²) limit on the commanded velocity
    invert_forward: bool = False
    invert_lateral: bool = False
    invert_angular: bool = False
    settle_s: float = 2.5                # zero velocity held this long before leaving walk mode (MC needs 2 s)

    def __post_init__(self):
        if not (0.0 <= self.deadzone < 1.0):
            raise ValueError("locomotion.deadzone must be in [0, 1)")
        for k in ("max_forward", "max_backward", "max_lateral", "max_angular", "accel", "settle_s"):
            if getattr(self, k) < 0:
                raise ValueError(f"locomotion.{k} must be >= 0")
        if self.max_forward > 0.8 or self.max_backward > 1.0 or self.max_lateral > 1.0 or self.max_angular > 1.0:
            raise ValueError("locomotion limits exceed the MC LOW speed-mode bounds (0.8 fwd / 1.0 back / 1.0 lat / 1.0 yaw)")
        if not self.source.startswith("sdk_"):
            raise ValueError("locomotion.source must use the vendor's sdk_ prefix")
        if not (20 <= self.priority <= 39):
            raise ValueError("locomotion.priority must stay in the secondary-development range 20..39 (remote controller = 80)")


def shape_axis(value: float, deadzone: float) -> float:
    """Deadzone + square law, sign preserved, output in −1..1."""
    v = float(np.clip(value, -1.0, 1.0))
    if abs(v) <= deadzone:
        return 0.0
    u = (abs(v) - deadzone) / (1.0 - deadzone)
    return float(np.sign(v) * u * u)


class JoystickLocomotion:
    """Stateful stick → (forward, lateral, angular) with acceleration limiting."""

    def __init__(self, cfg: LocomotionConfig | None = None):
        self.cfg = cfg or LocomotionConfig()
        self.cmd = np.zeros(3)             # forward, lateral, angular (what we last published)
        self.zero_since = 0.0              # seconds the command has been exactly zero

    def target(self, axis_l, axis_r) -> np.ndarray:
        """Unlimited target velocity from the raw stick values (no rate limiting)."""
        c = self.cfg
        fwd = shape_axis(axis_l[1], c.deadzone) * (-1.0 if c.invert_forward else 1.0)
        lat = -shape_axis(axis_l[0], c.deadzone) * (-1.0 if c.invert_lateral else 1.0)     # stick left (−x) → left (+lateral)
        ang = -shape_axis(axis_r[0], c.deadzone) * (-1.0 if c.invert_angular else 1.0)     # stick left (−x) → CCW (+yaw)
        return np.array([fwd * (c.max_forward if fwd >= 0 else c.max_backward), lat * c.max_lateral, ang * c.max_angular])

    def update(self, axis_l, axis_r, dt: float, enabled: bool = True) -> np.ndarray:
        tgt = self.target(axis_l, axis_r) if enabled else np.zeros(3)
        step = self.cfg.accel * max(dt, 0.0)
        self.cmd = self.cmd + np.clip(tgt - self.cmd, -step, step)
        self.cmd[np.abs(self.cmd) < 1e-6] = 0.0
        self.zero_since = self.zero_since + dt if not np.any(self.cmd) else 0.0
        return self.cmd.copy()

    def stop(self) -> np.ndarray:
        self.cmd[:] = 0.0
        return self.cmd.copy()

    @property
    def moving(self) -> bool:
        return bool(np.any(self.cmd))
