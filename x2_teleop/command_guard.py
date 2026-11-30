"""Last line of defence before a joint target leaves the PC.

Independent of the IK: clamps to joint ranges, limits the per-tick change, holds the previous
command while the XR stream is stale or the operator is disengaged, ramps in smoothly when
(re)engaging, and freezes when the measured arm lags the command by too much.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass
class GuardConfig:
    lower: np.ndarray
    upper: np.ndarray
    max_joint_vel: float = 3.0       # rad/s per joint, applied to the published command
    max_tracking_err: float = 0.8    # rad; hold when |cmd - measured| exceeds this
    stale_timeout_s: float = 0.3     # XR timestamp unchanged longer than this → hold
    ramp_s: float = 2.0              # blend duration from held command into live targets


class CommandGuard:
    HOLD_REASONS = ("DISENGAGED", "STALE_XR", "RESYNC", "NO_TARGET")

    def __init__(self, cfg: GuardConfig):
        self.cfg = cfg
        self.last_cmd: Optional[np.ndarray] = None
        self.engaged = False
        self._ramp_t = 0.0
        self._ramp_from: Optional[np.ndarray] = None
        self._last_xr_t_ns: Optional[int] = None
        self._xr_stale_since: float = 0.0

    def reset(self, q_start):
        self.last_cmd = np.clip(np.asarray(q_start, float), self.cfg.lower, self.cfg.upper)
        self._ramp_t = 0.0
        self._ramp_from = None

    def set_engaged(self, engaged: bool):
        if engaged and not self.engaged:
            self._ramp_t = 0.0
            self._ramp_from = None if self.last_cmd is None else self.last_cmd.copy()
        self.engaged = engaged

    def xr_fresh(self, xr_t_ns: int, now: float) -> bool:
        if self._last_xr_t_ns is None or xr_t_ns != self._last_xr_t_ns:
            self._last_xr_t_ns = xr_t_ns
            self._xr_stale_since = now
            return True
        return (now - self._xr_stale_since) < self.cfg.stale_timeout_s

    def filter(self, q_des, dt: float, q_meas=None, fresh: bool = True) -> tuple[np.ndarray, str]:
        """Return (command, status). status is 'OK', 'RAMP' or one of HOLD_REASONS.

        RESYNC re-bases the command on the measured pose when the arm is further than
        ``max_tracking_err`` from the last command, then ramps in again.
        """
        if self.last_cmd is None:
            raise RuntimeError("CommandGuard.reset() must be called with the measured arm pose first")
        c = self.cfg
        if q_des is None:
            return self.last_cmd.copy(), "NO_TARGET"
        if not self.engaged:
            return self.last_cmd.copy(), "DISENGAGED"
        if not fresh:
            return self.last_cmd.copy(), "STALE_XR"
        if q_meas is not None:
            q_meas = np.clip(np.asarray(q_meas, float), c.lower, c.upper)
            err = np.max(np.abs(self.last_cmd - q_meas))
            if err > c.max_tracking_err:
                # The arm is far from what we last asked for (MC moved it during a mode change, or
                # it cannot follow).  Re-base on the measured pose and ramp in again from there —
                # commanding "where you are" is the safe recovery, holding a stale target is not.
                self.last_cmd = q_meas.copy()
                self._ramp_t = 0.0
                self._ramp_from = q_meas.copy()
                return self.last_cmd.copy(), "RESYNC"

        q = np.clip(np.asarray(q_des, float), c.lower, c.upper)
        status = "OK"
        if self._ramp_from is not None and self._ramp_t < c.ramp_s:
            self._ramp_t += dt
            a = min(1.0, self._ramp_t / c.ramp_s)
            a = 0.5 - 0.5 * np.cos(np.pi * a)          # cosine ease-in/out
            q = (1 - a) * self._ramp_from + a * q
            status = "RAMP"
        step = c.max_joint_vel * dt
        q = self.last_cmd + np.clip(q - self.last_cmd, -step, step)
        self.last_cmd = q
        return q.copy(), status
