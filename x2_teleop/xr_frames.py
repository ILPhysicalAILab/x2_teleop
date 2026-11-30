"""Coordinate conventions between XRoboToolkit (PICO) and ROS / X2.

XRoboToolkit delivers every pose as a 7-vector ``[x, y, z, qx, qy, qz, qw]`` in metres.  The frame
is **right-handed, x right, y up, z backward** (the OpenXR convention; forward is -z).  This was
verified with three recorded calibration poses: arms straight forward gave
controller offsets of -0.53 m in z, a T-pose gave ±0.71 m in x, and arms hanging gave -0.8 m in y.
(The first version of this module assumed Unity's left-handed +z-forward frame, which mirrored
forward/backward and sent every target behind the robot's shoulders.)

ROS 2 and the X2 model use a right-handed FLU frame: x forward, y left, z up.  The change of
basis is ``p_ros = M @ p_xr`` with ``M = [[0,0,-1],[-1,0,0],[0,1,0]]`` (x_ros = -z_xr, y_ros = -x_xr,
z_ros = y_xr).  ``M`` is a proper rotation (det +1), so a rotation converts by conjugation:
``R_ros = M @ R_xr @ M.T``.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.spatial.transform import Rotation as R

M_XR2ROS = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
M_U2R = M_XR2ROS   # legacy name


def pose7_is_valid(pose7) -> bool:
    """A pose is valid when it is finite and its quaternion has unit norm.

    XRoboToolkit reports an all-zero 7-vector for a device that is not tracked (e.g. controllers
    that are switched off), so a zero quaternion means "no data".
    """
    p = np.asarray(pose7, dtype=float)
    if p.shape != (7,) or not np.all(np.isfinite(p)):
        return False
    return abs(float(np.linalg.norm(p[3:7])) - 1.0) < 0.05


def unity_pos_to_ros(p) -> np.ndarray:
    return M_XR2ROS @ np.asarray(p, dtype=float)


def unity_quat_to_ros(q_xyzw) -> R:
    r_xr = R.from_quat(np.asarray(q_xyzw, dtype=float)).as_matrix()
    return R.from_matrix(M_XR2ROS @ r_xr @ M_XR2ROS.T)


def unity_pose7_to_ros(pose7) -> tuple[np.ndarray, R]:
    """Return (position[3], Rotation) in ROS FLU for an XRoboToolkit ``[x,y,z,qx,qy,qz,qw]`` pose."""
    p = np.asarray(pose7, dtype=float)
    return unity_pos_to_ros(p[:3]), unity_quat_to_ros(p[3:7])


# clearer aliases
xr_pos_to_ros = unity_pos_to_ros
xr_quat_to_ros = unity_quat_to_ros
xr_pose7_to_ros = unity_pose7_to_ros


def yaw_of(rot: R) -> float:
    """Heading of the rotated +x axis projected on the ground plane (rad)."""
    f = rot.apply([1.0, 0.0, 0.0])
    return math.atan2(f[1], f[0])


def rot_z(yaw: float) -> R:
    return R.from_rotvec([0.0, 0.0, yaw])


def heading_from_controllers(p_left, p_right) -> float:
    """Body heading (rad, ROS frame) from the two controller positions held side by side.

    The headset yaw is a poor body reference: the operator looks around while the shoulders stay
    put.  With both hands in front (or out to the sides) the right→left vector is the body's
    lateral (+y) axis, so forward is that vector turned -90° about z.
    """
    lat = np.asarray(p_left, float)[:2] - np.asarray(p_right, float)[:2]
    if np.linalg.norm(lat) < 0.05:
        raise ValueError("controllers too close together to define a heading")
    return math.atan2(lat[1], lat[0]) - math.pi / 2.0


def se3_matrix(pos, rot: R) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rot.as_matrix()
    t[:3, 3] = np.asarray(pos, dtype=float)
    return t
