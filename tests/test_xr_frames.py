import math

import numpy as np
from scipy.spatial.transform import Rotation as R

from x2_teleop.xr_frames import (M_XR2ROS, pose7_is_valid, rot_z, unity_pose7_to_ros, unity_pos_to_ros,
                                 unity_quat_to_ros, yaw_of)


def test_axes_map_to_flu():
    assert np.allclose(unity_pos_to_ros([0, 0, -1]), [1, 0, 0])     # XR forward (-z) → ROS forward
    assert np.allclose(unity_pos_to_ros([1, 0, 0]), [0, -1, 0])     # XR right (+x) → ROS right (-y)
    assert np.allclose(unity_pos_to_ros([0, 1, 0]), [0, 0, 1])      # XR up → ROS up
    assert np.isclose(np.linalg.det(M_XR2ROS), 1.0)                 # proper rotation, no handedness flip


def test_xr_yaw_plus90_turns_forward_to_left():
    # right-handed +90° about +y: forward (-z) → (-1,0,0) = XR left → ROS +y (left), i.e. ROS yaw +90°
    q = R.from_rotvec([0, math.pi / 2, 0]).as_quat()
    rot = unity_quat_to_ros(q)
    assert np.isclose(np.linalg.det(rot.as_matrix()), 1.0)
    assert np.allclose(rot.apply([1, 0, 0]), [0, 1, 0], atol=1e-9)
    assert np.isclose(yaw_of(rot), math.pi / 2)


def test_xr_pitch_up_tilts_ros_forward_up():
    # +30° about XR +x takes forward (-z) towards +y (up): ROS forward must gain +z.
    q = R.from_rotvec([math.pi / 6, 0, 0]).as_quat()
    rot = unity_quat_to_ros(q)
    f = rot.apply([1, 0, 0])
    assert f[2] > 0.49 and np.isclose(f[1], 0.0, atol=1e-9)


def test_recorded_pose_geometry_is_consistent():
    # From the calibration recordings (XR frame, relative to headset):
    # arms straight forward → controllers at z ≈ -0.53; T-pose → x ≈ ±0.71; arms down → y ≈ -0.8.
    fwd = unity_pos_to_ros([0.0, -0.26, -0.53])
    tpose_left = unity_pos_to_ros([-0.708, -0.21, 0.0])
    down = unity_pos_to_ros([0.2, -0.8, 0.0])
    assert fwd[0] > 0.5 and abs(fwd[1]) < 1e-9          # in front
    assert tpose_left[1] > 0.7                           # operator's left = ROS +y
    assert down[2] < -0.7                                # below


def test_pose7_validity_and_roundtrip():
    assert not pose7_is_valid(np.zeros(7))
    assert not pose7_is_valid([float("nan")] * 7)
    pose = np.array([0.3, 1.6, -0.2, 0.0, 0.0, 0.0, 1.0])
    assert pose7_is_valid(pose)
    p, rot = unity_pose7_to_ros(pose)
    assert np.allclose(p, [0.2, -0.3, 1.6])
    assert np.allclose(rot.as_matrix(), np.eye(3))
    assert np.allclose(rot_z(0.3).apply([1, 0, 0]), [math.cos(0.3), math.sin(0.3), 0])
