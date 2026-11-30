"""x2_teleop — PICO (XRoboToolkit) → AgiBot X2 Ultra teleoperation (arms, OmniHands, walking).

Pipeline (50 Hz):
    XRoboToolkit SDK (OpenXR frame)  →  xr_frames (→ ROS FLU)  →  upper_body_retarget (clutch + relative motion)
    →  arm_ik (mink, 14 arm DoF, self-collision limit)  →  command_guard (limits / rate / tracking)
    →  messages / mc_node  →  aimdk_msgs/UpperBodyCommandArray on /mc/upper_body_command (MC mode UPPERBODY_REMOTE_SPLIT)
    hand.py: index trigger → OmniHand joints or OmniPicker opening (hand_pos, type from GetHandType);  locomotion.py: thumbsticks → McLocomotionVelocity (walk mode)

Head joints are never commanded (head_yaw encoder is dead on this robot and the mode ignores
head_pos anyway).  Legs, waist and balance stay with the vendor motion controller (MC).
"""

__version__ = "0.3.0"
