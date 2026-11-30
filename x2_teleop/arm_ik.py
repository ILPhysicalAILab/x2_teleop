"""Differential IK for the two X2 arms (14 DoF) with mink.

The IK model is derived at run time from the X2 MJCF (``assets/x2_ultra/x2_ultra_ik.xml``, built from the
public AgiBot model) by deleting every joint except the 14 arm joints, plus actuators/sensors/keys
that would reference them.  The result is a fixed-base model whose joint order is exactly the
``UpperBodyCommandArray.arm_pos`` order (left 7 then right 7, shoulder_pitch → wrist_roll), so
``configuration.q`` can be published as is.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import mink
import mujoco
import numpy as np

SIDES = ("left", "right")
ARM_JOINT_SUFFIXES = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                      "wrist_yaw", "wrist_pitch", "wrist_roll")
ARM_JOINT_NAMES = [f"{s}_{n}_joint" for s in SIDES for n in ARM_JOINT_SUFFIXES]
WRIST_BODY = {"left": "left_wrist_roll_link", "right": "right_wrist_roll_link"}
SHOULDER_BODY = {"left": "left_shoulder_pitch_link", "right": "right_shoulder_pitch_link"}
ELBOW_BODY = {"left": "left_elbow_link", "right": "right_elbow_link"}   # forearm link; its origin is the elbow joint
TORSO_BODY = "torso_link"
# Bodies used for self-collision avoidance.  Shoulder pitch/roll links are left out: they sit
# permanently close to the torso and would make the QP infeasible.
ARM_COLLISION_BODIES = {
    s: [f"{s}_shoulder_yaw_link", f"{s}_elbow_link", f"{s}_wrist_yaw_link",
        f"{s}_wrist_pitch_link", f"{s}_wrist_roll_link"] for s in SIDES
}
TORSO_COLLISION_BODIES = ["pelvis", "waist_yaw_link", "waist_pitch_link", TORSO_BODY,
                          "head_yaw_link", "head_pitch_link"]
# Arm pose the vendor MC holds while standing (its STAND_DEFAULT echo); used as IK posture prior.
VENDOR_STAND_ARM_POSE = np.array([0.4, 0.0, 0.0, -1.2, 0.0, 0.0, 0.0] * 2)


def build_arm_model(xml_path: Path) -> mujoco.MjModel:
    """Reduce the full X2 MJCF to a fixed-base 14-DoF arm model."""
    spec = mujoco.MjSpec.from_file(str(xml_path))
    for a in list(spec.actuators):
        spec.delete(a)
    for s in list(spec.sensors):
        spec.delete(s)
    for k in list(spec.keys):
        spec.delete(k)
    for e in list(spec.equalities):          # hand finger couplings reference joints removed below
        spec.delete(e)
    for j in list(spec.joints):
        if j.name not in ARM_JOINT_NAMES:
            spec.delete(j)
    model = spec.compile()
    names = [model.joint(i).name for i in range(model.njnt)]
    if names != ARM_JOINT_NAMES:
        raise RuntimeError(f"unexpected arm joint order in {xml_path}: {names}")
    if model.nq != 14 or model.nv != 14:
        raise RuntimeError(f"reduced model has nq={model.nq}, nv={model.nv}; expected 14")
    return model


def _collision_geoms(model: mujoco.MjModel, bodies) -> list[int]:
    ids = []
    for b in bodies:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, b)
        if bid < 0:
            continue
        for g in range(model.ngeom):
            if model.geom_bodyid[g] == bid and (model.geom_contype[g] or model.geom_conaffinity[g]):
                ids.append(g)
    return ids


@dataclass
class ArmIKConfig:
    position_cost: float = 1.0
    orientation_cost: float = 0.2
    posture_cost: float = 0.01   # weak prior; 0.05 already shifts a frozen wrist by ~2 cm
    posture_target: Optional[np.ndarray] = None   # 14, defaults to VENDOR_STAND_ARM_POSE
    limit_margin: float = 0.03                     # rad kept away from joint range ends
    max_joint_vel: float = 3.0                     # rad/s, per joint
    collision_avoidance: bool = True
    min_collision_dist: float = 0.02               # m
    collision_detection_dist: float = 0.06         # m
    solver: str = "daqp"
    damping: float = 1e-3
    lm_damping: float = 1.0


@dataclass
class ArmIKStatus:
    pos_err_m: dict = field(default_factory=dict)   # side -> metres
    rot_err_rad: dict = field(default_factory=dict)  # side -> radians


class ArmIK:
    def __init__(self, xml_path: Path, cfg: ArmIKConfig | None = None):
        self.cfg = cfg or ArmIKConfig()
        self.model = build_arm_model(Path(xml_path))
        self.configuration = mink.Configuration(self.model)
        self.data = self.configuration.data

        c = self.cfg
        self.frame_tasks = {
            s: mink.FrameTask(WRIST_BODY[s], "body", position_cost=c.position_cost,
                              orientation_cost=c.orientation_cost, lm_damping=c.lm_damping)
            for s in SIDES
        }
        self.posture_task = mink.PostureTask(self.model, cost=c.posture_cost)
        target = VENDOR_STAND_ARM_POSE if c.posture_target is None else np.asarray(c.posture_target, float)
        self.posture_task.set_target(target)
        self.tasks = [self.frame_tasks["left"], self.frame_tasks["right"], self.posture_task]

        self.limits = [
            mink.ConfigurationLimit(self.model, min_distance_from_limits=c.limit_margin),
            mink.VelocityLimit(self.model, {n: c.max_joint_vel for n in ARM_JOINT_NAMES}),
        ]
        if c.collision_avoidance:
            torso = _collision_geoms(self.model, TORSO_COLLISION_BODIES)
            arms = {s: _collision_geoms(self.model, ARM_COLLISION_BODIES[s]) for s in SIDES}
            pairs = [(arms["left"], torso), (arms["right"], torso), (arms["left"], arms["right"])]
            pairs = [p for p in pairs if p[0] and p[1]]
            if pairs:
                self.limits.append(mink.CollisionAvoidanceLimit(
                    self.model, geom_pairs=pairs,
                    minimum_distance_from_collisions=c.min_collision_dist,
                    collision_detection_distance=c.collision_detection_dist))

        # Fixed torso pose of the reduced model (no waist/leg joints remain).
        self.T_world_torso = self.configuration.get_transform_frame_to_world(TORSO_BODY, "body")
        self.T_torso_world = self.T_world_torso.inverse()
        self.shoulder_pos_torso = {
            s: (self.T_torso_world @ self.configuration.get_transform_frame_to_world(SHOULDER_BODY[s], "body")).translation()
            for s in SIDES
        }
        self.shoulder_center_torso = 0.5 * (self.shoulder_pos_torso["left"] + self.shoulder_pos_torso["right"])
        wrist0 = {s: self.wrist_pose_torso(s).translation() for s in SIDES}
        self.reach = float(np.mean([np.linalg.norm(wrist0[s] - self.shoulder_pos_torso[s]) for s in SIDES]))
        elbow0 = {s: (self.T_torso_world @ self.configuration.get_transform_frame_to_world(ELBOW_BODY[s], "body")).translation()
                  for s in SIDES}
        self.upper_arm_len = float(np.mean([np.linalg.norm(elbow0[s] - self.shoulder_pos_torso[s]) for s in SIDES]))
        self.forearm_len = float(np.mean([np.linalg.norm(wrist0[s] - elbow0[s]) for s in SIDES]))
        self.lower = self.model.jnt_range[:, 0].copy()
        self.upper = self.model.jnt_range[:, 1].copy()
        self.hold_targets()

    # ---- state -----------------------------------------------------------------------------
    @property
    def q(self) -> np.ndarray:
        return self.configuration.q.copy()

    def set_q(self, q):
        q = np.clip(np.asarray(q, float), self.lower, self.upper)
        self.configuration.update(q)

    def wrist_pose_torso(self, side: str) -> mink.SE3:
        return self.T_torso_world @ self.configuration.get_transform_frame_to_world(WRIST_BODY[side], "body")

    # ---- targets ---------------------------------------------------------------------------
    def set_target_torso(self, side: str, T_torso_wrist: mink.SE3):
        """Wrist target in the torso frame."""
        self.frame_tasks[side].set_target(self.T_world_torso @ T_torso_wrist)

    def hold_target(self, side: str):
        self.frame_tasks[side].set_target_from_configuration(self.configuration)

    def hold_targets(self):
        for s in SIDES:
            self.hold_target(s)

    # ---- solve -----------------------------------------------------------------------------
    def step(self, dt: float) -> np.ndarray:
        vel = mink.solve_ik(self.configuration, self.tasks, dt, self.cfg.solver,
                            damping=self.cfg.damping, limits=self.limits)
        self.configuration.integrate_inplace(vel, dt)
        return self.q

    def status(self) -> ArmIKStatus:
        st = ArmIKStatus()
        for s in SIDES:
            e = self.frame_tasks[s].compute_error(self.configuration)
            st.pos_err_m[s] = float(np.linalg.norm(e[:3]))
            st.rot_err_rad[s] = float(np.linalg.norm(e[3:]))
        return st
