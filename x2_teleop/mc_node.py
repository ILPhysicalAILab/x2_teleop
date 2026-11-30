"""ROS 2 I/O of the teleop node (import only with ROS 2 + aimdk_msgs sourced).

Subscriptions: HAL arm joint state, MC common state, torso IMU, odometry, HDS alert codes (and the HAL
hand state for the GUI monitor).  Services: ``SetMcAction`` (mode switch, with the cross-host retry
pattern of the vendor examples), ``SetMcInputSource`` (locomotion input source), ``GetCurrentInputSource``
and ``GetHandType`` (read-only queries).  Publishers: ``UpperBodyCommandArray``, ``McLocomotionVelocity``.
"""
from __future__ import annotations

import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from aimdk_msgs.msg import (AlertCodeArray, CommonState, JointStateArray, McActionCommand, McCommonState, McInputAction,
                            McLocomotionVelocity, MessageHeader, RequestHeader, UpperBodyCommandArray)
from aimdk_msgs.srv import GetCurrentInputSource, GetHandType, SetMcAction, SetMcInputSource

from .arm_ik import ARM_JOINT_NAMES
from .messages import build_command_msg, build_locomotion_msg

BEST_EFFORT = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
HAND_STATE_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            history=HistoryPolicy.KEEP_LAST, depth=1)
RELIABLE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                      history=HistoryPolicy.KEEP_LAST, depth=10)
MC_RUNNING = 100


def mc_in_action(mc_action, mc_status, age_s: float, action_desc: str, max_age_s: float = 2.0) -> bool:
    """True when the MC already reports ``action_desc`` RUNNING in a fresh state message.

    Requesting the mode the MC is already in is refused by the MC ("current action is playing",
    code 9), so the node skips the request in that case.
    """
    return mc_action == action_desc and mc_status == MC_RUNNING and age_s <= max_age_s


def refusal_hint(message: str, alert_codes) -> str | None:
    """Operator hint for a refused ``SetMcAction``; None when the refusal is not a safety-level one.

    The MC answers "Secure level is N, can not set action: ..." while the robot's health system (HDS)
    holds an H2-Critical alert whose handling plan disables the upper body — joint overload, undervoltage,
    arm CAN bus off.  The vendor app shows the alert text; the codes come from ``/aima/hds/alert_code_list``.
    Only a robot reboot clears the level, and the alert returns if its cause is still there.
    """
    if "secure level" not in (message or "").lower():
        return None
    codes = ", ".join(sorted(alert_codes)) if alert_codes else "no alert codes received yet"
    return (f"MC refused the mode switch: robot safety level raised by an active HDS alert ({codes}) — read the alert in "
            "the AgiBot app; H2-Critical alerts (joint overload / undervoltage / arm CAN bus off) need a robot reboot, and "
            "they come back while their cause remains")


def wait_for_joint_states(node, topics: dict, discovery_wait_s: float, state_wait_s: float, log, spin=None,
                          clock=time.time) -> bool:
    """Block until every group in ``topics`` ({group: HAL state topic}) has a measured joint state.

    Two budgets, because DDS discovery over Wi-Fi can take 10–20 s on a slow access point while the
    data itself then arrives within milliseconds: ``discovery_wait_s`` until a publisher is seen on
    every topic, then ``state_wait_s`` for the first message of each group.  Progress is logged every
    5 s while discovery is pending; the reason is logged on failure.  ``spin``/``clock`` are
    injectable for tests (default: ``rclpy.spin_once(node, 0.05)`` / wall clock).
    """
    spin = spin or (lambda: rclpy.spin_once(node, timeout_sec=0.05))
    t0 = clock()
    discovered_at = None
    next_log = t0 + 5.0
    while True:
        pending = [g for g in topics if node.meas_t[g] == 0.0]
        if not pending:
            return True
        now = clock()
        if discovered_at is None:
            missing = [g for g in topics if node.count_publishers(topics[g]) == 0]
            if not missing:
                discovered_at = now
                log(f"HAL state publishers discovered after {now - t0:.1f}s")
            elif now - t0 >= discovery_wait_s:
                log(f"no publisher on {[topics[g] for g in missing]} within {discovery_wait_s:.0f}s — is the robot/sim up, "
                    f"and are the DDS profile and the Wi-Fi route right?", "error")
                return False
            elif now >= next_log:
                next_log = now + 5.0
                log(f"waiting for HAL state publishers {missing} … {now - t0:.0f}s (DDS discovery; slow over Wi-Fi)")
        elif now - discovered_at >= state_wait_s:
            log(f"publishers found but no joint state for {pending} within {state_wait_s:.0f}s after discovery", "error")
            return False
        spin()


class McNode(Node):
    def __init__(self, ros_cfg: dict, *, loco_cfg=None, monitor_only: bool = False, hand_state_topic: str = "/aima/hal/joint/hand/state",
                 name: str = "x2_upper_body_teleop", context=None):
        """``monitor_only``: subscriptions + MC services only (GUI monitor), no command publishers."""
        super().__init__(name, context=context)
        self.ros_cfg = ros_cfg
        self.meas = {}                      # joint name -> position (HAL arm group)
        self.meas_t = {"arm": 0.0}
        self.mc_action = None
        self.mc_status = None               # McActionStatus.value: IDLE 0 / RUNNING 100 / TRANSITION 200
        self.mc_action_t = 0.0
        self.tilt_deg = None                # torso IMU: angle between body z and world up
        self.odom_xy = None                 # base position from odometry (logging only)
        self.odom_yaw = None
        self.hand_meas = {"left": None, "right": None}      # (pos10, vel10) from the HAL hand state
        self.hand_types = None                              # (left, right) HandType values from the HAL hand state
        self.hand_meas_t = 0.0
        self.odom_z = None
        self._last_msg = ""
        self._last_code = None              # SetMcAction response header.code of the last call
        self.alerts = {}                    # HDS alert code -> first_timestamp (ns); empty while the list is clean
        self.seq = 0
        self.executor_for_calls = None      # set when the node lives in a non-default rclpy context (GUI monitor)

        self.create_subscription(Imu, ros_cfg.get("imu_topic", "/aima/hal/imu/torso/state"), self._on_imu, BEST_EFFORT)
        self.create_subscription(JointStateArray, ros_cfg["arm_state_topic"], lambda m: self._on_joints(m, "arm"), BEST_EFFORT)
        self.create_subscription(McCommonState, ros_cfg["mc_state_topic"], self._on_mc, BEST_EFFORT)
        self.create_subscription(Odometry, ros_cfg.get("odom_topic", "/aima/hal/odom/state"), self._on_odom, BEST_EFFORT)
        self.create_subscription(AlertCodeArray, ros_cfg.get("alert_topic", "/aima/hds/alert_code_list"), self._on_alerts,
                                 BEST_EFFORT)
        self.cli_action = self.create_client(SetMcAction, ros_cfg["set_mc_action_service"])
        svc_src = ros_cfg.get("get_input_source_service")
        self.cli_src = self.create_client(GetCurrentInputSource, svc_src) if svc_src else None
        svc_hand = ros_cfg.get("get_hand_type_service")
        self.cli_hand_type = self.create_client(GetHandType, svc_hand) if svc_hand else None
        self.pub = None
        self.pub_loco = None
        self.cli_input = None
        if monitor_only:
            from aimdk_msgs.msg import HandStateArray
            self.create_subscription(HandStateArray, hand_state_topic, self._on_hand_state, HAND_STATE_QOS)
            return
        self.pub = self.create_publisher(UpperBodyCommandArray, ros_cfg["upper_body_topic"], BEST_EFFORT)
        if loco_cfg is not None and loco_cfg.enabled:
            self.pub_loco = self.create_publisher(McLocomotionVelocity, loco_cfg.topic, RELIABLE)
            self.cli_input = self.create_client(SetMcInputSource, loco_cfg.service)

    # ---- callbacks -------------------------------------------------------------------------
    def _on_hand_state(self, msg):
        for side, hs in (("left", msg.left_hands), ("right", msg.right_hands)):
            if len(hs) == 10:
                self.hand_meas[side] = (np.array([h.position for h in hs]), np.array([h.velocity for h in hs]))
        self.hand_types = (int(msg.left_hand_type.value), int(msg.right_hand_type.value))
        self.hand_meas_t = time.time()

    def _on_joints(self, msg: JointStateArray, group: str):
        for j in msg.joints:
            self.meas[j.name] = j.position
        self.meas_t[group] = time.time()

    def _on_alerts(self, msg):
        self.alerts = {a.code: int(a.first_timestamp) for a in msg.list}

    def _on_mc(self, msg: McCommonState):
        desc = msg.action_info.action_desc
        status = int(msg.action_info.status.value)
        if desc != self.mc_action or status != self.mc_status:
            self.get_logger().info(f"MC action_desc: {self.mc_action} → {desc} (status {status})")
        self.mc_action, self.mc_status = desc, status
        self.mc_action_t = time.time()

    def _on_imu(self, msg: Imu):
        q = msg.orientation
        zz = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)        # world-z component of the body z axis
        self.tilt_deg = float(np.degrees(np.arccos(np.clip(zz, -1.0, 1.0))))

    def _on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.odom_xy = (float(p.x), float(p.y))
        self.odom_z = float(p.z)
        self.odom_yaw = float(np.degrees(np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))))

    # ---- state helpers ---------------------------------------------------------------------
    def mc_fresh(self, now: float, max_age: float = 2.0) -> bool:
        return (now - self.mc_action_t) < max_age

    def arm_meas(self, max_age=0.5):
        if time.time() - self.meas_t["arm"] > max_age:
            return None
        try:
            return np.array([self.meas[n] for n in ARM_JOINT_NAMES], dtype=float)
        except KeyError:
            return None

    # ---- services --------------------------------------------------------------------------
    def _call(self, client, req, label: str, stamp_header):
        """Cross-host RPC with the vendor examples' retry pattern.  Returns (ok, response) or (None, None)."""
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(f"{label}: service unavailable")
            return None, None
        fut = None
        for i in range(int(self.ros_cfg.get("mode_switch_retries", 8))):
            stamp_header.stamp = self.get_clock().now().to_msg()
            fut = client.call_async(req)
            rclpy.spin_until_future_complete(self, fut, executor=self.executor_for_calls,
                                             timeout_sec=float(self.ros_cfg.get("mode_switch_timeout_s", 0.25)))
            if fut.done():
                break
            self.get_logger().info(f"{label}: retry {i + 1}")
        if fut is None or not fut.done() or fut.result() is None:
            self.get_logger().error(f"{label}: no response")
            return None, None
        return True, fut.result()

    def set_mc_action(self, action_desc: str) -> bool:
        req = SetMcAction.Request()
        req.header = RequestHeader()
        req.source = self.ros_cfg["source_name"]
        cmd = McActionCommand()
        cmd.action_desc = action_desc
        req.command = cmd
        ok, res = self._call(self.cli_action, req, f"SetMcAction({action_desc})", req.header)
        if not ok:
            return False
        resp = res.response
        success = resp.status.value == CommonState.SUCCESS
        self._last_msg = str(resp.message)
        self._last_code = int(resp.header.code)
        self.get_logger().info(f"SetMcAction({action_desc}) → {'SUCCESS' if success else 'FAIL'} code={resp.header.code} msg='{resp.message}'")
        return bool(success)

    def in_action(self, action_desc: str, now: float | None = None) -> bool:
        """MC already reports ``action_desc`` RUNNING (fresh) — no SetMcAction needed."""
        now = time.time() if now is None else now
        return mc_in_action(self.mc_action, self.mc_status, now - self.mc_action_t, action_desc)

    def get_input_source(self):
        """Current MC control input source as (name, priority, timeout_ms), or None when unknown.

        Read-only query.  ``name`` is '' when no source holds control; vendor sources are linkswarm, rc
        (remote controller), app_proxy (AgiBot Go / GenieLink app), vr, interaction, pnc.
        """
        if self.cli_src is None:
            return None
        req = GetCurrentInputSource.Request()
        req.request.header = RequestHeader()
        ok, res = self._call(self.cli_src, req, "GetCurrentInputSource", req.request.header)
        if not ok or int(res.response.header.code) != 0:
            return None
        src = res.input_source
        return str(src.name), int(src.priority), int(src.timeout)

    def get_hand_types(self):
        """Mounted end effectors as (left, right) aimdk_msgs/HandType values, or None when the query failed.

        Read-only query (``GetHandType``): 1 OmniHand, 2 OmniPicker (claw), 0 none, 255 error.
        """
        if self.cli_hand_type is None:
            return None
        req = GetHandType.Request()
        req.request.header = RequestHeader()
        ok, res = self._call(self.cli_hand_type, req, "GetHandType", req.request.header)
        if not ok:
            return None
        return int(res.left_hands_type.value), int(res.right_hands_type.value)

    def wait_action(self, action_desc: str, settle_s: float, timeout_s: float = 20.0) -> bool:
        """Wait until MC reports the action with status RUNNING(100), then let it settle.

        MC reports the new action_desc immediately; the physical transition (e.g. standing up)
        takes seconds, so the next request only goes out once the MC has settled.
        """
        t0 = time.time()
        while time.time() - t0 < timeout_s and not (self.mc_action == action_desc and self.mc_status == MC_RUNNING):
            rclpy.spin_once(self, executor=self.executor_for_calls, timeout_sec=0.05)
        if not (self.mc_action == action_desc and self.mc_status == MC_RUNNING):
            self.get_logger().error(f"MC did not reach {action_desc}/RUNNING within {timeout_s}s (now {self.mc_action}/{self.mc_status})")
            return False
        t1 = time.time()
        while time.time() - t1 < settle_s:
            rclpy.spin_once(self, executor=self.executor_for_calls, timeout_sec=0.05)
        self.get_logger().info(f"MC {action_desc} RUNNING, settled {settle_s:.1f}s")
        return True

    def register_input_source(self, name: str, priority: int, timeout_ms: int) -> bool:
        """ADD the locomotion input source; if it already exists (ADD rejected) ENABLE it."""
        for action, label in ((McInputAction.INPUTACTION_ADD, "ADD"), (McInputAction.INPUTACTION_ENABLE, "ENABLE")):
            req = SetMcInputSource.Request()
            req.request.header = RequestHeader()
            req.action = McInputAction()
            req.action.value = action
            req.input_source.name = name
            req.input_source.priority = int(priority)
            req.input_source.timeout = int(timeout_ms)
            ok, res = self._call(self.cli_input, req, f"SetMcInputSource({label} {name} prio={priority})", req.request.header)
            if not ok:
                return False
            code = int(res.response.header.code)
            self.get_logger().info(f"SetMcInputSource({label} {name}) → code={code}")
            if code == 0:
                return True
        return False

    # ---- publishers ------------------------------------------------------------------------
    def publish_upper_body(self, q_cmd, hand_sub_mode: int, hand_pos, stamp_mode: str):
        self.seq += 1
        self.pub.publish(build_command_msg(UpperBodyCommandArray, MessageHeader, source=self.ros_cfg["source_name"], seq=self.seq,
                                           stamp_mode=stamp_mode, now_ns=time.time_ns(), hand_sub_mode=hand_sub_mode,
                                           arm_pos=q_cmd, hand_pos=hand_pos))

    def publish_velocity(self, source: str, forward: float, lateral: float, angular: float):
        self.pub_loco.publish(build_locomotion_msg(McLocomotionVelocity, MessageHeader, source=source, now_ns=time.time_ns(),
                                                   forward=forward, lateral=lateral, angular=angular))
