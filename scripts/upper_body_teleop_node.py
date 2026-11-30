#!/usr/bin/env python3
"""ROS 2 node: PICO controllers → X2 Ultra arms, hands and walking through the vendor MC.

  python3 scripts/upper_body_teleop_node.py --set-mode sd+urs --source live --record <npz>
    arms   side grip button = per-arm clutch; while held the wrist follows the hand's displacement
           (relative motion, re-latched on every press) → UpperBodyCommandArray.arm_pos, MC mode
           UPPERBODY_REMOTE_SPLIT.  Legs/waist/balance stay with the MC; the head is never commanded.
    hands  index trigger = grip / release → UpperBodyCommandArray.hand_pos (OmniHand joints or OmniPicker opening,
           chosen from the robot's GetHandType answer: hand.type auto).
    walk   B toggles walk mode: the MC switches to STAND_DEFAULT (arms return to its default pose) and the
           thumbsticks publish McLocomotionVelocity (left: forward/sideways, right: turn) under a registered
           input source.  B again: velocity zero, settle, back to UPPERBODY_REMOTE_SPLIT, arms re-engage
           from where they are.
    A      master hold toggle (starts on).  X = heading calibration.  The remote controller stays the e-stop.

Publishing starts only after the first HAL arm state (ramp from the measured pose) and only while
/aima/mc/common/state reports the expected mode.  Stale XR data, hold, or a large command/measured
gap hold or re-sync the command; in walk mode they zero the velocity.  --dry-run (with --source synth)
runs the whole pipeline against the robot without publishing or calling MC services.
"""
from __future__ import annotations

import argparse
import os
import signal
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from x2_teleop.arm_ik import ArmIK  # noqa: E402
from x2_teleop.command_guard import CommandGuard  # noqa: E402
from x2_teleop.config import (buttons_config, clutch_config, guard_config, hand_config, ik_config, load_config,  # noqa: E402
                              locomotion_config, resolve_model_xml, retarget_config)
from x2_teleop.hand import HandController  # noqa: E402
from x2_teleop.locomotion import JoystickLocomotion  # noqa: E402
from x2_teleop.upper_body_retarget import UpperBodyRetargeter  # noqa: E402
from x2_teleop.xr_source import make_source  # noqa: E402

MODE_SEQUENCES = {"none": [], "urs": ["UPPERBODY_REMOTE_SPLIT"], "sd+urs": ["STAND_DEFAULT", "UPPERBODY_REMOTE_SPLIT"],
                  "sd": ["STAND_DEFAULT"]}
TELEOP, WALK = "TELEOP", "WALK"


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=None)
    ap.add_argument("--source", default="live",
                    help="live | replay:<file.npz> | synth | synth:<amp_m>,<freq_hz>[,<grip_period_s>[,<clutch_period_s>[,<walk_at_s>]]]")
    ap.add_argument("--dry-run", action="store_true", help="never publish or call MC services; log what would be sent")
    ap.add_argument("--set-mode", choices=sorted(MODE_SEQUENCES), default="none",
                    help="MC actions to request at start (each waits for RUNNING + --settle-s)")
    ap.add_argument("--settle-s", type=float, default=4.0, help="seconds to let the MC settle after each mode switch")
    ap.add_argument("--max-seconds", type=float, default=0.0, help="stop after this many seconds of teleop (0 = until Ctrl+C)")
    ap.add_argument("--record", default=None, help="save the raw XR frames of the session to this .npz (+ .json)")
    ap.add_argument("--no-walk", action="store_true", help="disable walk mode (B button ignored, no input source registered)")
    return ap.parse_args()


class Teleop:
    """Session state: IK/guard/hand/locomotion objects, MC mode handling and the two operating modes."""

    def __init__(self, args, cfg, node):
        self.args, self.cfg, self.node = args, cfg, node
        self.ros_cfg = cfg["ros"]
        self.buttons = buttons_config(cfg)
        self.xml = resolve_model_xml(cfg)
        self.ik = ArmIK(self.xml, ik_config(cfg))
        self.clutch = clutch_config(cfg)
        self.rt = UpperBodyRetargeter(self.ik, retarget_config(cfg), self.clutch)
        self.guard = CommandGuard(guard_config(cfg, self.ik.lower, self.ik.upper))
        self.hand = HandController(hand_config(cfg))
        self.loco_cfg = locomotion_config(cfg)
        self.loco = JoystickLocomotion(self.loco_cfg)
        self.walk_enabled = self.loco_cfg.enabled and not args.no_walk
        self.rate_hz = float(cfg.get("rate_hz", 50))
        self.dt = 1.0 / self.rate_hz
        self.required = self.ros_cfg.get("required_mode", "UPPERBODY_REMOTE_SPLIT")
        self.state = TELEOP
        self.last_out = None
        self._last_resync_log = 0.0

    # ---- MC helpers ------------------------------------------------------------------------
    def log(self, msg, level="info"):
        # one call site per severity: rclpy keys its per-call-site state on the caller's line and raises
        # "Logger severity cannot be changed between calls" when the same line logs at two severities
        logger = self.node.get_logger()
        if level == "error":
            logger.error(msg)
        elif level in ("warning", "warn"):
            logger.warning(msg)
        else:
            logger.info(msg)

    def switch(self, action: str) -> bool:
        if self.args.dry_run:
            self.log(f"[dry-run] would SetMcAction({action})")
            return True
        if self.node.in_action(action):
            self.log(f"MC already in {action} (RUNNING) — no switch needed")
            return self.node.wait_action(action, self.args.settle_s)
        ok = self.node.set_mc_action(action)
        if not ok and self.node.in_action(action):
            self.log(f"SetMcAction({action}) refused but the MC reports {action} RUNNING — continuing")
            ok = True
        if not ok:
            hint = refusal_hint(self.node._last_msg, self.node.alerts)
            if hint:
                self.log(hint, "error")
        return ok and self.node.wait_action(action, self.args.settle_s)

    def init_from_measured(self, ramp: bool = True) -> bool:
        """IK, guard and clutch latches start from the robot's measured arm pose (no jump)."""
        q = self.node.arm_meas(max_age=1e9)
        if q is None:
            return False
        self.ik.set_q(q)
        self.ik.hold_targets()
        self.guard.reset(q)
        self.rt.release_all()
        if ramp:                                           # force a fresh ramp-in from the measured pose
            self.guard.set_engaged(False)
            self.guard.set_engaged(True)
        self.log(f"arm pose [deg] = {np.degrees(q).round(1)}")
        return True

    def mode_ok(self, now: float, modes) -> bool:
        return self.node.mc_action in modes and self.node.mc_fresh(now)

    # ---- walk mode -------------------------------------------------------------------------
    def enter_walk(self) -> bool:
        self.log(f"walk mode: switching MC to {self.loco_cfg.walk_mode} (arms return to the MC default pose)")
        if not self.switch(self.loco_cfg.walk_mode):
            self.log("walk mode switch failed — staying in arm teleop", "error")
            return False
        self.loco.stop()
        self.state = WALK
        return True

    def leave_walk(self) -> bool:
        self.log(f"leaving walk mode: zero velocity for {self.loco_cfg.settle_s:.1f} s, then back to {self.required}")
        self.loco.stop()
        t0 = time.time()
        while time.time() - t0 < self.loco_cfg.settle_s:
            if not self.args.dry_run:
                self.node.publish_velocity(self.loco_cfg.source, 0.0, 0.0, 0.0)
            rclpy.spin_once(self.node, timeout_sec=0.0)
            time.sleep(self.dt)
        if not self.switch(self.required):
            self.log("return to arm teleop failed — staying in walk mode (velocity zero)", "error")
            return False
        self.init_from_measured()
        self.state = TELEOP
        return True

    # ---- per-tick publishing ---------------------------------------------------------------
    def teleop_tick(self, f, now: float):
        out = self.rt.update(f, self.dt)
        fresh = self.guard.xr_fresh(f.t_ns, now)
        q_cmd, status = self.guard.filter(out.q, self.dt, q_meas=self.node.arm_meas(), fresh=fresh)
        if status == "RESYNC" and now - self._last_resync_log > 1.0:       # event log: the arm was >0.8 rad from the command
            self._last_resync_log = now
            self.log("RESYNC: measured arm far from the command — re-based on the measured pose, ramping in again", "warning")
        grip = self.hand.update(*self.hand.analog(f), self.dt)
        ok = self.mode_ok(now, (self.required,))
        if ok and not self.args.dry_run:
            sub_mode = self.hand.hand_sub_mode
            self.node.publish_upper_body(q_cmd, sub_mode, self.hand.urs_hand_pos() if sub_mode else [], self.ros_cfg.get("stamp_mode", "zero"))
        self.last_out = out
        return status, ok, out, q_cmd, grip

    def walk_tick(self, f, now: float):
        fresh = self.guard.xr_fresh(f.t_ns, now)
        v = self.loco.update(f.axis_l, f.axis_r, self.dt, enabled=fresh and self.guard.engaged)
        ok = self.mode_ok(now, (self.loco_cfg.walk_mode, "LOCOMOTION_DEFAULT"))
        if ok and not self.args.dry_run:
            self.node.publish_velocity(self.loco_cfg.source, *v)
        return v, ok, fresh


def main() -> int:
    args = parse_args()
    cfg = load_config(args.config)
    global rclpy
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from x2_teleop.mc_node import McNode, refusal_hint, wait_for_joint_states

    # Own the signal handling: rclpy's default handler tears the context down on SIGINT/SIGTERM,
    # which would leave MC streaming enabled / velocity non-zero because the cleanup calls could no
    # longer be made.
    stop_flag = {"stop": False}
    signal.signal(signal.SIGINT, lambda *_: stop_flag.__setitem__("stop", True))
    signal.signal(signal.SIGTERM, lambda *_: stop_flag.__setitem__("stop", True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    loco_cfg = locomotion_config(cfg)
    node = McNode(cfg["ros"], loco_cfg=loco_cfg if (loco_cfg.enabled and not args.no_walk) else None)
    t = Teleop(args, cfg, node)
    src = None
    recorded = []
    try:
        t.log(f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0 (default)')} required_mode={t.required} "
              f"clutch={t.clutch.source} hand={t.hand.cfg.source if t.hand.cfg.enabled else 'off'} "
              f"walk={'B→' + t.loco_cfg.walk_mode if t.walk_enabled else 'off'} dry_run={args.dry_run}")

        # 1) measured pose first: the IK starts from the real robot state and the first command is a ramp from it.
        #    Discovery and data have separate budgets: over Wi-Fi the DDS discovery alone can take 10–20 s.
        if not wait_for_joint_states(node, {"arm": cfg["ros"]["arm_state_topic"]}, float(cfg["ros"].get("discovery_wait_s", 30.0)),
                                     float(cfg["ros"].get("state_wait_s", 5.0)), t.log):
            return 2
        if not t.init_from_measured(ramp=False):
            t.log("HAL joint state received but the arm pose could not be read (joint names?)", "error")
            return 2

        # 1a) which end effector is mounted → hand_sub_mode / hand_pos layout (hand.type: auto asks GetHandType)
        if t.hand.cfg.enabled:
            kind = t.hand.resolve(*(node.get_hand_types() or (None, None)))
            if kind is None:
                t.log(f"GetHandType: no answer — assuming hand.fallback_type={t.hand.use_fallback()} ({t.hand.describe()})", "warning")
            elif kind == "none":
                t.log(f"{t.hand.describe()} — check the wrist connectors / power, or set hand.type explicitly", "warning")
            else:
                t.log(f"hand: {t.hand.describe()}")

        # 1b) who controls the MC now — a vendor app (GenieLink / AgiBot Go: app_proxy) or the remote (rc) that used the
        #     robot last outranks us (priority 60 / 80 vs 30): mode switches get refused and our commands are discarded.
        in_src = node.get_input_source()
        if in_src is not None:
            name, prio, _ = in_src
            if name and name != t.loco_cfg.source:
                t.log(f"MC control source is '{name}' (priority {prio}) — another controller used the robot last; if the mode "
                      f"switch is refused or the arms do not follow, end that app's/remote's session first", "warning")
            else:
                t.log(f"MC control source: {name or 'none'}")

        # 2) MC mode sequence
        for action in MODE_SEQUENCES[args.set_mode]:
            if not t.switch(action):
                return 3

        # 3) walk mode needs a registered input source (vendor arbitration drops unknown sources)
        if t.walk_enabled and not args.dry_run:
            if not node.register_input_source(t.loco_cfg.source, t.loco_cfg.priority, t.loco_cfg.timeout_ms):
                t.log("locomotion input source registration failed — walk mode disabled for this session", "error")
                t.walk_enabled = False

        # 4) XR source and loop
        src = make_source(args.source)
        t.guard.set_engaged(True)                           # the clutches gate the motion; A toggles this master hold
        t.log(f"model={t.xml.name} reach={t.ik.reach:.3f}m rate={t.rate_hz:.0f}Hz buttons={t.buttons} — ready")
        prev_btn = {k: False for k in t.buttons}
        last_log = 0.0
        ticks = 0                                           # loop iterations since the last log line (achieved rate)
        mc_stale_warned = False
        next_t = time.time()
        loop_t0 = time.time()
        while rclpy.ok() and not stop_flag["stop"]:
            rclpy.spin_once(node, timeout_sec=0.0)
            now = time.time()
            if args.max_seconds and now - loop_t0 > args.max_seconds:
                t.log(f"--max-seconds {args.max_seconds} reached; stopping")
                break
            if now < next_t:
                time.sleep(min(t.dt, next_t - now))
                continue
            next_t += t.dt
            f = src.read()
            if f is None:
                t.log("replay finished")
                break
            ticks += 1
            if args.record:
                recorded.append(f)
            btn = {k: f.button(v) for k, v in t.buttons.items()}
            pressed = {k: btn[k] and not prev_btn[k] for k in btn}
            prev_btn = btn
            if pressed["hold_toggle"]:
                t.guard.set_engaged(not t.guard.engaged)
                t.log(f"master hold {'OFF (following)' if t.guard.engaged else 'ON (holding)'}")
            if pressed["calibrate"]:
                ok = t.rt.calibrate(f, use_controllers=True)
                t.log(f"calibrate → {ok} (heading from {t.rt.yaw_source}, yaw {np.degrees(t.rt.yaw0):.1f}°)")
            if pressed["walk_toggle"]:
                if not t.walk_enabled:
                    t.log("walk mode is disabled (locomotion.enabled / --no-walk / registration failed)", "warning")
                elif t.state == TELEOP:
                    t.enter_walk()
                else:
                    t.leave_walk()
                next_t = time.time()
                continue
            if not node.mc_fresh(now) and node.mc_action_t > 0 and not mc_stale_warned:
                t.log(f"{cfg['ros']['mc_state_topic']} silent for >2 s — MC down? publishing gated", "error")
                mc_stale_warned = True

            if t.state == TELEOP:
                status, ok, out, q_cmd, grip = t.teleop_tick(f, now)
                if now - last_log >= 1.0:
                    hz, ticks = ticks / max(now - last_log, 1e-6), 0
                    last_log = now
                    qm = node.arm_meas()
                    track = f"{np.degrees(np.max(np.abs(q_cmd - qm))):.1f}°" if qm is not None else "n/a"
                    t.log(f"{status:12s} {hz:.0f}Hz mode={node.mc_action}{'' if ok else '(GATED)'} hold={int(not t.guard.engaged)} "
                          f"valid={int(out.valid['left'])}/{int(out.valid['right'])} clutch={int(out.clutch['left'])}/{int(out.clutch['right'])} "
                          f"ik_err={out.pos_err_m['left']*100:.1f}/{out.pos_err_m['right']*100:.1f}cm "
                          f"ori_err={np.degrees(out.rot_err_rad['left']):.0f}/{np.degrees(out.rot_err_rad['right']):.0f}° "
                          f"grip={grip['left']:.1f}/{grip['right']:.1f} cmd-meas={track} q[deg]={np.degrees(q_cmd).round(0)}")
            else:
                v, ok, fresh = t.walk_tick(f, now)
                if now - last_log >= 1.0:
                    hz, ticks = ticks / max(now - last_log, 1e-6), 0
                    last_log = now
                    od = f"odom=({node.odom_xy[0]:.2f},{node.odom_xy[1]:.2f}) yaw={node.odom_yaw:.0f}°" if node.odom_xy else "odom=n/a"
                    t.log(f"WALK         {hz:.0f}Hz mode={node.mc_action}{'' if ok else '(GATED)'} hold={int(not t.guard.engaged)} "
                          f"xr={'ok' if fresh else 'STALE'} v=({v[0]:+.2f} m/s, {v[1]:+.2f} m/s, {v[2]:+.2f} rad/s) "
                          f"stick_l={np.round(f.axis_l, 2)} stick_r={np.round(f.axis_r, 2)} {od} tilt={node.tilt_deg if node.tilt_deg is None else round(node.tilt_deg, 1)}°")
    except KeyboardInterrupt:
        pass
    finally:
        if src is not None:
            src.close()
        if t.state == WALK and not args.dry_run:            # never leave a non-zero velocity behind
            for _ in range(int(0.5 * t.rate_hz)):
                node.publish_velocity(t.loco_cfg.source, 0.0, 0.0, 0.0)
                time.sleep(t.dt)
            t.log(f"stopped in walk mode: velocity zeroed, MC stays in {node.mc_action}")
        if args.record and recorded:
            from x2_teleop.xr_source import save_recording, summarize
            path = Path(args.record).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            save_recording(path, recorded, {"tag": "teleop_session", "source": args.source, **summarize(recorded)})
            t.log(f"recorded {len(recorded)} XR frames → {path}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
