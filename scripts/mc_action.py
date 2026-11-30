#!/usr/bin/env python3
"""Switch the MC action by name and wait until it reports RUNNING; optionally print base height/tilt.

  python3 scripts/mc_action.py STAND_DEFAULT
  python3 scripts/mc_action.py LIE_UP_DEFAULT --wait 20 --monitor
  python3 scripts/mc_action.py --status            # just print action/status/odom/imu once

Unlike the vendor `set_mc_action` example this accepts any action_desc string (e.g. GET_UP_DEFAULT,
WHOLE_BODY_TELEOP) and checks the result against /aima/mc/common/state.  It only sends the request
you typed: use it on the robot the way you would use the remote controller.
"""
from __future__ import annotations

import argparse
import math
import sys
import time


def tilt_deg_from_quat(x, y, z, w) -> float:
    """Angle between the body z axis and world up, from an (x,y,z,w) orientation."""
    # third row of the rotation matrix applied to (0,0,1): z component of body-up in world
    zz = 1.0 - 2.0 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, zz))))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", nargs="?", help="McAction action_desc, e.g. STAND_DEFAULT")
    ap.add_argument("--wait", type=float, default=10.0, help="seconds to wait for RUNNING after the switch")
    ap.add_argument("--monitor", action="store_true", help="print odom z / torso tilt every second while waiting")
    ap.add_argument("--status", action="store_true", help="print current action/status/odom/imu and exit")
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from aimdk_msgs.msg import CommonState, McActionCommand, McCommonState, RequestHeader
    from aimdk_msgs.srv import SetMcAction

    be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                    history=HistoryPolicy.KEEP_LAST, depth=1)

    class N(Node):
        def __init__(self):
            super().__init__("x2_mc_action")
            self.action = self.status = None
            self.z = self.tilt = None
            self.create_subscription(McCommonState, "/aima/mc/common/state", self._mc, be)
            self.create_subscription(Odometry, "/aima/hal/odom/state", self._odom, be)
            self.create_subscription(Imu, "/aima/hal/imu/torso/state", self._imu, be)
            self.cli = self.create_client(SetMcAction, "/aimdk_5Fmsgs/srv/SetMcAction")

        def _mc(self, m):
            self.action, self.status = m.action_info.action_desc, int(m.action_info.status.value)

        def _odom(self, m):
            self.z = m.pose.pose.position.z

        def _imu(self, m):
            q = m.orientation
            self.tilt = tilt_deg_from_quat(q.x, q.y, q.z, q.w)

        def line(self):
            z = f"{self.z:.3f}" if self.z is not None else "n/a"
            t = f"{self.tilt:.1f}" if self.tilt is not None else "n/a"
            return f"mc={self.action}/{self.status} odom_z={z} m tilt={t} deg"

    rclpy.init()
    n = N()
    try:
        t0 = time.time()
        while time.time() - t0 < 3.0 and (n.action is None or n.z is None):
            rclpy.spin_once(n, timeout_sec=0.05)
        print("now:", n.line())
        if args.status or not args.action:
            return 0
        if not n.cli.wait_for_service(timeout_sec=3.0):
            print("SetMcAction service unavailable"); return 2
        req = SetMcAction.Request(); req.header = RequestHeader(); req.source = "x2_teleop.mc_action"
        cmd = McActionCommand(); cmd.action_desc = args.action; req.command = cmd
        fut = None
        for _ in range(8):
            req.header.stamp = n.get_clock().now().to_msg()
            fut = n.cli.call_async(req)
            rclpy.spin_until_future_complete(n, fut, timeout_sec=0.25)
            if fut.done():
                break
        if fut is None or not fut.done() or fut.result() is None:
            print("no response"); return 3
        r = fut.result().response
        print(f"SetMcAction({args.action}) → {'SUCCESS' if r.status.value == CommonState.SUCCESS else 'FAIL'} "
              f"code={r.header.code} msg='{r.message}'")
        if r.status.value != CommonState.SUCCESS:
            return 4
        t1 = time.time(); last = 0.0
        while time.time() - t1 < args.wait:
            rclpy.spin_once(n, timeout_sec=0.05)
            if args.monitor and time.time() - last >= 1.0:
                last = time.time(); print(f"  +{time.time() - t1:4.1f}s {n.line()}")
        print("end:", n.line())
        return 0 if (n.action == args.action and n.status == 100) else 5
    finally:
        n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
