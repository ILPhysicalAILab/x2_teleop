#!/usr/bin/env python3
"""Show what the robot (or the simulator) reports about its hands — run before hand teleop.

  source scripts/env_robot.sh && python3 scripts/hand_probe.py          # robot (domain 0)

Reads ``/aima/hal/joint/hand/state`` (HandStateArray, BEST_EFFORT/TRANSIENT_LOCAL) for a few
seconds and calls ``GetHandType``.  Read-only: nothing is published.  HandType 1 = OmniHand
(NIMBLE_HANDS), 2 = OmniPicker, 0 = no hand detected, 255 = communication/firmware error.
"""
from __future__ import annotations

import argparse
import sys
import time

import numpy as np


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--topic", default="/aima/hal/joint/hand/state")
    ap.add_argument("--service", default="/aimdk_5Fmsgs/srv/GetHandType")
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from aimdk_msgs.msg import HandStateArray
    from aimdk_msgs.srv import GetHandType

    names = {0: "NONE", 1: "NIMBLE_HANDS(OmniHand)", 2: "CLAW(OmniPicker)", 3: "LEISAI", 4: "LITE_S", 255: "ERROR"}
    rclpy.init()
    node = Node("x2_hand_probe")
    got = {"n": 0, "last": None, "t0": None}

    def cb(m):
        got["n"] += 1
        got["last"] = m
        got["t0"] = got["t0"] or time.time()

    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    node.create_subscription(HandStateArray, args.topic, cb, qos)
    t0 = time.time()
    while time.time() - t0 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    m = got["last"]
    if m is None:
        print(f"{args.topic}: nothing received in {args.seconds:.0f}s (no HAL hand driver running / wrong domain)")
    else:
        hz = got["n"] / max(1e-3, time.time() - got["t0"])
        print(f"{args.topic}: {got['n']} msgs ({hz:.0f} Hz)")
        for side, ht, hs in (("left", m.left_hand_type.value, m.left_hands), ("right", m.right_hand_type.value, m.right_hands)):
            pos = np.array([h.position for h in hs])
            print(f"  {side:5s} type={ht} {names.get(ht, '?'):22s} joints={len(hs)} pos[rad]={pos.round(2).tolist()} "
                  f"names={[h.name for h in hs][:3]}{'…' if len(hs) > 3 else ''} fault={[h.faultcode for h in hs][:3]}")
    cli = node.create_client(GetHandType, args.service)
    if cli.wait_for_service(timeout_sec=2.0):
        fut = cli.call_async(GetHandType.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        if fut.done() and fut.result() is not None:
            r = fut.result()
            print(f"GetHandType: left={r.left_hands_type.value} ({names.get(r.left_hands_type.value, '?')}) "
                  f"right={r.right_hands_type.value} ({names.get(r.right_hands_type.value, '?')})")
        else:
            print("GetHandType: no response (cross-host RPC can drop; retry)")
    else:
        print(f"GetHandType: service {args.service} not available")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
