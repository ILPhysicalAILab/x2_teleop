#!/usr/bin/env python3
"""Record raw XRoboToolkit samples (headset / controllers / hands / body / motion trackers).

Examples
  # what is the PC service delivering right now?
  python3 scripts/xr_record.py --probe
  # 30 s sample with the headset only
  python3 scripts/xr_record.py --tag headset_only --duration 30
  # controllers held, then trackers worn (tag is free text)
  python3 scripts/xr_record.py --tag controllers --duration 30
  python3 scripts/xr_record.py --tag trackers3 --duration 60

Output: <out-dir>/<tag>_<YYYYmmdd_HHMMSS>.npz (+ .json sidecar with availability statistics).
Everything is stored in the SDK's native Unity convention; conversion is done by the consumers.
Replay later with ``ReplayXRSource`` or ``scripts/ik_mirror.py --source replay:<file>``.
"""
from __future__ import annotations

import argparse
import datetime as _dt
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from x2_teleop.xr_frames import pose7_is_valid  # noqa: E402
from x2_teleop.xr_source import LiveXRSource, XRFrame, save_recording, summarize  # noqa: E402


def _fmt(p):
    return "[" + " ".join(f"{v:+.3f}" for v in p) + "]"


def describe(f: XRFrame) -> str:
    return (f"t={f.t_ns} head={'ok' if pose7_is_valid(f.head) else '--'} {_fmt(f.head[:3])} "
            f"ctrlL={'ok' if pose7_is_valid(f.ctrl_l) else '--'} ctrlR={'ok' if pose7_is_valid(f.ctrl_r) else '--'} "
            f"trig={f.trig[0]:.2f}/{f.trig[1]:.2f} grip={f.grip[0]:.2f}/{f.grip[1]:.2f} "
            f"btn={''.join(n for n, b in zip(('A','B','X','Y'), f.buttons[:4]) if b) or '-'} "
            f"hands={int(f.hand_active[0])}/{int(f.hand_active[1])} body={int(f.body_available)} "
            f"trackers={f.tracker_count}{f.tracker_sn if f.tracker_sn else ''}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tag", default="sample", help="free text, e.g. headset_only / controllers / trackers3")
    ap.add_argument("--duration", type=float, default=30.0, help="seconds to record")
    ap.add_argument("--rate", type=float, default=100.0, help="sampling rate [Hz] (SDK updates ≤ ~100 Hz)")
    ap.add_argument("--out-dir", default="~/datasets/xrobot_samples")
    ap.add_argument("--probe", action="store_true", help="print a few live frames and exit (no file)")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    src = LiveXRSource()
    try:
        time.sleep(0.5)                      # let the SDK callback deliver the first packets
        if args.probe:
            for _ in range(5):
                print(describe(src.read()))
                time.sleep(0.2)
            return 0

        out_dir = Path(args.out_dir).expanduser()
        out_dir.mkdir(parents=True, exist_ok=True)
        stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        path = out_dir / f"{args.tag}_{stamp}.npz"

        frames: list[XRFrame] = []
        period = 1.0 / args.rate
        t0 = time.time()
        next_t = t0
        last_print = 0.0
        print(f"recording '{args.tag}' for {args.duration:.0f}s at {args.rate:.0f} Hz → {path}")
        while True:
            now = time.time()
            if now - t0 >= args.duration:
                break
            if now < next_t:
                time.sleep(min(period, next_t - now))
                continue
            next_t += period
            f = src.read()
            frames.append(f)
            if not args.quiet and now - last_print >= 1.0:
                last_print = now
                print(f"{now - t0:5.1f}s  {describe(f)}")
        meta = {
            "tag": args.tag,
            "recorded_at": stamp,
            "rate_hz": args.rate,
            "format": "x2_teleop.xr_source v1 (Unity frame, pose7=[x,y,z,qx,qy,qz,qw])",
            **summarize(frames),
        }
        save_recording(path, frames, meta)
        print("saved", path)
        for k, v in meta.items():
            print(f"  {k}: {v}")
        return 0
    finally:
        src.close()


if __name__ == "__main__":
    sys.exit(main())
