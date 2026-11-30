#!/usr/bin/env python3
"""Summarize a fetched session / MCAP bag on the laptop without ROS: per-topic message count, rate, size, time span.

  python3 scripts/bag_info.py ~/datasets/x2_records/<session>          # session directory (bag/*.mcap + xr_*.npz)
  python3 scripts/bag_info.py some/bag_0.mcap

Uses the `mcap` package (pip).  Timestamps are the recorder's receive time (log_time) in the robot's clock.
"""
from __future__ import annotations

import sys
from collections import defaultdict
from pathlib import Path


def summarize_mcap(path: Path) -> dict:
    from mcap.reader import make_reader
    stats = defaultdict(lambda: {"type": "", "count": 0, "bytes": 0, "t0": None, "t1": None})
    with open(path, "rb") as fh:
        reader = make_reader(fh)
        for schema, channel, msg in reader.iter_messages():
            s = stats[channel.topic]
            s["type"] = schema.name if schema else ""
            s["count"] += 1
            s["bytes"] += len(msg.data)
            s["t0"] = msg.log_time if s["t0"] is None else min(s["t0"], msg.log_time)
            s["t1"] = msg.log_time if s["t1"] is None else max(s["t1"], msg.log_time)
    return dict(stats)


def merge(into: dict, other: dict):
    for topic, s in other.items():
        d = into.setdefault(topic, {"type": s["type"], "count": 0, "bytes": 0, "t0": None, "t1": None})
        d["count"] += s["count"]
        d["bytes"] += s["bytes"]
        d["t0"] = s["t0"] if d["t0"] is None else min(d["t0"], s["t0"])
        d["t1"] = s["t1"] if d["t1"] is None else max(d["t1"], s["t1"])


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    p = Path(sys.argv[1]).expanduser()
    files = [p] if p.is_file() else sorted(p.rglob("*.mcap"))
    if not files:
        print(f"no .mcap under {p}")
        return 1
    stats = {}
    for f in files:
        merge(stats, summarize_mcap(f))
    t0 = min(s["t0"] for s in stats.values())
    t1 = max(s["t1"] for s in stats.values())
    span = (t1 - t0) / 1e9
    w = max(len(t) for t in stats)
    print(f"{'topic':{w}s} {'type':28s} {'msgs':>7s} {'Hz':>7s} {'MB':>8s}")
    for topic in sorted(stats):
        s = stats[topic]
        dur = (s["t1"] - s["t0"]) / 1e9 if s["count"] > 1 else 0.0
        hz = (s["count"] - 1) / dur if dur > 0 else 0.0
        print(f"{topic:{w}s} {s['type'].split('/')[-1]:28s} {s['count']:7d} {hz:7.1f} {s['bytes'] / 1e6:8.1f}")
    print(f"{len(files)} file(s), {sum(s['count'] for s in stats.values())} messages, {span:.1f} s, "
          f"{sum(s['bytes'] for s in stats.values()) / 1e6:.0f} MB payload")
    xr = list(p.glob("xr_*.npz")) if p.is_dir() else []
    if xr:
        print("XR frames:", ", ".join(x.name for x in xr))
    return 0


if __name__ == "__main__":
    sys.exit(main())
