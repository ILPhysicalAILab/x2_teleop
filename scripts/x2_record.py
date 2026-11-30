#!/usr/bin/env python3
"""Record robot data on the X2's development unit from the terminal (same mechanism as the GUI's DATA RECORD panel).

  python3 scripts/x2_record.py start [--tag episode] [--topics /a /b …]     # ros2 bag record (MCAP) on the robot, detached
  python3 scripts/x2_record.py status  <session>
  python3 scripts/x2_record.py stop    <session>                              # flush + per-topic counts / Hz
  python3 scripts/x2_record.py fetch   <session> [--dest ~/datasets/x2_records]   # rsync to the laptop
  python3 scripts/x2_record.py list
  python3 scripts/x2_record.py topics                                         # the catalogue (defaults marked *)

--host defaults to the development unit's wired address (network.soc1_ip); over Wi-Fi pass the robot's Wi-Fi address.
Needs ssh key authentication to agi@<host>.  No ROS on the laptop is required for this script.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from x2_teleop import recorder as R  # noqa: E402
from x2_teleop.config import load_config, network_config, record_config  # noqa: E402


def ssh(cfg, host, script, timeout=120):
    r = subprocess.run(R.ssh_argv(cfg, host, script), capture_output=True, text=True, timeout=timeout)
    return r.returncode, (r.stdout or "") + (r.stderr or "")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=("start", "stop", "status", "fetch", "list", "topics"))
    ap.add_argument("session", nargs="?", default=None)
    ap.add_argument("--config", default=None)
    ap.add_argument("--host", default=None, help="development unit address (default: network.soc1_ip = wired)")
    ap.add_argument("--tag", default="episode")
    ap.add_argument("--topics", nargs="*", default=None, help="topics to record (default: the catalogue defaults)")
    ap.add_argument("--dest", default="~/datasets/x2_records", help="fetch: local directory that receives <session>/")
    a = ap.parse_args()
    raw = load_config(a.config)
    cfg = record_config(raw)
    host = a.host or network_config(raw).soc1_ip

    if a.cmd == "topics":
        for t in cfg.topics:
            print(f"{'*' if t.default else ' '} {t.topic:70s} {t.label}")
        return 0
    if a.cmd == "list":
        code, out = ssh(cfg, host, R.list_script(cfg))
        print(out.strip() or "(no sessions)")
        return code
    if a.cmd == "start":
        session = R.session_name(a.tag)
        topics = cfg.known(a.topics) if a.topics else cfg.default_topics()
        code, out = ssh(cfg, host, R.start_script(cfg, session, topics))
        started = R.parse_start_output(out)
        if not started:
            print(out.strip())
            print("start FAILED")
            return 1
        print(f"recording {session}  pid {started[0]}  {started[1]}  ({len(topics)} topics)")
        print(f"stop with:  python3 scripts/x2_record.py stop {session}" + (f" --host {host}" if a.host else ""))
        return 0
    if not a.session:
        print("session name required (see: list)")
        return 2
    if a.cmd == "status":
        code, out = ssh(cfg, host, R.status_script(cfg, a.session))
        kv = R.parse_kv(out)
        print(f"{a.session}: {kv.get('STATE', '?')}  size {R.human_bytes(int(kv.get('SIZE') or 0))}  "
              f"free {R.human_bytes(int(kv.get('FREE') or 0))}")
        return code
    if a.cmd == "stop":
        code, out = ssh(cfg, host, R.stop_script(cfg, a.session), timeout=200)
        s = R.parse_stop_output(out)
        if s is None:
            print(out.strip())
            print("no bag metadata — was the session name right?")
            return 1
        print(R.format_rows(R.summarize(cfg, _requested(cfg, host, a.session), s), s))
        if s.killed:
            print("warning: the recorder had to be killed (SIGTERM) — the last cache buffer may be missing")
        return 0
    if a.cmd == "fetch":
        dest = Path(a.dest).expanduser()
        (dest / a.session).mkdir(parents=True, exist_ok=True)
        r = subprocess.run(R.fetch_argv(cfg, host, a.session, dest))
        print(f"→ {dest / a.session}" if r.returncode == 0 else f"rsync exit {r.returncode}")
        return r.returncode
    return 2


def _requested(cfg, host, session) -> list:
    """The topics asked for at start (topics.txt in the session), for the 0-count rows."""
    code, out = ssh(cfg, host, f"cat {R.session_dir(cfg, session)}/topics.txt 2>/dev/null")
    return [ln.strip() for ln in out.splitlines() if ln.strip().startswith("/")] if code == 0 else []


if __name__ == "__main__":
    sys.exit(main())
