"""Laptop-side checks that do not need ROS: ping, PC service process, PICO data probe."""
from __future__ import annotations

import re
import shutil
import subprocess
from pathlib import Path

from ..config import REPO_ROOT

PC_SERVICE_DIR = Path("/opt/apps/roboticsservice")


def ping_ms(ip: str, timeout_s: float = 1.0) -> float | None:
    """Round-trip time in ms, or None when unreachable (one ICMP echo)."""
    if not shutil.which("ping"):
        return None
    try:
        out = subprocess.run(["ping", "-c", "1", "-W", str(int(max(timeout_s, 1))), ip], capture_output=True, text=True,
                             timeout=timeout_s + 2).stdout
    except (subprocess.TimeoutExpired, OSError):
        return None
    m = re.search(r"time=([\d.]+) ms", out)
    return float(m.group(1)) if m else None


def pc_service_running() -> bool:
    """XRoboToolkit PC service process present (RoboticsServiceProcess; comm is truncated to 15 chars)."""
    try:
        out = subprocess.run(["pgrep", "-x", "RoboticsService"], capture_output=True, text=True, timeout=3).stdout
    except (subprocess.TimeoutExpired, OSError):
        return False
    return bool(out.strip())


def pc_service_launcher() -> Path | None:
    for name in ("run3D.sh", "runService.sh"):
        p = PC_SERVICE_DIR / name
        if p.is_file():
            return p
    return None


def parse_probe_output(text: str) -> dict:
    """Summarise ``scripts/xr_record.py --probe`` output: last frame's head/controller validity."""
    frames = [ln for ln in text.splitlines() if ln.startswith("t=")]
    if not frames:
        return {"frames": 0, "head": False, "ctrl_l": False, "ctrl_r": False, "device": None}
    last = frames[-1]
    dev = re.search(r"device found\s*\n?\s*(\S+)", text)
    return {"frames": len(frames), "head": "head=ok" in last, "ctrl_l": "ctrlL=ok" in last, "ctrl_r": "ctrlR=ok" in last,
            "device": dev.group(1) if dev else None}


def probe_command() -> list:
    return ["python3", str(REPO_ROOT / "scripts" / "xr_record.py"), "--probe"]
