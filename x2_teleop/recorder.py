"""Robot-side data recording: rosbag2 (MCAP) on the X2's development unit, driven over ssh, fetched with rsync.

Why on the robot: cameras, LiDAR and joint states are published on the robot's internal wired network.  A laptop
subscriber loses most frames of the raw depth image and the LiDAR cloud (large fragmented UDP messages, >100 MB/s
in total) and the vendor docs say not to subscribe raw images across compute units.  ``ros2 bag record`` on the
development unit keeps the publishers' rates (measured there: arm state 500 Hz, depth 30 Hz, LiDAR 10 Hz, JPEG
cameras 10/30 Hz) and writes to its NVMe; the laptop starts/stops it over ssh and pulls the bag afterwards.

Everything here is plain Python (no Qt, no ROS): shell scripts are built as strings, outputs are parsed.  The GUI
(``x2_teleop.gui.record_runner``) and ``scripts/x2_record.py`` run them.

Session layout on the robot (``RecordConfig.remote_dir``) and, after a fetch, under the laptop's record directory::

    <session>/                  session = <tag>_<YYYYmmdd_HHMMSS>
      bag/                      rosbag2 directory: metadata.yaml + bag_0.mcap (+ bag_1… when split)
      record.log                ros2 bag record output
      record.pid                pid of the recorder while it runs
      topics.txt                the requested topics (one per line)
      xr_<session>.npz/.json    (laptop side) the PICO frames the teleop node recorded during the same session
"""
from __future__ import annotations

import re
import shlex
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import yaml

# ROS environment on the robot's development unit: system ROS 2 Humble + the vendor's message package
# (/agibot/software/common is an ament prefix with aimdk_msgs; nothing is installed or changed there).
DEFAULT_REMOTE_ENV = ("source /opt/ros/humble/setup.bash && "
                      "export AMENT_PREFIX_PATH=/agibot/software/common:$AMENT_PREFIX_PATH "
                      "LD_LIBRARY_PATH=/agibot/software/common/lib:$LD_LIBRARY_PATH "
                      "PYTHONPATH=/agibot/software/common/local/lib/python3.10/dist-packages:$PYTHONPATH")
DEFAULT_SSH_OPTIONS = ("-o", "BatchMode=yes", "-o", "ConnectTimeout=6", "-o", "StrictHostKeyChecking=accept-new",
                       "-o", "HostKeyAlias=x2_soc1")           # one host-key entry for the cable and the Wi-Fi address
_TAG_RE = re.compile(r"[^A-Za-z0-9_.-]+")
_PROGRESS_RE = re.compile(r"\s(\d{1,3})%\s")


@dataclass(frozen=True)
class RecordTopic:
    label: str
    topic: str
    default: bool = True

    def __post_init__(self):
        if not self.topic.startswith("/") or not self.label:
            raise ValueError(f"record.topics: need a label and an absolute topic name, got {self.label!r} {self.topic!r}")


@dataclass
class RecordConfig:
    """``record:`` section of the config: where/how to record on the robot and the catalogue the operator picks from."""
    ssh_user: str = "agi"
    remote_dir: str = "/home/agi/x2_records"
    remote_env: str = DEFAULT_REMOTE_ENV
    storage: str = "mcap"
    max_cache_size: int = 536870912      # bytes per rosbag2 cache buffer (two buffers): absorbs bursts without dropping
    max_bag_size: int = 0                # bytes before the bag is split (0 = one file)
    ssh_options: tuple = DEFAULT_SSH_OPTIONS
    topics: tuple = ()                   # RecordTopic catalogue

    def __post_init__(self):
        if not self.remote_dir.startswith("/"):
            raise ValueError("record.remote_dir must be an absolute path on the robot")
        if self.storage not in ("mcap", "sqlite3"):
            raise ValueError("record.storage must be mcap or sqlite3")
        if int(self.max_cache_size) < 1_000_000 or int(self.max_bag_size) < 0:
            raise ValueError("record.max_cache_size must be ≥ 1 MB and max_bag_size ≥ 0")
        self.topics = tuple(t if isinstance(t, RecordTopic) else RecordTopic(**t) for t in self.topics)
        self.ssh_options = tuple(str(o) for o in self.ssh_options)
        seen = set()
        for t in self.topics:
            if t.topic in seen:
                raise ValueError(f"record.topics: duplicate topic {t.topic}")
            seen.add(t.topic)

    def default_topics(self) -> list:
        return [t.topic for t in self.topics if t.default]

    def label_for(self, topic: str) -> str:
        for t in self.topics:
            if t.topic == topic:
                return t.label
        return topic

    def known(self, topics) -> list:
        """The requested topics in catalogue order, plus unknown ones (typed by hand) at the end."""
        req = list(dict.fromkeys(str(t) for t in topics))
        ordered = [t.topic for t in self.topics if t.topic in req]
        return ordered + [t for t in req if t not in ordered]


def session_name(tag: str, now: datetime | None = None) -> str:
    tag = _TAG_RE.sub("_", (tag or "").strip()).strip("_") or "episode"
    return f"{tag}_{(now or datetime.now()):%Y%m%d_%H%M%S}"


def session_dir(cfg: RecordConfig, session: str) -> str:
    if "/" in session or session in ("", ".", ".."):
        raise ValueError(f"bad session name {session!r}")
    return f"{cfg.remote_dir.rstrip('/')}/{session}"


def ssh_argv(cfg: RecordConfig, host: str, script: str) -> list:
    """``ssh user@host '<script>'`` — the script runs in the robot's login shell as one argument."""
    return ["ssh", *cfg.ssh_options, f"{cfg.ssh_user}@{host}", script]


def ssh_command_string(cfg: RecordConfig) -> str:
    """The ssh invocation for rsync's ``-e`` (same options as ssh_argv)."""
    return " ".join(shlex.quote(a) for a in ("ssh", *cfg.ssh_options))


def record_argv(cfg: RecordConfig, bag_dir: str, topics) -> list:
    args = ["ros2", "bag", "record", "-s", cfg.storage, "-o", bag_dir, "--max-cache-size", str(int(cfg.max_cache_size))]
    if int(cfg.max_bag_size) > 0:
        args += ["-b", str(int(cfg.max_bag_size))]
    return args + list(topics)


def start_script(cfg: RecordConfig, session: str, topics) -> str:
    """Start ``ros2 bag record`` detached on the robot; prints ``STARTED pid=<pid> dir=<dir>`` or ``FAILED`` + the log."""
    topics = cfg.known(topics)
    if not topics:
        raise ValueError("no topics selected")
    d = shlex.quote(session_dir(cfg, session))
    rec = " ".join(shlex.quote(a) for a in record_argv(cfg, session_dir(cfg, session) + "/bag", topics))
    return (f"set -e; D={d}; mkdir -p \"$D\"; cd \"$D\"; printf '%s\\n' {' '.join(shlex.quote(t) for t in topics)} > topics.txt; "
            f"{cfg.remote_env}; "
            f"nohup {rec} > \"$D/record.log\" 2>&1 < /dev/null & echo $! > \"$D/record.pid\"; sleep 2; "
            f"if kill -0 \"$(cat \"$D/record.pid\")\" 2>/dev/null; then echo \"STARTED pid=$(cat \"$D/record.pid\") dir=$D\"; "
            f"else echo FAILED; cat \"$D/record.log\"; exit 1; fi")


def stop_script(cfg: RecordConfig, session: str, wait_s: float = 90.0) -> str:
    """SIGINT the recorder (same as Ctrl+C: flushes the cache, writes metadata.yaml), then print metadata / size / log tail."""
    d = shlex.quote(session_dir(cfg, session))
    n = max(1, int(wait_s / 0.5))
    return (f"D={d}; cd \"$D\" 2>/dev/null || {{ echo NO_SESSION; exit 2; }}; P=$(cat record.pid 2>/dev/null || echo 0); "
            f"if kill -0 \"$P\" 2>/dev/null; then kill -INT \"$P\"; for i in $(seq 1 {n}); do kill -0 \"$P\" 2>/dev/null || break; sleep 0.5; done; fi; "
            f"if kill -0 \"$P\" 2>/dev/null; then kill -TERM \"$P\"; sleep 1; echo KILLED; fi; "
            # the robot's Fast DDS build logs every topic match as a [Warning] (~35 kB/s): keep only rosbag2's own lines
            f"grep -vE '\\[(RTPS_[A-Z_]+|HOSTID)\\]' record.log > record.log.tmp 2>/dev/null && mv record.log.tmp record.log; "
            f"echo '=== metadata ==='; cat bag/metadata.yaml 2>/dev/null || echo NO_METADATA; "
            f"echo '=== size ==='; du -sb bag 2>/dev/null | cut -f1; echo '=== log ==='; tail -n 5 record.log 2>/dev/null")


def status_script(cfg: RecordConfig, session: str) -> str:
    d = shlex.quote(session_dir(cfg, session))
    return (f"D={d}; cd \"$D\" 2>/dev/null || {{ echo STATE=NO_SESSION; exit 0; }}; P=$(cat record.pid 2>/dev/null || echo 0); "
            f"if kill -0 \"$P\" 2>/dev/null; then echo STATE=RUNNING; else echo STATE=STOPPED; fi; "
            f"echo SIZE=$(du -sb bag 2>/dev/null | cut -f1); echo FREE=$(df -B1 --output=avail \"$D\" 2>/dev/null | tail -n 1)")


def list_script(cfg: RecordConfig) -> str:
    d = shlex.quote(cfg.remote_dir)
    return (f"cd {d} 2>/dev/null || exit 0; for s in $(ls -1 | sort); do [ -d \"$s\" ] || continue; "
            f"echo \"$s $(du -sb \"$s\" | cut -f1) $(if kill -0 \"$(cat \"$s/record.pid\" 2>/dev/null || echo 0)\" 2>/dev/null; then echo RUNNING; else echo stopped; fi)\"; done")


def parse_kv(text: str) -> dict:
    out = {}
    for line in text.splitlines():
        if "=" in line and not line.startswith("="):
            k, v = line.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def parse_start_output(text: str):
    """→ (pid, remote dir) or None when the recorder did not start."""
    m = re.search(r"STARTED pid=(\d+) dir=(\S+)", text)
    return (int(m.group(1)), m.group(2)) if m else None


@dataclass
class BagSummary:
    duration_s: float = 0.0
    size_bytes: int = 0
    message_count: int = 0
    topics: dict = field(default_factory=dict)      # topic → (type, count)
    killed: bool = False
    log_tail: str = ""


def parse_metadata(yaml_text: str) -> BagSummary:
    """rosbag2 ``metadata.yaml`` → BagSummary (duration, per-topic counts)."""
    data = yaml.safe_load(yaml_text) or {}
    info = data.get("rosbag2_bagfile_information", {})
    s = BagSummary(duration_s=float(info.get("duration", {}).get("nanoseconds", 0)) / 1e9,
                   message_count=int(info.get("message_count", 0)))
    for e in info.get("topics_with_message_count", []) or []:
        tm = e.get("topic_metadata", {})
        s.topics[str(tm.get("name"))] = (str(tm.get("type", "")), int(e.get("message_count", 0)))
    return s


def parse_stop_output(text: str) -> BagSummary | None:
    """Output of ``stop_script`` → BagSummary, or None when there was no session / no metadata."""
    if "NO_SESSION" in text.split("=== metadata ===")[0]:
        return None
    try:
        _, rest = text.split("=== metadata ===", 1)
        meta, rest = rest.split("=== size ===", 1)
    except ValueError:
        return None
    if "NO_METADATA" in meta:
        return None
    size, _, log = rest.partition("=== log ===")
    s = parse_metadata(meta)
    s.size_bytes = int(size.strip() or 0) if size.strip().isdigit() else 0
    s.killed = "KILLED" in text.split("=== metadata ===")[0]
    s.log_tail = log.strip()
    return s


def summarize(cfg: RecordConfig, requested, summary: BagSummary) -> list:
    """Per-topic rows (label, topic, type, count, Hz) for the requested topics — a 0 shows a topic that never arrived.

    Hz = count / bag duration: a lower bound, because metadata.yaml has no per-topic time span (a TRANSIENT_LOCAL
    topic can contribute an older first sample).  ``scripts/bag_info.py`` on the fetched MCAP gives exact per-topic rates.
    """
    rows = []
    dur = summary.duration_s
    for t in cfg.known(requested):
        typ, n = summary.topics.get(t, ("", 0))
        rows.append({"topic": t, "label": cfg.label_for(t), "type": typ.split("/")[-1], "count": n,
                     "hz": (n / dur) if dur > 0 else 0.0})
    for t, (typ, n) in summary.topics.items():                 # recorded but not requested (should not happen)
        if t not in cfg.known(requested):
            rows.append({"topic": t, "label": t, "type": typ.split("/")[-1], "count": n, "hz": (n / dur) if dur > 0 else 0.0})
    return rows


def format_rows(rows, summary: BagSummary | None = None) -> str:
    w = max([len(r["topic"]) for r in rows] + [20])
    lines = [f"{'topic':{w}s} {'msgs':>7s} {'Hz':>7s}"]
    for r in rows:
        lines.append(f"{r['topic']:{w}s} {r['count']:7d} {r['hz']:7.1f}")
    if summary is not None:
        lines.append(f"{'total':{w}s} {summary.message_count:7d}   {summary.duration_s:.1f} s   {summary.size_bytes / 1e6:.0f} MB")
    return "\n".join(lines)


def fetch_argv(cfg: RecordConfig, host: str, session: str, local_root) -> list:
    """rsync the whole session directory to ``<local_root>/<session>/`` (resumable; progress on stdout)."""
    dest = Path(local_root).expanduser() / session
    return ["rsync", "-a", "--info=progress2", "--no-inc-recursive", "-e", ssh_command_string(cfg),
            f"{cfg.ssh_user}@{host}:{session_dir(cfg, session)}/", str(dest) + "/"]


def parse_rsync_progress(line: str):
    """``--info=progress2`` line → percent (int) or None."""
    m = _PROGRESS_RE.search(" " + line + " ")
    return int(m.group(1)) if m else None


def human_bytes(n: float) -> str:
    n = float(n)
    for unit in ("B", "kB", "MB", "GB", "TB"):
        if n < 1000 or unit == "TB":
            return f"{n:.0f} {unit}" if unit in ("B", "kB") else f"{n:.1f} {unit}"
        n /= 1000.0
    return f"{n:.1f} TB"
