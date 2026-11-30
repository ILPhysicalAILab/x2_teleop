"""Run scripts/upper_body_teleop_node.py as a child process and parse its status lines."""
from __future__ import annotations

import os
import re
import signal
import time
from dataclasses import dataclass, field

from PyQt5.QtCore import QObject, QProcess, QProcessEnvironment, pyqtSignal

STATUS_RE = re.compile(
    r"\]: (?P<status>[A-Z_]+)\s+(?P<hz>\d+)Hz mode=(?P<mode>\S+?)(?P<gated>\(GATED\))? hold=(?P<hold>\d)"
    r"(?: valid=(?P<vl>\d)/(?P<vr>\d) clutch=(?P<cl>\d)/(?P<cr>\d) ik_err=(?P<il>[\d.]+)/(?P<ir>[\d.]+)cm"
    r" ori_err=(?P<ol>\d+)/(?P<or>\d+)° grip=(?P<gl>[\d.]+)/(?P<gr>[\d.]+) cmd-meas=(?P<track>\S+))?"
    r"(?: xr=(?P<xr>\w+) v=\((?P<vf>[+-][\d.]+) m/s, (?P<vlat>[+-][\d.]+) m/s, (?P<va>[+-][\d.]+) rad/s\))?")
EVENT_RE = re.compile(r"\]: (?P<msg>(MC action_desc:|walk mode|leaving walk|calibrate →|master hold|RESYNC|SetMcAction|"
                      r"SetMcInputSource|streaming|--max-seconds|replay finished|recorded|no HAL|robot is not upright).*)")


@dataclass
class NodeStatus:
    running: bool = False
    state: str = "-"             # TELEOP status word (OK/RAMP/HOLD…) or WALK
    hz: int = 0
    mode: str = "-"
    gated: bool = False
    hold: bool = False
    valid: tuple = (0, 0)
    clutch: tuple = (0, 0)
    ik_err_cm: tuple = (0.0, 0.0)
    grip: tuple = (0.0, 0.0)
    track: str = "-"
    xr: str = "-"
    velocity: tuple = (0.0, 0.0, 0.0)
    last_line_t: float = 0.0
    events: list = field(default_factory=list)


def parse_status_line(line: str, st: NodeStatus | None = None) -> NodeStatus | None:
    """Update ``st`` from one node log line; returns the status when the line carried one."""
    m = STATUS_RE.search(line)
    if not m:
        return None
    st = st or NodeStatus()
    d = m.groupdict()
    st.state = d["status"]
    st.hz = int(d["hz"])
    st.mode = d["mode"]
    st.gated = bool(d["gated"])
    st.hold = d["hold"] == "1"
    if d["vl"] is not None:
        st.valid = (int(d["vl"]), int(d["vr"]))
        st.clutch = (int(d["cl"]), int(d["cr"]))
        st.ik_err_cm = (float(d["il"]), float(d["ir"]))
        st.grip = (float(d["gl"]), float(d["gr"]))
        st.track = d["track"]
    if d["xr"] is not None:
        st.xr = d["xr"]
        st.velocity = (float(d["vf"]), float(d["vlat"]), float(d["va"]))
    st.last_line_t = time.time()
    return st


def parse_event_line(line: str) -> str | None:
    m = EVENT_RE.search(line)
    return m.group("msg") if m else None


class NodeRunner(QObject):
    """QProcess wrapper: start/stop (SIGINT) the node, stream its log, emit parsed status."""
    log_line = pyqtSignal(str)
    status_changed = pyqtSignal(object)        # NodeStatus
    node_event = pyqtSignal(str)             # (not 'event': that name is QObject.event and must stay callable)
    finished = pyqtSignal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.proc = QProcess(self)
        self.proc.setProcessChannelMode(QProcess.MergedChannels)
        self.proc.readyReadStandardOutput.connect(self._on_output)
        self.proc.finished.connect(self._on_finished)
        self.status = NodeStatus()
        self._buf = ""

    @property
    def running(self) -> bool:
        return self.proc.state() != QProcess.NotRunning

    def start(self, argv: list, extra_env: dict, cwd: str):
        if self.running:
            return False
        env = QProcessEnvironment.systemEnvironment()
        for k, v in extra_env.items():
            if v is None:
                env.remove(k)                   # explicit unset
            else:
                env.insert(k, str(v))
        env.insert("PYTHONUNBUFFERED", "1")
        self.proc.setProcessEnvironment(env)
        self.proc.setWorkingDirectory(cwd)
        self.status = NodeStatus(running=True)
        self.proc.start(argv[0], argv[1:])
        ok = self.proc.waitForStarted(5000)
        if not ok:
            self.status.running = False
        self.status_changed.emit(self.status)
        return ok

    def stop(self, grace_s: float = 6.0):
        """Ctrl+C semantics: the node stops publishing / zeroes velocity itself."""
        if not self.running:
            return
        pid = int(self.proc.processId())
        if pid > 0:
            os.kill(pid, signal.SIGINT)
        if not self.proc.waitForFinished(int(grace_s * 1000)):
            self.proc.terminate()
            if not self.proc.waitForFinished(3000):
                self.proc.kill()

    def _on_output(self):
        data = bytes(self.proc.readAllStandardOutput()).decode("utf-8", errors="replace")
        self._buf += data
        while "\n" in self._buf:
            line, self._buf = self._buf.split("\n", 1)
            line = line.rstrip()
            if not line:
                continue
            self.log_line.emit(line)
            if parse_status_line(line, self.status) is not None:
                self.status_changed.emit(self.status)
            ev = parse_event_line(line)
            if ev:
                self.status.events.append(ev)
                self.node_event.emit(ev)

    def _on_finished(self, code, _status):
        self.status.running = False
        self.status_changed.emit(self.status)
        self.finished.emit(int(code))
