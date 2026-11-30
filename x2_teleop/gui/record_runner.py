"""Drive the robot-side recording (x2_teleop/recorder.py) from the GUI: ssh start / status / stop, rsync fetch.

One ``QProcess`` at a time; every step emits ``state_changed(RecordState)`` and log lines.  Nothing here blocks
the GUI thread: ssh/rsync run as child processes and their output is parsed on completion.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from pathlib import Path

from PyQt5.QtCore import QObject, QProcess, QTimer, pyqtSignal

from ..recorder import (BagSummary, RecordConfig, fetch_argv, parse_kv, parse_rsync_progress, parse_start_output,
                        parse_stop_output, session_dir, ssh_argv, start_script, status_script, stop_script, summarize)

PHASES = ("idle", "starting", "recording", "stopping", "stopped", "fetching", "fetched", "error")


@dataclass
class RecordState:
    phase: str = "idle"
    session: str | None = None
    host: str = ""
    remote_dir: str = ""
    topics: list = field(default_factory=list)
    started_t: float = 0.0
    size_bytes: int = 0
    free_bytes: int | None = None
    summary: BagSummary | None = None
    rows: list = field(default_factory=list)
    local_dir: str | None = None
    fetch_pct: int = 0
    error: str = ""
    with_node: bool = False          # started together with the teleop node (stopped with it)

    @property
    def elapsed_s(self) -> float:
        return (time.time() - self.started_t) if self.started_t else 0.0


class RecordRunner(QObject):
    state_changed = pyqtSignal(object)      # RecordState
    log_line = pyqtSignal(str)

    def __init__(self, cfg: RecordConfig, parent=None, poll_s: float = 3.0):
        super().__init__(parent)
        self.cfg = cfg
        self.state = RecordState()
        self.proc: QProcess | None = None
        self._op = None
        self._out = ""
        self.poll_timer = QTimer(self)
        self.poll_timer.timeout.connect(self._poll)
        self.poll_timer.setInterval(int(poll_s * 1000))

    # ---- public --------------------------------------------------------------------------------
    @property
    def busy(self) -> bool:
        return self.proc is not None

    @property
    def recording(self) -> bool:
        return self.state.phase in ("starting", "recording", "stopping")

    def start(self, host: str, session: str, topics, with_node: bool = False) -> bool:
        if self.busy or self.recording:
            return False
        topics = list(topics)
        self.state = RecordState(phase="starting", session=session, host=host, remote_dir=session_dir(self.cfg, session),
                                 topics=topics, with_node=with_node)
        self._emit()
        self.log_line.emit(f"record: starting ros2 bag record on {host}:{self.state.remote_dir} ({len(topics)} topics)")
        self._run("start", ssh_argv(self.cfg, host, start_script(self.cfg, session, topics)))
        return True

    def stop(self) -> bool:
        if self.state.phase not in ("recording",) or self.busy and self._op != "status":
            if self.state.phase == "recording" and self.busy:      # a status poll is in flight: stop right after it
                self._stop_after_poll = True
                return True
            return False
        self._do_stop()
        return True

    def fetch(self, local_root) -> bool:
        if self.busy or self.state.phase not in ("stopped", "fetched", "error") or not self.state.session:
            return False
        self.state.phase = "fetching"
        self.state.fetch_pct = 0
        self.state.local_dir = str(Path(local_root).expanduser() / self.state.session)
        Path(self.state.local_dir).mkdir(parents=True, exist_ok=True)
        self._emit()
        argv = fetch_argv(self.cfg, self.state.host, self.state.session, local_root)
        self.log_line.emit("record: fetching → " + self.state.local_dir)
        self._run("fetch", argv)
        return True

    def shutdown(self):
        self.poll_timer.stop()
        if self.proc is not None:
            self.proc.kill()
            self.proc = None

    # ---- internals -----------------------------------------------------------------------------
    _stop_after_poll = False

    def _emit(self):
        self.state_changed.emit(self.state)

    def _run(self, op: str, argv: list):
        self._op = op
        self._out = ""
        p = QProcess(self)
        p.setProcessChannelMode(QProcess.MergedChannels)
        p.readyReadStandardOutput.connect(self._on_output)
        p.finished.connect(self._on_finished)
        self.proc = p
        p.start(argv[0], argv[1:])

    def _on_output(self):
        if self.proc is None:
            return
        chunk = bytes(self.proc.readAllStandardOutput()).decode("utf-8", errors="replace")
        self._out += chunk
        if self._op == "fetch":
            for piece in chunk.replace("\r", "\n").split("\n"):
                pct = parse_rsync_progress(piece)
                if pct is not None and pct != self.state.fetch_pct:
                    self.state.fetch_pct = pct
                    self._emit()

    def _on_finished(self, code, _status):
        out, op = self._out, self._op
        self.proc = None
        self._op = None
        st = self.state
        if op == "start":
            started = parse_start_output(out)
            if code == 0 and started:
                st.phase, st.started_t = "recording", time.time()
                self.log_line.emit(f"record: RUNNING pid {started[0]} — {st.remote_dir}")
                self.poll_timer.start()
            else:
                st.phase, st.error = "error", (out.strip().splitlines() or ["ssh failed"])[-1]
                self.log_line.emit("record: START FAILED (ssh exit %s)\n%s" % (code, out.strip()[-800:]))
        elif op == "status":
            kv = parse_kv(out)
            if kv.get("SIZE", "").isdigit():
                st.size_bytes = int(kv["SIZE"])
            if kv.get("FREE", "").isdigit():
                st.free_bytes = int(kv["FREE"])
            if kv.get("STATE") == "STOPPED" and st.phase == "recording":
                self.log_line.emit("record: the recorder exited on its own — collecting the result")
                self._do_stop()
                return
            if self._stop_after_poll:
                self._stop_after_poll = False
                self._do_stop()
                return
        elif op == "stop":
            self.poll_timer.stop()
            summary = parse_stop_output(out)
            if summary is None:
                st.phase, st.error = "error", "no bag metadata (the recorder did not write anything?)"
                self.log_line.emit("record: STOP — no metadata\n" + out.strip()[-800:])
            else:
                st.phase, st.summary, st.size_bytes = "stopped", summary, summary.size_bytes
                st.rows = summarize(self.cfg, st.topics, summary)
                missing = [r["topic"] for r in st.rows if r["count"] == 0]
                self.log_line.emit(f"record: stopped — {summary.message_count} msgs, {summary.duration_s:.1f} s, "
                                   f"{summary.size_bytes / 1e6:.0f} MB" + (f"; NO messages on {missing}" if missing else "")
                                   + (" (recorder had to be killed)" if summary.killed else ""))
        elif op == "fetch":
            if code == 0:
                st.phase, st.fetch_pct = "fetched", 100
                self.log_line.emit("record: fetched → " + str(st.local_dir))
            else:
                st.phase, st.error = "error", f"rsync exit {code}"
                self.log_line.emit(f"record: FETCH FAILED (rsync exit {code})\n" + out.strip()[-800:])
        self._emit()

    def _do_stop(self):
        self.poll_timer.stop()
        self.state.phase = "stopping"
        self._emit()
        self.log_line.emit("record: stopping (flushing the bag)…")
        self._run("stop", ssh_argv(self.cfg, self.state.host, stop_script(self.cfg, self.state.session)))

    def _poll(self):
        if self.busy or self.state.phase != "recording":
            return
        self._run("status", ssh_argv(self.cfg, self.state.host, status_script(self.cfg, self.state.session)))
