"""Operator window: NETWORK · TELEOP · SETTINGS · ROBOT VISION (left) — ROBOT · DATA RECORD · LOG (right)."""
from __future__ import annotations

import os
import time
from datetime import datetime
from pathlib import Path

import subprocess

from PyQt5.QtCore import QProcess, QSize, Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QImage, QPixmap
from PyQt5.QtWidgets import (QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QGridLayout, QGroupBox, QHBoxLayout,
                             QLabel, QLineEdit, QListWidget, QListWidgetItem, QMainWindow, QMessageBox, QPlainTextEdit, QPushButton,
                             QScrollArea, QSizePolicy, QVBoxLayout, QWidget)

from .. import __version__
from ..config import REPO_ROOT, load_config
from ..netcfg import RouteStatus, add_wifi_route, route_status
from ..recorder import format_rows, human_bytes, session_name, ssh_argv, stop_script
from .node_runner import NodeRunner, NodeStatus
from .record_runner import RecordRunner, RecordState
from .probes import parse_probe_output, pc_service_launcher, pc_service_running, ping_ms, probe_command
from .ros_monitor import RobotStatus, RosMonitor
from .settings import (TARGET_LABELS, TARGETS, USER_CONFIG_FILE, GuiSettings, network, node_command, node_environment, record,
                       save_settings, teleop_input_source, vision, write_user_config)

MC_STATUS_NAMES = {0: "IDLE", 100: "RUNNING", 200: "TRANSITION"}
HAND_TYPE_CHOICES = (("Auto (ask the robot)", "auto"), ("OmniHand", "omnihand"), ("OmniPicker", "omnipicker"))
LOGO_FILE = REPO_ROOT / "assets" / "IL_Robotics_logo_white.png"
CONTROLS_HINT = ("사이드 그립 = 팔 제어 (쥔 동안 그 팔이 손을 따라오고, 놓으면 그 자리에 멈춤)   ·   트리거 = 손 쥐기 / 놓기 (한 번 당기면 쥔 채 유지, 다시 당기면 놓음)   ·   "
                 "X = 방향 보정 (양손을 앞으로 나란히 들고 누름)\n"
                 "A = 팔 일시정지 / 재개 (현재 자세 유지, 컨트롤러 무시)   ·   B = 보행 모드 전환 (왼쪽 스틱 이동, 오른쪽 스틱 회전)")


def _label(text="", role=None, align=None):
    lb = QLabel(text)
    if role:
        lb.setProperty("role", role)
    if align is not None:
        lb.setAlignment(align)
    return lb


def _set_role(widget, role):
    widget.setProperty("role", role)
    widget.style().unpolish(widget)
    widget.style().polish(widget)


class PingWorker(QThread):
    """Every 2 s: ICMP round trip to the robot and the kernel route to the robot subnet (never blocks the GUI thread)."""
    result = pyqtSignal(object)      # (ping ms | None, RouteStatus | None)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.ip = None
        self.check_route = False
        self.expect_gateway = None
        self._stop = False

    def run(self):
        while not self._stop:
            ip = self.ip
            ms = ping_ms(ip) if ip else None
            rs = route_status(network(), self.expect_gateway) if self.check_route else None
            self.result.emit((ms, rs))
            for _ in range(20):
                if self._stop:
                    return
                time.sleep(0.1)

    def stop(self):
        self._stop = True
        self.wait(3000)


class MainWindow(QMainWindow):
    _last_source: str | None = None             # MC control source last shown (logged on change)
    def __init__(self, settings: GuiSettings, start_monitor: bool = True):
        super().__init__()
        self.s = settings
        self.cfg = load_config()
        self.monitor: RosMonitor | None = None
        self.monitor_enabled = start_monitor
        self.robot = RobotStatus()
        self.route: RouteStatus | None = None
        self.runner = NodeRunner(self)
        self.runner.log_line.connect(self._append_log)
        self.runner.status_changed.connect(self._on_node_status)
        self.runner.node_event.connect(lambda m: self._append_log(f"[event] {m}"))
        self.runner.finished.connect(self._on_node_finished)
        self.probe_proc: QProcess | None = None
        self.rec = RecordRunner(record(), self)              # robot-side rosbag2 recording (DATA RECORD panel)
        self.rec.state_changed.connect(self._on_rec_state)
        self.rec.log_line.connect(self._append_log)
        self.setWindowTitle("IL ROBOTICS — X2 Teleop")
        self._build()
        self.resize(self._initial_size())
        self._load_settings_into_widgets()
        self.ping = PingWorker(self)
        self.ping.result.connect(self._on_ping)
        self._configure_ping()
        self.ping.start()
        self.svc_timer = QTimer(self)
        self.svc_timer.timeout.connect(self._refresh_pc_service)
        self.svc_timer.start(3000)
        self._refresh_pc_service()
        self.stale_timer = QTimer(self)
        self.stale_timer.timeout.connect(self._refresh_connection_labels)
        self.stale_timer.start(1000)
        if start_monitor:
            self._start_monitor()

    # ---- layout ----------------------------------------------------------------------------
    PREFERRED_SIZE = QSize(1180, 1000)

    def _initial_size(self) -> QSize:
        """Preferred size clamped to the screen the window opens on (the content scrolls when the window is smaller)."""
        screen = QApplication.primaryScreen()
        if screen is None:
            return self.PREFERRED_SIZE
        avail = screen.availableGeometry()
        return QSize(min(self.PREFERRED_SIZE.width(), avail.width() - 40), min(self.PREFERRED_SIZE.height(), avail.height() - 60))

    def _build(self):
        root = QWidget()
        scroll = QScrollArea()                      # the window stays resizable below the panels' minimum height
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setWidget(root)
        self.setCentralWidget(scroll)
        self.content = root
        outer = QVBoxLayout(root)
        outer.setContentsMargins(18, 10, 18, 8)
        outer.setSpacing(8)
        head = QHBoxLayout()
        if LOGO_FILE.is_file():
            logo = QLabel()
            logo.setPixmap(QPixmap(str(LOGO_FILE)))
            logo.setToolTip("IL ROBOTICS")
            head.addWidget(logo)
        else:
            head.addWidget(_label("IL ROBOTICS", "title"))
        head.addSpacing(16)
        head.addWidget(_label("X2 Ultra Teleop", "dim"))
        head.addStretch(1)
        self.lb_clock = _label("", "dim")
        head.addWidget(self.lb_clock)
        outer.addLayout(head)
        cols = QHBoxLayout()
        outer.addLayout(cols, 1)
        left, right = QVBoxLayout(), QVBoxLayout()
        cols.addLayout(left, 5)
        cols.addLayout(right, 6)
        left.addWidget(self._build_network())
        left.addWidget(self._build_teleop())
        left.addWidget(self._build_settings())
        left.addWidget(self._build_vision(), 1)
        right.addWidget(self._build_robot())
        right.addWidget(self._build_record())
        right.addWidget(self._build_log(), 1)
        foot = QHBoxLayout()
        foot.addWidget(_label(f"V: {__version__}", "dim"))
        foot.addSpacing(20)
        hint = _label(CONTROLS_HINT, "dim")
        hint.setWordWrap(True)
        foot.addWidget(hint, 1)
        outer.addLayout(foot)
        clock = QTimer(self)
        clock.timeout.connect(lambda: self.lb_clock.setText(datetime.now().strftime("%Y-%m-%d %H:%M:%S")))
        clock.start(1000)

    def _build_network(self):
        g = QGroupBox("NETWORK")
        grid = QGridLayout(g)
        grid.setVerticalSpacing(4)
        self.cb_target = QComboBox()
        for t in TARGETS:
            self.cb_target.addItem(TARGET_LABELS[t], t)
        self.cb_target.currentIndexChanged.connect(self._on_target_changed)
        self.ed_ip = QLineEdit()
        self.ed_ip.setPlaceholderText("robot Wi-Fi address (wifi0 on the site router, see its DHCP list)")
        self.ed_ip.editingFinished.connect(self._on_ip_edited)
        self.bt_reconnect = QPushButton("Reconnect")
        self.bt_reconnect.clicked.connect(self._reconnect)
        self.lb_link = _label("Disconnect", "bad")
        self.lb_ping = _label("", "dim")
        self.lb_domain = _label("", "dim")
        self.lb_route = _label("", "dim")
        self.lb_route.setWordWrap(True)
        self.bt_route = QPushButton("Add route")
        self.bt_route.setToolTip(f"Persist a laptop route {network().wired_subnet} via the robot's Wi-Fi address on the active Wi-Fi "
                                 "connection (nmcli).  Needed once per site router; the robot is not modified.")
        self.bt_route.clicked.connect(self._add_route)
        self.bt_route.setEnabled(False)
        self.lb_svc = _label("unknown", "dim")
        self.bt_svc = QPushButton("Start")
        self.bt_svc.clicked.connect(self._start_pc_service)
        self.bt_probe = QPushButton("Probe PICO")
        self.bt_probe.clicked.connect(self._probe_pico)
        self.lb_probe = _label("Head —   Controller —/—", "dim")
        grid.addWidget(_label("Target:"), 0, 0)
        grid.addWidget(self.cb_target, 0, 1, 1, 2)
        grid.addWidget(_label("Robot IP:"), 1, 0)
        grid.addWidget(self.ed_ip, 1, 1)
        grid.addWidget(self.bt_reconnect, 1, 2)
        grid.addWidget(_label("Status:"), 2, 0)
        hl = QHBoxLayout()
        hl.setSpacing(14)
        hl.addWidget(self.lb_link)
        hl.addWidget(self.lb_ping)
        hl.addWidget(self.lb_domain)
        hl.addStretch(1)
        grid.addLayout(hl, 2, 1, 1, 2)
        grid.addWidget(_label("Route:"), 3, 0)
        grid.addWidget(self.lb_route, 3, 1)
        grid.addWidget(self.bt_route, 3, 2)
        grid.addWidget(_label("PC Service:"), 4, 0)
        hl2 = QHBoxLayout()
        hl2.addWidget(self.lb_svc)
        hl2.addStretch(1)
        hl2.addWidget(self.bt_svc)
        hl2.addWidget(self.bt_probe)
        grid.addLayout(hl2, 4, 1, 1, 2)
        grid.addWidget(_label("PICO:"), 5, 0)
        grid.addWidget(self.lb_probe, 5, 1, 1, 2)
        grid.setColumnStretch(1, 1)
        return g

    def _build_robot(self):
        g = QGroupBox("ROBOT")
        grid = QGridLayout(g)
        grid.setVerticalSpacing(4)
        self.lb_mode = _label("-", "section")
        self.lb_mode_status = _label("", "dim")
        self.lb_posture = _label("pelvis — m   tilt —°", "dim")
        self.lb_hands = _label("hands —", "dim")
        self.lb_arm = _label("arm state — Hz", "dim")
        self.lb_source = _label("—", "dim")
        self.lb_source.setToolTip("Which input source controls the MC: a vendor app (app_proxy = GenieLink / AgiBot Go) or the "
                                  "remote (rc) outranks this teleop — if the mode switch is refused, end that session first")
        grid.addWidget(_label("MC mode:"), 0, 0)
        hl = QHBoxLayout()
        hl.addWidget(self.lb_mode)
        hl.addWidget(self.lb_mode_status)
        hl.addStretch(1)
        grid.addLayout(hl, 0, 1, 1, 3)
        grid.addWidget(_label("Posture:"), 1, 0)
        grid.addWidget(self.lb_posture, 1, 1)
        grid.addWidget(_label("Control source:"), 1, 2)
        grid.addWidget(self.lb_source, 1, 3)
        grid.addWidget(_label("Hands:"), 2, 0)
        grid.addWidget(self.lb_hands, 2, 1)
        grid.addWidget(self.lb_arm, 2, 2, 1, 2)
        self.bt_stand = QPushButton("Stand (SD)")
        self.bt_stand.setToolTip("SetMcAction(STAND_DEFAULT) — only with the robot on its feet")
        self.bt_stand.clicked.connect(lambda: self._request_action("STAND_DEFAULT", confirm=True))
        self.bt_damp = QPushButton("Damping")
        self.bt_damp.setToolTip("SetMcAction(DAMPING_DEFAULT): soft stop, always allowed")
        self.bt_damp.clicked.connect(lambda: self._request_action("DAMPING_DEFAULT", confirm=False))
        self.bt_passive = QPushButton("Passive")
        _set_role(self.bt_passive, "danger")
        self.bt_passive.setToolTip("SetMcAction(PASSIVE_DEFAULT): zero torque — the robot collapses unless supported")
        self.bt_passive.clicked.connect(lambda: self._request_action("PASSIVE_DEFAULT", confirm=True))
        hb = QHBoxLayout()
        hb.addStretch(1)
        for b in (self.bt_stand, self.bt_damp, self.bt_passive):
            b.setEnabled(False)                         # enabled once the MC state is received
            hb.addWidget(b)
        grid.addLayout(hb, 3, 0, 1, 4)
        return g

    def _build_teleop(self):
        g = QGroupBox("TELEOP")
        grid = QGridLayout(g)
        grid.setVerticalSpacing(4)
        self.cb_mode = QComboBox()
        self.cb_mode.addItem("Stand → Upper-body (sd+urs)", "sd+urs")
        self.cb_mode.addItem("Upper-body only (urs; already standing)", "urs")
        self.ck_record = QCheckBox("Record")
        self.ck_walk = QCheckBox("Walk mode (B)")
        self.ck_dry = QCheckBox("Dry-run")
        self.ed_record_dir = QLineEdit()
        self.bt_record_dir = QPushButton("Browse")
        self.bt_record_dir.clicked.connect(self._pick_record_dir)
        self.bt_start = QPushButton("START")
        _set_role(self.bt_start, "primary")
        self.bt_start.clicked.connect(self._start_node)
        self.bt_stop = QPushButton("STOP")
        _set_role(self.bt_stop, "danger")
        self.bt_stop.clicked.connect(self._stop_node)
        self.bt_stop.setEnabled(False)
        self.lb_state = _label("stopped", "dim")
        self.lb_detail = _label("", "dim")
        self.lb_detail.setWordWrap(True)
        grid.addWidget(_label("Mode:"), 0, 0)
        grid.addWidget(self.cb_mode, 0, 1, 1, 3)
        hl = QHBoxLayout()
        hl.setSpacing(22)
        for w in (self.ck_record, self.ck_walk, self.ck_dry):
            hl.addWidget(w)
        hl.addStretch(1)
        grid.addLayout(hl, 1, 0, 1, 4)
        grid.addWidget(_label("Record dir:"), 2, 0)
        grid.addWidget(self.ed_record_dir, 2, 1, 1, 2)
        grid.addWidget(self.bt_record_dir, 2, 3)
        hb = QHBoxLayout()
        hb.addWidget(self.bt_start)
        hb.addWidget(self.bt_stop)
        hb.addStretch(1)
        grid.addLayout(hb, 3, 0, 1, 4)
        grid.addWidget(_label("Status:"), 4, 0)
        grid.addWidget(self.lb_state, 4, 1, 1, 3)
        grid.addWidget(self.lb_detail, 5, 0, 1, 4)
        return g

    def _build_settings(self):
        g = QGroupBox("SETTINGS")
        grid = QGridLayout(g)
        grid.setVerticalSpacing(4)

        def spin(lo, hi, step, decimals=2):
            sb = QDoubleSpinBox()
            sb.setRange(lo, hi)
            sb.setSingleStep(step)
            sb.setDecimals(decimals)
            return sb

        self.sp_hand = spin(0.1, 1.0, 0.05)
        self.sp_clutch = spin(0.2, 2.0, 0.1, 1)
        self.sp_fwd = spin(0.05, 0.8, 0.05)
        self.sp_ang = spin(0.1, 1.0, 0.05)
        self.ck_inv_f = QCheckBox("fwd")
        self.ck_inv_l = QCheckBox("lat")
        self.ck_inv_a = QCheckBox("turn")
        self.bt_hand_mode = QPushButton()               # hand grip mode: one pull = hold (checked) | hold trigger (unchecked)
        self.bt_hand_mode.setCheckable(True)
        self.bt_hand_mode.setToolTip("Click to switch how the index trigger drives the hand.\n"
                                     "One pull = hold: one pull closes the hand and keeps it closed, the next pull opens it.\n"
                                     "Hold trigger: the hand is closed only while the trigger is held.\n"
                                     "Saved immediately; applies at the next START.")
        self.bt_hand_mode.toggled.connect(self._on_hand_mode_toggled)
        self.bt_save = QPushButton("Save")
        self.bt_save.clicked.connect(self._save_settings)
        grid.addWidget(_label("Hand closed scale:"), 0, 0)
        grid.addWidget(self.sp_hand, 0, 1)
        grid.addWidget(_label("Arm scale:"), 0, 2)
        grid.addWidget(self.sp_clutch, 0, 3)
        grid.addWidget(_label("Walk max fwd [m/s]:"), 1, 0)
        grid.addWidget(self.sp_fwd, 1, 1)
        grid.addWidget(_label("Walk max turn [rad/s]:"), 1, 2)
        grid.addWidget(self.sp_ang, 1, 3)
        grid.addWidget(_label("Invert sticks:"), 2, 0)
        hl = QHBoxLayout()
        hl.setSpacing(18)
        for w in (self.ck_inv_f, self.ck_inv_l, self.ck_inv_a):
            hl.addWidget(w)
        hl.addStretch(1)
        hl.addWidget(self.bt_save)
        grid.addLayout(hl, 2, 1, 1, 3)
        grid.addWidget(_label("Hand grip:"), 3, 0)
        grid.addWidget(self.bt_hand_mode, 3, 1)
        self.cb_hand_type = QComboBox()                  # end effector: auto (GetHandType at START) | OmniHand | OmniPicker
        for label, kind in HAND_TYPE_CHOICES:
            self.cb_hand_type.addItem(label, kind)
        self.cb_hand_type.setToolTip("Which end effector is on the wrists.  Auto asks the robot (GetHandType) when the node starts:\n"
                                     "OmniHand → 20 joint targets (hand_sub_mode 2), OmniPicker → one opening value per gripper "
                                     "(hand_sub_mode 1).  Applies at the next START.")
        self.cb_hand_type.currentIndexChanged.connect(self._on_hand_type_changed)
        grid.addWidget(_label("Hand type:"), 3, 2)
        grid.addWidget(self.cb_hand_type, 3, 3)
        return g

    def _on_hand_type_changed(self, _idx):
        if getattr(self, "_loading_settings", False):
            return
        if self._save_settings():
            self._append_log(f"hand type → {self.cb_hand_type.currentText()} (applies at the next START)")

    # ---- DATA RECORD (rosbag2 on the robot's development unit) -------------------------------
    def _build_record(self):
        g = QGroupBox("DATA RECORD")
        v = QVBoxLayout(g)
        v.setSpacing(6)
        self.lst_topics = QListWidget()
        self.lst_topics.setMaximumHeight(150)
        self.lst_topics.setToolTip("Topics recorded on the robot (ros2 bag record, MCAP) at their full publish rate.\n"
                                   "Checked = recorded.  Hover an entry for the topic name.")
        for t in record().topics:
            it = QListWidgetItem(t.label)
            it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
            it.setData(Qt.UserRole, t.topic)
            it.setToolTip(t.topic)
            it.setCheckState(Qt.Checked if t.default else Qt.Unchecked)
            self.lst_topics.addItem(it)
        self.lst_topics.itemChanged.connect(self._rec_on_item_changed)
        v.addWidget(self.lst_topics)
        row = QHBoxLayout()
        row.setSpacing(10)
        row.addWidget(_label("Tag:"))
        self.ed_rec_tag = QLineEdit()
        self.ed_rec_tag.setPlaceholderText("episode")
        self.ed_rec_tag.setMaximumWidth(160)
        self.ed_rec_tag.setToolTip("Session name prefix: <tag>_<date>_<time> on the robot and in the record directory")
        self.ed_rec_tag.editingFinished.connect(lambda: None if getattr(self, "_loading_settings", False) else self._save_settings())
        row.addWidget(self.ed_rec_tag)
        self.ck_rec_with_node = QCheckBox("Record with START/STOP")
        self.ck_rec_with_node.setToolTip("START of the teleop node also starts this recording; STOP (or the node exiting) stops it")
        self.ck_fetch = QCheckBox("Fetch after stop")
        self.ck_fetch.setToolTip("rsync the session from the robot into the record directory when the recording stops")
        for w in (self.ck_rec_with_node, self.ck_fetch):
            w.toggled.connect(lambda _v: None if getattr(self, "_loading_settings", False) else self._save_settings())
            row.addWidget(w)
        self.bt_rec_defaults = QPushButton("Defaults")
        self.bt_rec_defaults.setToolTip("Re-check the catalogue defaults")
        self.bt_rec_defaults.clicked.connect(self._rec_set_defaults)
        row.addStretch(1)
        row.addWidget(self.bt_rec_defaults)
        v.addLayout(row)
        row2 = QHBoxLayout()
        self.bt_rec = QPushButton("● REC")
        _set_role(self.bt_rec, "danger")
        self.bt_rec.setToolTip("Start ros2 bag record on the robot's development unit (ssh) with the checked topics")
        self.bt_rec.clicked.connect(self._rec_start)
        self.bt_rec_stop = QPushButton("■ STOP")
        self.bt_rec_stop.setEnabled(False)
        self.bt_rec_stop.clicked.connect(self._rec_stop)
        self.bt_fetch = QPushButton("Fetch")
        self.bt_fetch.setEnabled(False)
        self.bt_fetch.setToolTip("Copy the last session from the robot into the record directory (rsync, resumable)")
        self.bt_fetch.clicked.connect(self._rec_fetch)
        self.lb_rec = _label("idle", "dim")
        self.lb_rec.setWordWrap(True)
        row2.addWidget(self.bt_rec)
        row2.addWidget(self.bt_rec_stop)
        row2.addWidget(self.bt_fetch)
        row2.addSpacing(8)
        row2.addWidget(self.lb_rec, 1)
        v.addLayout(row2)
        self.tx_rec = QPlainTextEdit()
        self.tx_rec.setReadOnly(True)
        self.tx_rec.setMaximumHeight(110)
        self.tx_rec.setFont(QFont("DejaVu Sans Mono", 8))
        self.tx_rec.setPlaceholderText("per-topic message counts and rates appear here after STOP")
        v.addWidget(self.tx_rec)
        return g

    def _rec_selected_topics(self) -> list:
        return [self.lst_topics.item(i).data(Qt.UserRole) for i in range(self.lst_topics.count())
                if self.lst_topics.item(i).checkState() == Qt.Checked]

    def _rec_set_defaults(self):
        self._loading_settings = True
        try:
            defaults = set(record().default_topics())
            for i in range(self.lst_topics.count()):
                it = self.lst_topics.item(i)
                it.setCheckState(Qt.Checked if it.data(Qt.UserRole) in defaults else Qt.Unchecked)
        finally:
            self._loading_settings = False
        self._save_settings()

    def _rec_on_item_changed(self, _item):
        if not getattr(self, "_loading_settings", False):
            self._save_settings()

    def _refresh_record_enabled(self):
        st = self.rec.state
        busy = self.rec.busy
        self.lst_topics.setEnabled(not self.rec.recording)
        self.bt_rec.setEnabled(not busy and st.phase in ("idle", "stopped", "fetched", "error"))
        self.bt_rec_stop.setEnabled(st.phase == "recording")
        self.bt_fetch.setEnabled(not busy and st.phase in ("stopped", "fetched", "error") and bool(st.session))

    def _rec_start(self, session: str | None = None, with_node: bool = False):
        if not self._save_settings():
            return
        topics = self.s.selected_record_topics()
        if not topics:
            QMessageBox.warning(self, "Record", "No topics checked.")
            return
        session = session or session_name(self.s.record_tag)
        if not self.rec.start(self.s.robot_ip, session, topics, with_node=with_node):
            self._append_log("record: busy — wait for the current step to finish")

    def _rec_stop(self):
        if not self.rec.stop():
            self._append_log("record: nothing to stop")

    def _rec_fetch(self):
        if not self.rec.fetch(self.s.record_dir):
            self._append_log("record: nothing to fetch (or busy)")

    def _refresh_rec_label(self):
        st = self.rec.state
        if st.phase == "recording":
            m, sec = divmod(int(st.elapsed_s), 60)
            free = f"   free {human_bytes(st.free_bytes)}" if st.free_bytes is not None else ""
            self.lb_rec.setText(f"● REC {m:02d}:{sec:02d}   {human_bytes(st.size_bytes)}{free}   {st.session}")
            _set_role(self.lb_rec, "bad")

    def _on_rec_state(self, st: RecordState):
        texts = {"idle": "idle", "starting": "starting on the robot…", "stopping": "stopping — flushing the bag…",
                 "fetching": f"fetching {st.fetch_pct}% → {st.local_dir}", "fetched": f"fetched → {st.local_dir}",
                 "error": f"error: {st.error}"}
        if st.phase == "stopped" and st.summary is not None:
            self.lb_rec.setText(f"stopped   {st.summary.message_count} msgs   {st.summary.duration_s:.1f} s   "
                                f"{human_bytes(st.summary.size_bytes)}   {st.session}")
            _set_role(self.lb_rec, "warn" if any(r["count"] == 0 for r in st.rows) else "ok")
            self.tx_rec.setPlainText(format_rows(st.rows, st.summary))
        elif st.phase == "recording":
            self.tx_rec.setPlainText("")
            self._refresh_rec_label()
        else:
            self.lb_rec.setText(texts.get(st.phase, st.phase))
            _set_role(self.lb_rec, {"error": "bad", "fetched": "ok", "fetching": "warn"}.get(st.phase, "dim"))
        self._refresh_record_enabled()
        if st.phase == "stopped" and self.ck_fetch.isChecked():
            self.rec.fetch(self.s.record_dir)

    def _hand_mode_text(self, toggle: bool) -> str:
        return "One pull = hold" if toggle else "Hold trigger to close"

    def _on_hand_mode_toggled(self, checked: bool):
        """Hand grip button: refresh its face; when the operator clicked it, save at once and say so."""
        self.bt_hand_mode.setText(self._hand_mode_text(checked))
        _set_role(self.bt_hand_mode, "primary" if checked else None)
        if getattr(self, "_loading_settings", False):
            return
        if self._save_settings():
            self._append_log(f"hand grip mode → {self._hand_mode_text(checked)} (applies at the next START)")

    def _build_vision(self):
        g = QGroupBox("ROBOT VISION")
        v = QVBoxLayout(g)
        v.setSpacing(8)
        hl = QHBoxLayout()
        hl.addWidget(_label("Camera:"))
        self.cb_camera = QComboBox()
        for label, topic in vision().topics:
            self.cb_camera.addItem(label, topic)
            self.cb_camera.setItemData(self.cb_camera.count() - 1, topic, Qt.ToolTipRole)
        self.cb_camera.currentIndexChanged.connect(self._on_camera_changed)
        hl.addWidget(self.cb_camera, 1)
        self.bt_cam = QPushButton("OFF")
        self.bt_cam.setCheckable(True)
        self.bt_cam.setToolTip("Subscribe to the selected camera (JPEG) and show it here.  Over Wi-Fi the full topic rate loads "
                               "the robot's link — turn it off when the arms stutter.")
        self.bt_cam.toggled.connect(self._toggle_camera)
        hl.addWidget(self.bt_cam)
        v.addLayout(hl)
        self.lb_video = QLabel("camera off")
        self.lb_video.setAlignment(Qt.AlignCenter)
        self.lb_video.setMinimumSize(160, 90)
        self.lb_video.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.lb_video.setStyleSheet("background: #000000; color: #9a9a9a; border: 1px solid #444444; border-radius: 10px;")
        v.addWidget(self.lb_video, 1)
        self.lb_cam_stats = _label("", "dim")
        v.addWidget(self.lb_cam_stats)
        return g

    def _build_log(self):
        g = QGroupBox("LOG")
        v = QVBoxLayout(g)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(3000)
        self.log.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        v.addWidget(self.log, 1)
        hb = QHBoxLayout()
        hb.addStretch(1)
        bt = QPushButton("Clear")
        bt.clicked.connect(self.log.clear)
        hb.addWidget(bt)
        v.addLayout(hb)
        return g

    # ---- settings <-> widgets --------------------------------------------------------------
    def _load_settings_into_widgets(self):
        s = self.s
        self.cb_target.blockSignals(True)
        self.cb_target.setCurrentIndex(TARGETS.index(s.target))
        self.cb_target.blockSignals(False)
        self._update_ip_field()
        self.cb_mode.setCurrentIndex(0 if s.mode_sequence == "sd+urs" else 1)
        self.ck_record.setChecked(s.record)
        self.ck_walk.setChecked(s.walk_enabled)
        self.ck_dry.setChecked(s.dry_run)
        self.ed_record_dir.setText(s.record_dir)
        self.sp_hand.setValue(s.hand_closed_scale)
        self._loading_settings = True
        try:
            self.bt_hand_mode.setChecked(s.hand_toggle)
            self._on_hand_mode_toggled(s.hand_toggle)      # face even when the state did not change
            self.cb_hand_type.setCurrentIndex(max(0, self.cb_hand_type.findData(s.hand_type)))
            sel = set(s.selected_record_topics())
            for i in range(self.lst_topics.count()):
                it = self.lst_topics.item(i)
                it.setCheckState(Qt.Checked if it.data(Qt.UserRole) in sel else Qt.Unchecked)
            self.ed_rec_tag.setText(s.record_tag)
            self.ck_rec_with_node.setChecked(s.record_with_node)
            self.ck_fetch.setChecked(s.fetch_after_stop)
        finally:
            self._loading_settings = False
        self.sp_clutch.setValue(s.clutch_scale)
        self.sp_fwd.setValue(s.walk_max_forward)
        self.sp_ang.setValue(s.walk_max_angular)
        self.ck_inv_f.setChecked(s.invert_forward)
        self.ck_inv_l.setChecked(s.invert_lateral)
        self.ck_inv_a.setChecked(s.invert_angular)
        self.cb_camera.blockSignals(True)
        self.cb_camera.setCurrentIndex(self.cb_camera.findData(vision().topic_for(s.camera_topic)))
        self.cb_camera.blockSignals(False)
        self._refresh_vision_enabled()

    def _settings_from_widgets(self) -> GuiSettings:
        s = self.s
        wifi_ip = self.ed_ip.text().strip() if self.cb_target.currentData() == "robot_wifi" else s.wifi_robot_ip
        return GuiSettings(target=self.cb_target.currentData(), wifi_robot_ip=wifi_ip,
                           record=self.ck_record.isChecked(), record_dir=self.ed_record_dir.text().strip() or s.record_dir,
                           walk_enabled=self.ck_walk.isChecked(), dry_run=self.ck_dry.isChecked(),
                           mode_sequence=self.cb_mode.currentData(), camera_topic=self.cb_camera.currentData() or "",
                           hand_closed_scale=self.sp_hand.value(), hand_toggle=self.bt_hand_mode.isChecked(),
                           hand_type=self.cb_hand_type.currentData() or "auto",
                           record_topics=self._rec_selected_topics(), record_tag=self.ed_rec_tag.text().strip() or "episode",
                           record_with_node=self.ck_rec_with_node.isChecked(), fetch_after_stop=self.ck_fetch.isChecked(),
                           clutch_scale=self.sp_clutch.value(),
                           walk_max_forward=self.sp_fwd.value(), walk_max_angular=self.sp_ang.value(),
                           invert_forward=self.ck_inv_f.isChecked(), invert_lateral=self.ck_inv_l.isChecked(),
                           invert_angular=self.ck_inv_a.isChecked(), extra=dict(s.extra))

    def _save_settings(self) -> bool:
        try:
            new = self._settings_from_widgets()
        except ValueError as e:
            QMessageBox.warning(self, "Settings", str(e))
            return False
        self.s = new
        save_settings(self.s)
        write_user_config(self.s)
        self._append_log(f"settings saved → {USER_CONFIG_FILE}")
        return True

    def _update_ip_field(self):
        t = self.cb_target.currentData()
        self.ed_ip.blockSignals(True)
        if t == "robot_wifi":
            self.ed_ip.setEnabled(True)
            self.ed_ip.setText(self.s.wifi_ip)
        elif t == "robot_wired":
            self.ed_ip.setEnabled(False)
            self.ed_ip.setText(network().soc1_ip)
        else:
            self.ed_ip.setEnabled(False)
            self.ed_ip.setText("localhost (ROS_DOMAIN_ID 42)")
        self.ed_ip.blockSignals(False)

    # ---- network ---------------------------------------------------------------------------
    def _on_target_changed(self, _idx):
        if self.runner.running:
            QMessageBox.information(self, "Network", "Stop the teleop node before changing the target.")
            self.cb_target.blockSignals(True)
            self.cb_target.setCurrentIndex(TARGETS.index(self.s.target))
            self.cb_target.blockSignals(False)
            return
        self._update_ip_field()
        if self._save_settings():
            self._refresh_vision_enabled()
            self._start_monitor()
        else:
            self.cb_target.blockSignals(True)
            self.cb_target.setCurrentIndex(TARGETS.index(self.s.target))
            self.cb_target.blockSignals(False)
            self._update_ip_field()

    def _on_ip_edited(self):
        if self.cb_target.currentData() == "robot_wifi" and self.ed_ip.text().strip() != self.s.wifi_ip:
            if self._save_settings():
                self._start_monitor()

    def _reconnect(self):
        if self._save_settings():
            self._start_monitor()

    def _configure_ping(self):
        self.ping.ip = self.s.robot_ip
        self.ping.check_route = True
        self.ping.expect_gateway = self.s.wifi_ip if self.s.target == "robot_wifi" else None

    def _start_monitor(self):
        self._configure_ping()
        if not self.monitor_enabled:
            return
        if self.monitor is not None:
            self.monitor.stop()
            self.monitor = None
        env = node_environment(self.s)
        self.monitor = RosMonitor(self.cfg["ros"], env, vision(), self)
        self.monitor.status_changed.connect(self._on_robot_status)
        self.monitor.action_result.connect(lambda a, ok: self._append_log(f"SetMcAction({a}) → {'SUCCESS' if ok else 'FAIL'}"))
        self.monitor.message.connect(self._append_log)
        self.monitor.camera_frame.connect(self._on_camera_frame)
        self.monitor.start()
        self._append_log(f"monitor: target={self.s.target} ip={self.s.robot_ip} domain={env.get('ROS_DOMAIN_ID')}")
        if self.bt_cam.isChecked():
            self.monitor.request_camera(self.cb_camera.currentData())

    def _on_ping(self, payload):
        ms, rs = payload
        self.lb_ping.setText(f"ping {ms:.1f} ms" if ms is not None else "ping —")
        self.route = rs
        if rs is None:
            return
        self.lb_route.setText(rs.detail)
        _set_role(self.lb_route, "ok" if rs.ok else "bad")
        self.bt_route.setEnabled(self.s.target == "robot_wifi" and not rs.ok and not self.runner.running)

    def _add_route(self):
        ip = self.ed_ip.text().strip() or self.s.wifi_ip
        if QMessageBox.question(self, "Route", f"Add a persistent route {network().wired_subnet} via {ip} on the laptop's active Wi-Fi "
                                "connection (nmcli)?  NetworkManager may ask for your password.") != QMessageBox.Yes:
            return
        ok, log = add_wifi_route(network(), ip)
        for line in log:
            self._append_log(line)
        self._append_log("route added — reconnecting" if ok else "route NOT added (run the commands above in a terminal)")
        if ok:
            self._start_monitor()
        else:
            QMessageBox.warning(self, "Route", "Could not add the route; see the log for the nmcli commands.")

    def _on_robot_status(self, st: RobotStatus):
        self.robot = st
        self._refresh_connection_labels()
        self.lb_mode.setText(st.mc_action)
        self.lb_mode_status.setText(MC_STATUS_NAMES.get(st.mc_status, str(st.mc_status) if st.mc_status >= 0 else ""))
        z = f"{st.odom_z:.3f} m" if st.odom_z is not None else "— m"
        tilt = f"{st.tilt_deg:.1f}°" if st.tilt_deg is not None else "—°"
        self.lb_posture.setText(f"pelvis {z}   tilt {tilt}")
        if st.hand_types:
            names = {0: "none", 1: "OmniHand", 2: "OmniPicker", 3: "Leisai", 4: "Lite S", 255: "error"}
            self.lb_hands.setText(f"L {names.get(st.hand_types[0], st.hand_types[0])}({st.hands_joints[0]}) "
                                  f"R {names.get(st.hand_types[1], st.hand_types[1])}({st.hands_joints[1]})")
        else:
            self.lb_hands.setText("hands —")
        self.lb_arm.setText(f"arm state {st.arm_hz:.0f} Hz")
        self._show_control_source(st)
        for b in (self.bt_stand, self.bt_damp, self.bt_passive):
            b.setEnabled(st.connected and not self.runner.running)
        if st.cam_topic:
            age = f"   last frame {st.cam_age_s:.1f} s ago" if st.cam_age_s is not None else "   no frame yet"
            self.lb_cam_stats.setText(f"{st.cam_fps:.1f} fps   {st.cam_kbs:.0f} kB/s{age}")
            _set_role(self.lb_cam_stats, "ok" if (st.cam_age_s is not None and st.cam_age_s < 1.0) else "warn")
        elif self.bt_cam.isChecked():
            self.lb_cam_stats.setText("subscribing…")
            _set_role(self.lb_cam_stats, "dim")

    def _show_control_source(self, st: RobotStatus):
        """ROBOT panel 'Control source': none / ours / a vendor app or remote that outranks us (warn + one log line)."""
        if st.input_source is None:
            self.lb_source.setText("—")
            _set_role(self.lb_source, "dim")
            return
        ours = teleop_input_source()
        if not st.input_source:
            self.lb_source.setText("none")
            _set_role(self.lb_source, "dim")
        elif st.input_source == ours:
            self.lb_source.setText(f"{st.input_source} (ours)")
            _set_role(self.lb_source, "ok")
        else:
            self.lb_source.setText(f"{st.input_source} (prio {st.input_priority}) ⚠")
            _set_role(self.lb_source, "warn")
        if st.input_source != self._last_source:
            self._last_source = st.input_source
            if st.input_source and st.input_source != ours:
                self._append_log(f"MC control source: {st.input_source} (priority {st.input_priority}) — a vendor app (GenieLink / AgiBot Go) "
                                 f"or the remote used the robot last; if START is refused or the arms do not follow, end that session")

    def _refresh_connection_labels(self):
        st = self.robot
        self.lb_domain.setText(f"domain {st.domain}" if st.domain != "-" else "")
        if st.connected:
            self.lb_link.setText("Connected")
            _set_role(self.lb_link, "ok")
        else:
            self.lb_link.setText("Disconnect")
            _set_role(self.lb_link, "bad")
        self._refresh_rec_label()

    def _refresh_pc_service(self):
        running = pc_service_running()
        self.lb_svc.setText("running" if running else "not running")
        _set_role(self.lb_svc, "ok" if running else "bad")
        self.bt_svc.setEnabled(not running and pc_service_launcher() is not None)
        self.bt_probe.setEnabled(running and not self.runner.running and self.probe_proc is None)

    def _start_pc_service(self):
        launcher = pc_service_launcher()
        if launcher is None:
            QMessageBox.warning(self, "PC Service", "XRoboToolkit PC service not found under /opt/apps/roboticsservice")
            return
        QProcess.startDetached("bash", [str(launcher)], str(launcher.parent))
        self._append_log(f"PC service launched: {launcher}")

    def _probe_pico(self):
        if self.probe_proc is not None:
            return
        self.probe_proc = QProcess(self)
        self.probe_proc.setProcessChannelMode(QProcess.MergedChannels)
        self.probe_proc.finished.connect(self._on_probe_finished)
        self.probe_proc.setWorkingDirectory(str(REPO_ROOT))
        cmd = probe_command()
        self.probe_proc.start(cmd[0], cmd[1:])
        self.lb_probe.setText("probing…")
        _set_role(self.lb_probe, "dim")
        self.bt_probe.setEnabled(False)
        QTimer.singleShot(12000, lambda: self.probe_proc and self.probe_proc.kill())

    def _on_probe_finished(self, *_):
        out = bytes(self.probe_proc.readAllStandardOutput()).decode("utf-8", errors="replace")
        self.probe_proc = None
        r = parse_probe_output(out)
        mark = lambda ok: "●" if ok else "○"  # noqa: E731
        self.lb_probe.setText(f"Head {mark(r['head'])}   Controller {mark(r['ctrl_l'])}/{mark(r['ctrl_r'])}"
                              f"{'   ' + r['device'] if r['device'] else ''}{'' if r['frames'] else '   (no data: headset asleep / service?)'}")
        _set_role(self.lb_probe, "ok" if r["head"] and r["ctrl_l"] and r["ctrl_r"] else "warn")
        self._append_log(f"PICO probe: {r}")
        self._refresh_pc_service()

    # ---- robot vision ----------------------------------------------------------------------
    def _refresh_vision_enabled(self):
        self._refresh_record_enabled()

    def _toggle_camera(self, on: bool):
        self.bt_cam.setText("ON" if on else "OFF")
        _set_role(self.bt_cam, "primary" if on else None)
        topic = self.cb_camera.currentData()
        if on:
            self.lb_video.setText("waiting for frames…")
            self.lb_cam_stats.setText("")
            if self.s.target == "robot_wifi":
                self._append_log("camera over Wi-Fi: the full topic rate loads the robot's link — turn it off if the arms stutter")
        else:
            self.lb_video.setPixmap(QPixmap())
            self.lb_video.setText("camera off")
            self.lb_cam_stats.setText("")
        if self.monitor is not None:
            self.monitor.request_camera(topic if on else None)
        elif on and self.monitor_enabled:
            self._append_log("camera: ROS monitor not running — Reconnect first")

    def _on_camera_changed(self, _idx):
        if self.bt_cam.isChecked() and self.monitor is not None:
            self.lb_video.setText("switching camera…")
            self.monitor.request_camera(self.cb_camera.currentData())
        if self.cb_camera.currentData() != self.s.camera_topic:
            self._save_settings()

    def _on_camera_frame(self, img: QImage):
        if not self.bt_cam.isChecked():
            return
        pm = QPixmap.fromImage(img).scaled(self.lb_video.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.lb_video.setPixmap(pm)

    # ---- robot mode buttons ----------------------------------------------------------------
    def _request_action(self, action: str, confirm: bool):
        if self.monitor is None or not self.robot.connected:
            QMessageBox.warning(self, "Robot", "Not connected to the robot.")
            return
        if confirm and QMessageBox.question(self, "Robot mode", f"Send SetMcAction({action}) to the robot?") != QMessageBox.Yes:
            return
        self._append_log(f"requesting SetMcAction({action})")
        self.monitor.request_action(action)

    # ---- teleop node -----------------------------------------------------------------------
    def _pick_record_dir(self):
        d = QFileDialog.getExistingDirectory(self, "Record directory", self.ed_record_dir.text())
        if d:
            self.ed_record_dir.setText(d)

    def _start_node(self):
        if self.runner.running:
            return
        if not self._save_settings():
            return
        if not self.robot.connected and not self.s.dry_run:
            if QMessageBox.question(self, "Teleop", "Robot MC state not received. Start anyway?") != QMessageBox.Yes:
                return
        rec_session = None                              # robot-side bag started together with the node
        if self.s.record_with_node and not self.s.dry_run:
            if self.rec.recording or self.rec.busy:
                QMessageBox.warning(self, "Record", "A robot recording is still running or being fetched — stop/wait first, "
                                    "or turn off 'Record with START/STOP'.")
                return
            if not self.s.selected_record_topics():
                QMessageBox.warning(self, "Record", "No topics checked in DATA RECORD (or turn off 'Record with START/STOP').")
                return
            rec_session = session_name(self.s.record_tag)
        record = None
        if self.s.record:
            tag = "robot_wifi" if self.s.target == "robot_wifi" else "robot"
            if rec_session:                             # XR frames next to the fetched bag: <record_dir>/<session>/xr_<session>.npz
                record = str(Path(self.s.record_dir).expanduser() / rec_session / f"xr_{rec_session}.npz")
                Path(record).parent.mkdir(parents=True, exist_ok=True)
            else:
                record = str(Path(self.s.record_dir).expanduser() / f"{tag}_{datetime.now():%Y%m%d_%H%M%S}.npz")
        cmd = node_command(self.s, USER_CONFIG_FILE, record)
        env = node_environment(self.s)
        self._append_log("$ " + " ".join(cmd))
        if not self.runner.start(cmd, env, str(REPO_ROOT)):
            QMessageBox.critical(self, "Teleop", "Failed to start the teleop node (see log).")
            return
        self._set_running_ui(True)
        if rec_session:
            self._rec_start(rec_session, with_node=True)

    def _stop_node(self):
        if not self.runner.running:
            return
        self._append_log("stopping teleop node (Ctrl+C)…")
        self.bt_stop.setEnabled(False)
        self.runner.stop()

    def _on_node_finished(self, code: int):
        self._append_log(f"teleop node exited (code {code})")
        self._set_running_ui(False)
        if self.rec.state.with_node and self.rec.recording:
            self.rec.stop()

    def _set_running_ui(self, running: bool):
        self.bt_start.setEnabled(not running)
        self.bt_stop.setEnabled(running)
        for w in (self.cb_target, self.cb_mode, self.ck_record, self.ck_walk, self.ck_dry, self.ed_record_dir, self.bt_record_dir,
                  self.sp_hand, self.sp_clutch, self.sp_fwd, self.sp_ang, self.ck_inv_f, self.ck_inv_l, self.ck_inv_a, self.bt_save,
                  self.bt_hand_mode, self.cb_hand_type,
                  self.bt_reconnect):
            w.setEnabled(not running)
        if running:
            self.ed_ip.setEnabled(False)
            self.bt_route.setEnabled(False)
        else:
            self._update_ip_field()
            self.lb_state.setText("stopped")
            _set_role(self.lb_state, "dim")
        self._refresh_pc_service()
        for b in (self.bt_stand, self.bt_damp, self.bt_passive):
            b.setEnabled(self.robot.connected and not running)

    def _on_node_status(self, st: NodeStatus):
        if not st.running:
            return
        if st.state == "WALK":
            txt = f"WALK   {st.hz} Hz   {st.mode}{' (GATED)' if st.gated else ''}   v = {st.velocity[0]:+.2f} m/s, {st.velocity[1]:+.2f} m/s, {st.velocity[2]:+.2f} rad/s"
            role = "warn"
        elif st.state == "-":
            txt, role = "starting…", "dim"
        else:
            txt = f"{st.state}   {st.hz} Hz   {st.mode}{' (GATED)' if st.gated else ''}"
            role = "ok" if st.state == "OK" and not st.gated else "warn"
        if st.hold:
            txt += "   HOLD (A)"
            role = "bad"
        self.lb_state.setText(txt)
        _set_role(self.lb_state, role)
        if st.state != "WALK" and st.state != "-":
            self.lb_detail.setText(f"controllers {st.valid[0]}/{st.valid[1]}   clutch L {'●' if st.clutch[0] else '○'}  R {'●' if st.clutch[1] else '○'}"
                                   f"   grip L {st.grip[0]:.1f}  R {st.grip[1]:.1f}   IK err {st.ik_err_cm[0]:.1f}/{st.ik_err_cm[1]:.1f} cm   cmd-meas {st.track}")
        elif st.state == "WALK":
            self.lb_detail.setText(f"XR {st.xr}   sticks drive the robot; B returns to arm teleop")

    # ---- log / close -----------------------------------------------------------------------
    def _append_log(self, line: str):
        self.log.appendPlainText(line)

    def closeEvent(self, ev):
        if self.runner.running:
            if QMessageBox.question(self, "Quit", "The teleop node is running. Stop it and quit?") != QMessageBox.Yes:
                ev.ignore()
                return
            self.runner.stop()
        if self.rec.recording and self.rec.state.session:
            if QMessageBox.question(self, "Quit", "A recording is running on the robot. Stop it and quit?") != QMessageBox.Yes:
                ev.ignore()
                return
            self.rec.shutdown()                          # drop the async runner; stop synchronously so the bag is closed
            try:
                subprocess.run(ssh_argv(record(), self.rec.state.host, stop_script(record(), self.rec.state.session)),
                               capture_output=True, text=True, timeout=120)
            except (OSError, subprocess.TimeoutExpired):
                pass
        self.rec.shutdown()
        if self.monitor is not None:
            self.monitor.stop()
        self.ping.stop()
        if self.probe_proc is not None:
            self.probe_proc.kill()
        ev.accept()
