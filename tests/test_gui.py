"""GUI pieces that need no ROS: settings/config merge, node command/env, log parsing, offscreen window build."""
import json
import os
from pathlib import Path

import pytest

pytest.importorskip("PyQt5")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from x2_teleop.gui import settings as gs  # noqa: E402
from x2_teleop.gui.node_runner import NodeStatus, parse_event_line, parse_status_line  # noqa: E402
from x2_teleop.gui.probes import parse_probe_output  # noqa: E402

TELEOP_LINE = ("[INFO] [1792805966.894227108] [x2_upper_body_teleop]: OK           50Hz mode=UPPERBODY_REMOTE_SPLIT hold=0 valid=1/1 "
               "clutch=1/0 ik_err=0.4/2.3cm ori_err=1/2° grip=1.0/0.0 cmd-meas=5.4° q[deg]=[ -4.  -3.")
WALK_LINE = ("[INFO] [1792803605.411646600] [x2_upper_body_teleop]: WALK         50Hz mode=LOCOMOTION_DEFAULT(GATED) hold=0 xr=ok "
             "v=(+0.23 m/s, +0.00 m/s, -0.10 rad/s) stick_l=[0.  0.8] stick_r=[0. 0.] odom=(-0.69,0.48) yaw=-144° tilt=2.4°")


def test_settings_roundtrip_and_validation(tmp_path):
    s = gs.GuiSettings(target="robot_wifi", wifi_robot_ip="10.10.0.5", hand_closed_scale=0.7, walk_max_forward=0.3)
    p = gs.save_settings(s, tmp_path / "gui.json")
    back = gs.load_settings(p)
    assert back.target == "robot_wifi" and back.robot_ip == "10.10.0.5" and back.hand_closed_scale == 0.7
    assert back.hand_toggle is True and gs.load_settings(gs.save_settings(gs.GuiSettings(hand_toggle=False), tmp_path / "h.json")).hand_toggle is False
    assert gs.GuiSettings().robot_ip == gs.network().soc1_ip                                   # wired: development unit
    assert gs.GuiSettings(target="robot_wifi").robot_ip == gs.network().default_wifi_ip        # "" → config default
    assert gs.GuiSettings(camera_topic="").camera_topic == "" and gs.vision().topic_for("") == gs.vision().topics[0][1]
    with pytest.raises(ValueError):
        gs.GuiSettings(target="moon")
    with pytest.raises(ValueError):
        gs.GuiSettings(target="robot_wifi", wifi_robot_ip="192.168.0")                        # not an IPv4 address
    with pytest.raises(ValueError):
        gs.GuiSettings(walk_max_forward=0.9)
    (tmp_path / "bad.json").write_text(json.dumps({"target": "moon", "future_key": 1}))
    assert gs.load_settings(tmp_path / "bad.json").target == "robot_wired"      # unreadable values → defaults, never a crash
    assert gs.load_settings(tmp_path / "missing.json").record is True
    r = gs.GuiSettings(hand_type="omnipicker", record_topics=["/aima/hal/joint/arm/state", "bad", "/x/y"], record_tag="", fetch_after_stop=False)
    back = gs.load_settings(gs.save_settings(r, tmp_path / "r.json"))
    assert back.hand_type == "omnipicker" and back.record_topics == ["/aima/hal/joint/arm/state", "/x/y"] and back.record_tag == "episode"
    assert back.fetch_after_stop is False and back.record_with_node is True
    assert back.selected_record_topics() == ["/aima/hal/joint/arm/state", "/x/y"]           # catalogue order, unknown kept
    assert gs.GuiSettings().selected_record_topics() == gs.record().default_topics()          # nothing saved → defaults
    with pytest.raises(ValueError):
        gs.GuiSettings(hand_type="claw")


def test_merged_config_and_command(tmp_path):
    s = gs.GuiSettings(hand_closed_scale=0.6, clutch_scale=1.5, walk_max_forward=0.3, walk_max_angular=0.4, invert_angular=True,
                       walk_enabled=False, record_dir=str(tmp_path))
    cfg = gs.merged_config(s)
    assert cfg["hand"]["closed_scale"] == 0.6 and cfg["clutch"]["scale"] == 1.5 and "sink" not in cfg["hand"]
    assert cfg["hand"]["mode"] == "toggle" and gs.merged_config(gs.GuiSettings(hand_toggle=False))["hand"]["mode"] == "binary"
    assert cfg["hand"]["type"] == "auto" and gs.merged_config(gs.GuiSettings(hand_type="omnipicker"))["hand"]["type"] == "omnipicker"
    assert cfg["locomotion"]["max_forward"] == 0.3 and cfg["locomotion"]["invert_angular"] is True and cfg["locomotion"]["enabled"] is False
    assert "_path" not in cfg and cfg["ros"]["required_mode"] == "UPPERBODY_REMOTE_SPLIT"
    out = gs.write_user_config(s, tmp_path / "cfg.yaml")
    from x2_teleop.config import clutch_config, hand_config, load_config, locomotion_config
    loaded = load_config(out)
    assert hand_config(loaded).closed_scale == 0.6 and clutch_config(loaded).scale == 1.5 and locomotion_config(loaded).max_forward == 0.3
    cmd = gs.node_command(s, out, "/tmp/x.npz")
    assert cmd[1].endswith("upper_body_teleop_node.py") and "--backend" not in cmd and cmd[cmd.index("--source") + 1] == "live"
    assert "--no-walk" in cmd and "--record" in cmd and "--dry-run" not in cmd and cmd[cmd.index("--set-mode") + 1] == "sd+urs"
    cmd = gs.node_command(gs.GuiSettings(dry_run=True), out, None)
    assert "--dry-run" in cmd and "--record" not in cmd
    assert gs.GuiSettings(target="simulator").target == "robot_wired"        # settings of an older version


def test_node_environment_and_robot_profile(tmp_path, monkeypatch):
    monkeypatch.setattr(gs, "FASTDDS_PROFILE_FILE", tmp_path / "fastdds.xml")
    env = gs.node_environment(gs.GuiSettings(target="robot_wired"))
    prof = Path(env["FASTRTPS_DEFAULT_PROFILES_FILE"]).read_text()
    assert env["ROS_DOMAIN_ID"] == "0" and all(p in prof for p in gs.network().dds_peers)     # unicast peers on the cable too
    env_wifi = gs.node_environment(gs.GuiSettings(target="robot_wifi", wifi_robot_ip="192.168.7.9"))
    assert env_wifi["FASTRTPS_DEFAULT_PROFILES_FILE"] == env["FASTRTPS_DEFAULT_PROFILES_FILE"]   # same profile: the Wi-Fi address
    assert "192.168.7.9" not in prof                                                            # only matters for the route
    assert gs.gui_environment()["FASTRTPS_DEFAULT_PROFILES_FILE"] == env["FASTRTPS_DEFAULT_PROFILES_FILE"]


def test_status_and_event_parsing():
    st = parse_status_line(TELEOP_LINE, NodeStatus(running=True))
    assert st.state == "OK" and st.hz == 50 and st.mode == "UPPERBODY_REMOTE_SPLIT" and not st.gated and not st.hold
    assert st.valid == (1, 1) and st.clutch == (1, 0) and st.ik_err_cm == (0.4, 2.3) and st.grip == (1.0, 0.0) and st.track == "5.4°"
    st = parse_status_line(WALK_LINE, st)
    assert st.state == "WALK" and st.gated and st.xr == "ok" and st.velocity == (0.23, 0.0, -0.10) and st.mode == "LOCOMOTION_DEFAULT"
    assert parse_status_line("[INFO] [1] [x]: calibrate → True (heading from controllers, yaw 3.0°)") is None
    assert parse_event_line("[INFO] [1] [x]: MC action_desc: None → STAND_DEFAULT (status 100)").startswith("MC action_desc")
    assert parse_event_line("[WARN] [1] [x]: RESYNC: measured arm far from the command") .startswith("RESYNC")
    assert parse_event_line(TELEOP_LINE) is None


def test_probe_parsing():
    txt = "initialize sdk\ndevice found\nPA9410MGK8110574G\nt=1 head=ok [+0.4 -0.5 -0.4] ctrlL=ok ctrlR=-- trig=0.00/0.00\n"
    r = parse_probe_output(txt)
    assert r["frames"] == 1 and r["head"] and r["ctrl_l"] and not r["ctrl_r"] and r["device"] == "PA9410MGK8110574G"
    assert parse_probe_output("nothing")["frames"] == 0


def gs_route(ok: bool):
    from x2_teleop.netcfg import RouteStatus
    return RouteStatus(ok, None if ok else "192.168.77.1", "wlp2s0", "192.168.77.2", "direct link on wlp2s0" if ok else "via 192.168.77.1 on wlp2s0 — not the robot")


def test_window_builds_offscreen(tmp_path, monkeypatch):
    from PyQt5.QtWidgets import QApplication, QLabel
    from x2_teleop.gui.main_window import MainWindow
    from x2_teleop.gui.theme import STYLESHEET
    monkeypatch.setattr(gs, "SETTINGS_FILE", tmp_path / "gui.json")
    monkeypatch.setattr(gs, "USER_CONFIG_FILE", tmp_path / "cfg.yaml")
    app = QApplication.instance() or QApplication([])
    app.setStyleSheet(STYLESHEET)
    win = MainWindow(gs.GuiSettings(target="robot_wifi", wifi_robot_ip="192.168.77.37"), start_monitor=False)
    win.show()
    app.processEvents()
    assert win.ed_ip.isEnabled() and win.ed_ip.text() == "192.168.77.37" and win.bt_stop.isEnabled() is False
    win._on_node_status(parse_status_line(TELEOP_LINE, NodeStatus(running=True)))
    assert win.lb_state.text().startswith("OK") and "clutch L ●" in win.lb_detail.text()
    win._on_node_status(parse_status_line(WALK_LINE, NodeStatus(running=True)))
    assert win.lb_state.text().startswith("WALK")
    assert win.bt_cam.isEnabled() and win.bt_cam.text() == "OFF" and win.cb_camera.count() == len(gs.vision().topics)
    from x2_teleop.gui.main_window import CONTROLS_HINT
    assert "팔 제어" in CONTROLS_HINT and "한 번 당기면" in CONTROLS_HINT and "리모컨" not in CONTROLS_HINT
    assert win.bt_hand_mode.isChecked() and win.bt_hand_mode.text() == "One pull = hold"      # default
    win.bt_hand_mode.click()                             # operator switches to hold-to-close: saved at once
    assert win.bt_hand_mode.text() == "Hold trigger to close" and gs.load_settings(tmp_path / "gui.json").hand_toggle is False
    assert "hand grip mode" in win.log.toPlainText()
    win.bt_hand_mode.click()
    assert gs.load_settings(tmp_path / "gui.json").hand_toggle is True
    # hand type selector saves at once
    win.cb_hand_type.setCurrentIndex(win.cb_hand_type.findData("omnipicker"))
    assert gs.load_settings(tmp_path / "gui.json").hand_type == "omnipicker" and "hand type" in win.log.toPlainText()
    # DATA RECORD panel: catalogue list, defaults checked, unchecking saves, result table from a stopped state
    from PyQt5.QtCore import Qt
    assert win.lst_topics.count() == len(gs.record().topics) and win._rec_selected_topics() == gs.record().default_topics()
    win.lst_topics.item(0).setCheckState(Qt.Unchecked)
    saved = gs.load_settings(tmp_path / "gui.json").record_topics
    assert gs.record().topics[0].topic not in saved and len(saved) == len(gs.record().default_topics()) - 1
    win.bt_rec_defaults.click()
    assert win._rec_selected_topics() == gs.record().default_topics()
    assert win.bt_rec.isEnabled() and not win.bt_rec_stop.isEnabled() and not win.bt_fetch.isEnabled()
    from x2_teleop import recorder as R
    from x2_teleop.gui.record_runner import RecordState
    summ = R.BagSummary(duration_s=10.0, size_bytes=5_000_000, message_count=5000, topics={"/aima/hal/joint/arm/state": ("t", 5000)})
    st = RecordState(phase="stopped", session="ep_1", host="10.0.1.41", topics=["/aima/hal/joint/arm/state", "/mc/upper_body_command"],
                     summary=summ, rows=R.summarize(gs.record(), ["/aima/hal/joint/arm/state", "/mc/upper_body_command"], summ))
    win.ck_fetch.setChecked(False)
    win._on_rec_state(st)
    assert win.lb_rec.text().startswith("stopped") and win.lb_rec.property("role") == "warn"      # one topic got nothing
    assert "500.0" in win.tx_rec.toPlainText() and "/mc/upper_body_command" in win.tx_rec.toPlainText()
    win.rec.state = st
    win._refresh_record_enabled()
    assert win.bt_fetch.isEnabled() and win.bt_rec.isEnabled()
    from x2_teleop.gui.ros_monitor import RobotStatus
    win._on_robot_status(RobotStatus(connected=True, mc_action="UPPERBODY_REMOTE_SPLIT", mc_status=100, input_source="app_proxy", input_priority=60))
    assert "app_proxy" in win.lb_source.text() and win.lb_source.property("role") == "warn"
    win._on_robot_status(RobotStatus(connected=True, input_source=gs.teleop_input_source()))
    assert win.lb_source.property("role") == "ok"
    win._on_ping((3.2, gs_route(False)))                 # Wi-Fi target without the route → Add route offered
    assert win.bt_route.isEnabled() and "not the robot" in win.lb_route.text()
    win._on_ping((3.2, gs_route(True)))
    assert not win.bt_route.isEnabled()
    win.cb_target.setCurrentIndex(0)                     # wired: address fixed
    app.processEvents()
    assert not win.ed_ip.isEnabled() and win.ed_ip.text() == gs.network().soc1_ip
    win.cb_target.setCurrentIndex(1)
    app.processEvents()
    assert win.content.minimumSizeHint().height() <= 1000 and win.minimumSizeHint().height() <= 400  # fits 1080p; scrolls below
    win.resize(900, 600)
    app.processEvents()
    assert win.size().height() == 600                   # the window follows the requested size (content scrolls)
    shot = Path(os.environ.get("X2_GUI_SHOT", tmp_path / "shot.png"))
    win.grab().save(str(shot))
    assert shot.stat().st_size > 1000
    win.ping.stop()
    win.close()
