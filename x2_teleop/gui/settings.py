"""GUI settings (JSON in ~/.config/x2_teleop) and the user config it writes for the teleop node.

The node reads one YAML (``--config``).  The GUI keeps the repository default
(``configs/x2_upper_teleop.yaml``) untouched and writes a merged copy with the few operator
tunables applied to ``~/.config/x2_teleop/teleop_config.yaml``.  Network choices become environment
for the node process (ROS domain, Fast DDS profile); the robot targets share one profile that names the
robot's wired addresses as unicast discovery peers (x2_teleop/netcfg.py) — over Wi-Fi the laptop
additionally routes the robot subnet through the robot's Wi-Fi address (GUI "Add route").
"""
from __future__ import annotations

import copy
import functools
import json
import os
from dataclasses import asdict, dataclass, field
from pathlib import Path

import yaml

from ..config import DEFAULT_CONFIG, REPO_ROOT, VisionConfig, load_config, network_config, record_config, vision_config
from ..hand import HAND_KINDS
from ..recorder import RecordConfig
from ..netcfg import NetworkConfig, valid_ipv4
from ..netcfg import write_fastdds_profile as _write_profile

CONFIG_DIR = Path(os.environ.get("X2_TELEOP_CONFIG_DIR", Path.home() / ".config" / "x2_teleop"))
SETTINGS_FILE = CONFIG_DIR / "gui.json"
USER_CONFIG_FILE = CONFIG_DIR / "teleop_config.yaml"
FASTDDS_PROFILE_FILE = CONFIG_DIR / "fastdds_robot.xml"
TARGETS = ("robot_wired", "robot_wifi")
TARGET_LABELS = {"robot_wired": "Robot — wired (10.0.1.x)", "robot_wifi": "Robot — Wi-Fi"}


@functools.lru_cache(maxsize=1)
def network() -> NetworkConfig:
    """Robot network constants from the repository config ([network])."""
    return network_config(load_config())


@functools.lru_cache(maxsize=1)
def vision() -> VisionConfig:
    return vision_config(load_config())


@functools.lru_cache(maxsize=1)
def record() -> RecordConfig:
    """Robot-side recording constants + topic catalogue from the repository config ([record])."""
    return record_config(load_config())


def teleop_input_source() -> str:
    """Our MC locomotion input source name (locomotion.source): the ROBOT panel shows it as ours."""
    return str(load_config().get("locomotion", {}).get("source", ""))


@dataclass
class GuiSettings:
    target: str = "robot_wired"                 # robot_wired | robot_wifi
    wifi_robot_ip: str = ""                     # robot wifi0 address on the site router ("" = network.default_wifi_ip)
    record: bool = True
    record_dir: str = str(Path.home() / "datasets" / "xrobot_samples")
    walk_enabled: bool = True
    dry_run: bool = False
    mode_sequence: str = "sd+urs"               # sd+urs | urs
    camera_topic: str = ""                      # ROBOT VISION camera ("" = first entry of vision.topics)
    # operator tunables written into the user config
    hand_closed_scale: float = 1.0
    hand_toggle: bool = True                    # one trigger pull closes and holds, the next opens (hand.mode toggle | binary)
    hand_type: str = "auto"                     # auto (GetHandType at START) | omnihand | omnipicker  (hand.type)
    # DATA RECORD panel: rosbag2 on the robot's development unit (x2_teleop/recorder.py)
    record_topics: list = field(default_factory=list)   # selected topics ([] = the catalogue defaults)
    record_tag: str = "episode"                 # session name prefix: <tag>_<YYYYmmdd_HHMMSS>
    record_with_node: bool = True               # START/STOP of the teleop node also starts/stops the robot recording
    fetch_after_stop: bool = True               # rsync the session to record_dir when the recording stops
    clutch_scale: float = 1.0
    walk_max_forward: float = 0.25
    walk_max_angular: float = 0.6
    invert_forward: bool = False
    invert_lateral: bool = False
    invert_angular: bool = False
    extra: dict = field(default_factory=dict)   # forward-compatible bag for keys the GUI does not know

    def __post_init__(self):
        if self.target == "simulator":          # settings file of an older version
            self.target = "robot_wired"
        if self.target not in TARGETS:
            raise ValueError(f"target must be one of {TARGETS}")
        self.wifi_robot_ip = str(self.wifi_robot_ip).strip()
        if self.wifi_robot_ip and not valid_ipv4(self.wifi_robot_ip):
            raise ValueError(f"robot Wi-Fi address {self.wifi_robot_ip!r} is not an IPv4 address")
        if self.mode_sequence not in ("sd+urs", "urs"):
            raise ValueError("mode_sequence must be sd+urs or urs")
        if not (0.1 <= self.hand_closed_scale <= 1.0):
            raise ValueError("hand_closed_scale must be in 0.1..1.0")
        if not (0.2 <= self.clutch_scale <= 2.0):
            raise ValueError("clutch_scale must be in 0.2..2.0")
        if self.hand_type not in HAND_KINDS:
            raise ValueError(f"hand_type must be one of {HAND_KINDS}")
        self.record_topics = [str(t) for t in (self.record_topics or []) if str(t).startswith("/")]
        self.record_tag = str(self.record_tag or "episode")
        if not (0.05 <= self.walk_max_forward <= 0.8) or not (0.1 <= self.walk_max_angular <= 1.0):
            raise ValueError("walk limits outside the allowed range (forward 0.05..0.8 m/s, angular 0.1..1.0 rad/s)")

    @property
    def wifi_ip(self) -> str:
        return self.wifi_robot_ip or network().default_wifi_ip

    @property
    def robot_ip(self) -> str:
        """Address the GUI pings: the robot's Wi-Fi address for the Wi-Fi target, else the development unit on the cable."""
        return self.wifi_ip if self.target == "robot_wifi" else network().soc1_ip

    def selected_record_topics(self) -> list:
        """Topics to record: the saved selection, or the catalogue defaults when nothing was saved yet."""
        return record().known(self.record_topics) if self.record_topics else record().default_topics()


def load_settings(path: Path | None = None) -> GuiSettings:
    path = Path(path) if path else SETTINGS_FILE
    if not Path(path).is_file():
        return GuiSettings()
    with open(path) as fh:
        data = json.load(fh)
    known = {k: data.pop(k) for k in list(data) if k in GuiSettings.__dataclass_fields__ and k != "extra"}
    try:
        return GuiSettings(**known, extra=data)
    except (TypeError, ValueError):
        return GuiSettings(extra=data)          # unreadable values → defaults (never refuse to start)


def save_settings(s: GuiSettings, path: Path | None = None) -> Path:
    path = Path(path) if path else SETTINGS_FILE
    path.parent.mkdir(parents=True, exist_ok=True)
    d = asdict(s)
    extra = d.pop("extra")
    with open(path, "w") as fh:
        json.dump({**extra, **d}, fh, indent=2, ensure_ascii=False)
    return path


def merged_config(s: GuiSettings, base_path: Path = DEFAULT_CONFIG) -> dict:
    """Repository default config with the GUI tunables applied (pure; unit-tested)."""
    cfg = copy.deepcopy(load_config(base_path))
    cfg.pop("_path", None)
    cfg.setdefault("hand", {})["closed_scale"] = float(s.hand_closed_scale)
    cfg["hand"]["mode"] = "toggle" if s.hand_toggle else "binary"
    cfg["hand"]["type"] = str(s.hand_type)
    cfg.setdefault("clutch", {})["scale"] = float(s.clutch_scale)
    loco = cfg.setdefault("locomotion", {})
    loco["max_forward"] = float(s.walk_max_forward)
    loco["max_angular"] = float(s.walk_max_angular)
    loco["invert_forward"] = bool(s.invert_forward)
    loco["invert_lateral"] = bool(s.invert_lateral)
    loco["invert_angular"] = bool(s.invert_angular)
    loco["enabled"] = bool(s.walk_enabled)
    return cfg


def write_user_config(s: GuiSettings, path: Path | None = None) -> Path:
    path = Path(path) if path else USER_CONFIG_FILE
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w") as fh:
        fh.write("# written by scripts/teleop_gui.py — edit the GUI, not this file\n")
        yaml.safe_dump(merged_config(s), fh, sort_keys=False, allow_unicode=True)
    return path


def write_fastdds_profile(path: Path | None = None) -> Path:
    """Fast DDS unicast-discovery profile for the robot (same file for the wired and the Wi-Fi target)."""
    return _write_profile(network(), Path(path) if path else FASTDDS_PROFILE_FILE)


def gui_environment() -> dict:
    """Environment the GUI process needs *before* its first rclpy context: Fast DDS reads the profile once per process."""
    return {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", "FASTRTPS_DEFAULT_PROFILES_FILE": str(write_fastdds_profile())}


def node_environment(s: GuiSettings) -> dict:
    """Environment variables for the teleop node process (on top of the sourced ROS env).  A ``None`` value = unset."""
    env = {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp", "ROS_DOMAIN_ID": "0",
           "FASTRTPS_DEFAULT_PROFILES_FILE": str(write_fastdds_profile())}
    return env


def node_command(s: GuiSettings, config_path: Path, record_path: str | None) -> list:
    """argv for scripts/upper_body_teleop_node.py."""
    script = str(REPO_ROOT / "scripts" / "upper_body_teleop_node.py")
    cmd = ["python3", script, "--config", str(config_path), "--set-mode", s.mode_sequence, "--source", "live"]
    if s.dry_run:
        cmd.append("--dry-run")
    if not s.walk_enabled:
        cmd.append("--no-walk")
    if record_path:
        cmd += ["--record", record_path]
    return cmd
