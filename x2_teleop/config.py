"""YAML config loading shared by the scripts (configs/x2_upper_teleop.yaml)."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from .arm_ik import ArmIKConfig
from .command_guard import GuardConfig
from .hand import HandConfig
from .locomotion import LocomotionConfig
from .netcfg import NetworkConfig
from .recorder import RecordConfig
from .upper_body_retarget import ClutchConfig, RetargetConfig

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = REPO_ROOT / "configs" / "x2_upper_teleop.yaml"
DEFAULT_BUTTONS = {"hold_toggle": "A", "calibrate": "X", "walk_toggle": "B"}


def load_config(path: Path | None = None) -> dict:
    path = Path(path) if path else DEFAULT_CONFIG
    with open(path) as fh:
        cfg = yaml.safe_load(fh)
    cfg["_path"] = str(path)
    return cfg


def resolve_model_xml(cfg: dict) -> Path:
    """First existing entry of ``model_xml_candidates`` (relative paths are to the repo root)."""
    tried = []
    for cand in cfg.get("model_xml_candidates", []):
        p = Path(cand).expanduser()
        if not p.is_absolute():
            p = REPO_ROOT / p
        tried.append(str(p))
        if p.is_file():
            return p
    raise FileNotFoundError("no X2 MJCF found; tried:\n  " + "\n  ".join(tried))


def ik_config(cfg: dict) -> ArmIKConfig:
    d = dict(cfg.get("ik", {}))
    if d.get("posture_target") is not None:
        d["posture_target"] = np.asarray(d["posture_target"], float)
    return ArmIKConfig(**d)


def retarget_config(cfg: dict) -> RetargetConfig:
    d = dict(cfg.get("retarget", {}))
    if "controller_offset" in d:
        d["controller_offset"] = tuple(float(v) for v in d["controller_offset"])
    return RetargetConfig(**d)


def clutch_config(cfg: dict) -> ClutchConfig:
    """``clutch`` section → ClutchConfig.  The clutch analog must differ from the hand analog."""
    c = ClutchConfig(**dict(cfg.get("clutch", {})))
    hand = cfg.get("hand", {})
    if hand.get("enabled", True) and c.source == str(hand.get("source", "trigger")):
        raise ValueError(f"clutch.source and hand.source are both {c.source!r}: the arm clutch and the hand grasp need "
                         "different controller analogs (trigger = index finger, grip = side button)")
    return c


def hand_config(cfg: dict) -> HandConfig:
    d = dict(cfg.get("hand", {}))
    for k in [k for k in d if k == "sink" or k.startswith("hal_")]:
        d.pop(k)                            # keys of older configs (simulator hand sink), ignored
    for k in ("omnihand_open", "omnihand_closed"):
        if k in d:
            d[k] = {s: [float(v) for v in vals] for s, vals in d[k].items()}
    return HandConfig(**d)


def guard_config(cfg: dict, lower, upper) -> GuardConfig:
    d = dict(cfg.get("guard", {}))
    return GuardConfig(lower=np.asarray(lower, float), upper=np.asarray(upper, float), **d)


def locomotion_config(cfg: dict) -> LocomotionConfig:
    return LocomotionConfig(**dict(cfg.get("locomotion", {})))


def buttons_config(cfg: dict) -> dict:
    """Button roles → controller button names; the three roles must use distinct buttons."""
    b = {**DEFAULT_BUTTONS, **dict(cfg.get("buttons", {}))}
    unknown = set(b) - set(DEFAULT_BUTTONS)
    if unknown:
        raise ValueError(f"buttons: unknown roles {sorted(unknown)} (known: {sorted(DEFAULT_BUTTONS)})")
    if len(set(b.values())) != len(b):
        raise ValueError(f"buttons: each role needs its own button, got {b}")
    return b


def network_config(cfg: dict) -> NetworkConfig:
    d = dict(cfg.get("network", {}))
    if "dds_peers" in d:
        d["dds_peers"] = tuple(str(p) for p in d["dds_peers"])
    return NetworkConfig(**d)


@dataclass
class VisionConfig:
    """GUI ROBOT VISION panel: JPEG camera topics (sensor_msgs/CompressedImage) published by the robot."""
    topics: tuple = ()                  # ((label, topic), ...) — the first entry is the default
    display_fps: float = 10.0           # decode/display rate in the GUI; the network still carries the full topic rate
    decode_width: int = 640             # decode at reduced size (libjpeg DCT scaling) for the panel

    def __post_init__(self):
        if not self.topics:
            raise ValueError("vision.topics must list at least one {label, topic}")
        if not (1.0 <= float(self.display_fps) <= 30.0):
            raise ValueError("vision.display_fps must be in 1..30")
        if not (160 <= int(self.decode_width) <= 1920):
            raise ValueError("vision.decode_width must be in 160..1920")
        seen = set()
        for label, topic in self.topics:
            if not str(topic).startswith("/") or not label:
                raise ValueError(f"vision.topics: need a label and an absolute topic name, got {label!r} {topic!r}")
            if topic in seen:
                raise ValueError(f"vision.topics: duplicate topic {topic}")
            seen.add(topic)

    def topic_for(self, topic: str | None) -> str:
        """``topic`` when it is one of the configured ones, else the default (first)."""
        names = [t for _, t in self.topics]
        return topic if topic in names else names[0]


def vision_config(cfg: dict) -> VisionConfig:
    d = dict(cfg.get("vision", {}))
    d["topics"] = tuple((str(e["label"]), str(e["topic"])) for e in d.get("topics", []))
    return VisionConfig(**d)


def record_config(cfg: dict) -> RecordConfig:
    """``record:`` section → RecordConfig (robot-side rosbag2 recording, see x2_teleop/recorder.py)."""
    d = dict(cfg.get("record", {}))
    d["topics"] = tuple(dict(e) for e in d.get("topics", []))
    if "ssh_options" in d:
        d["ssh_options"] = tuple(str(o) for o in d["ssh_options"])
    return RecordConfig(**d)
