"""Background ROS 2 monitor for the GUI (own rclpy context in a QThread).

Reads what the operator needs to see before and during a session — MC mode/status, HAL arm state
rate, hand types, pelvis height, torso tilt — executes mode-switch requests (SetMcAction) on the ROS
thread, and streams one robot camera (sensor_msgs/CompressedImage, JPEG) for the ROBOT VISION panel.
Nothing is published.
"""
from __future__ import annotations

import os
import queue
import time
from dataclasses import dataclass

from PyQt5.QtCore import QBuffer, QByteArray, QSize, QThread, pyqtSignal
from PyQt5.QtGui import QImage, QImageReader

from ..config import VisionConfig


@dataclass
class RobotStatus:
    connected: bool = False          # MC state received within 2 s
    mc_action: str = "-"
    mc_status: int = -1
    arm_hz: float = 0.0
    odom_z: float | None = None
    tilt_deg: float | None = None
    hand_types: tuple | None = None
    hands_joints: tuple = (0, 0)
    domain: str = "-"
    cam_topic: str | None = None     # camera subscription active
    cam_fps: float = 0.0             # frames received per second (all of them, not only the displayed ones)
    cam_kbs: float = 0.0             # kB/s received on the camera topic
    cam_age_s: float | None = None   # seconds since the last frame
    input_source: str | None = None  # MC control source name ('' = none; None = not queried yet)
    input_priority: int = 0


def decode_image(data, max_width: int) -> QImage | None:
    """JPEG/PNG bytes → QImage no wider than ``max_width`` (decoded at reduced size: libjpeg DCT scaling)."""
    ba = QByteArray(bytes(data))
    buf = QBuffer(ba)
    buf.open(QBuffer.ReadOnly)
    rd = QImageReader(buf)
    size = rd.size()
    if size.isValid() and size.width() > max_width:
        rd.setScaledSize(QSize(int(max_width), max(1, round(size.height() * max_width / size.width()))))
    img = rd.read()
    return None if img.isNull() else img


class _Camera:
    """One CompressedImage subscription on the monitor node: byte/frame counters + throttled decoding."""

    def __init__(self, node, vision: VisionConfig, emit):
        self.node, self.vision, self.emit = node, vision, emit
        self.sub = None
        self.topic: str | None = None
        self.fps = self.kbs = 0.0
        self.last_t: float | None = None
        self._frames = self._bytes = 0
        self._t0 = time.time()
        self._last_decode = 0.0

    def set_topic(self, topic: str | None):
        if topic == self.topic:
            return
        self.close()
        if not topic:
            return
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)        # lossy link: never retransmit video
        self.sub = self.node.create_subscription(CompressedImage, topic, self._on_image, qos)
        self.topic = topic
        self._frames = self._bytes = 0
        self._t0 = time.time()

    def close(self):
        if self.sub is not None:
            self.node.destroy_subscription(self.sub)
            self.sub = None
        self.topic = None
        self.fps = self.kbs = 0.0
        self.last_t = None

    def _on_image(self, msg):
        now = time.time()
        self._frames += 1
        self._bytes += len(msg.data)
        self.last_t = now
        if now - self._last_decode < 1.0 / self.vision.display_fps:
            return                                                   # network carries every frame; the panel shows display_fps
        self._last_decode = now
        img = decode_image(msg.data, self.vision.decode_width)
        if img is not None:
            self.emit(img)

    def tick(self, now: float):
        if now - self._t0 >= 1.0:
            self.fps = self._frames / (now - self._t0)
            self.kbs = self._bytes / (now - self._t0) / 1000.0
            self._frames = self._bytes = 0
            self._t0 = now


class RosMonitor(QThread):
    status_changed = pyqtSignal(object)      # RobotStatus
    action_result = pyqtSignal(str, bool)    # (action_desc, ok)
    message = pyqtSignal(str)
    camera_frame = pyqtSignal(object)        # QImage (reduced size)

    def __init__(self, ros_cfg: dict, env: dict, vision: VisionConfig | None = None, parent=None):
        super().__init__(parent)
        self.ros_cfg = ros_cfg
        self.env = dict(env)
        self.vision = vision
        self._requests: "queue.Queue[tuple]" = queue.Queue()
        self._stop = False

    def request_action(self, action_desc: str):
        self._requests.put(("action", action_desc))

    def request_camera(self, topic: str | None):
        """Subscribe to ``topic`` (None = unsubscribe); executed on the ROS thread."""
        self._requests.put(("camera", topic))

    def stop(self):
        self._stop = True
        self.wait(5000)

    def run(self):
        for k, v in self.env.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = str(v)
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from x2_teleop.mc_node import McNode
        except Exception as e:  # noqa: BLE001
            self.message.emit(f"ROS monitor unavailable: {e}")
            return
        ctx = Context()
        rclpy.init(context=ctx)
        node = None
        cam = None
        executor = SingleThreadedExecutor(context=ctx)
        try:
            node = McNode(self.ros_cfg, monitor_only=True, name="x2_teleop_gui_monitor", context=ctx)
            executor.add_node(node)
            node.executor_for_calls = executor
            cam = _Camera(node, self.vision, self.camera_frame.emit) if self.vision else None
            self.message.emit(f"ROS monitor up (ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}, "
                              f"profile={os.path.basename(os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE', '') or '-')})")
            arm_count, arm_t0, arm_hz = 0, time.time(), 0.0
            last_arm_t = node.meas_t["arm"]
            last_emit = 0.0
            last_src_t, src = 0.0, None
            while not self._stop:
                executor.spin_once(timeout_sec=0.05)
                now = time.time()
                if node.meas_t["arm"] != last_arm_t:
                    last_arm_t = node.meas_t["arm"]
                    arm_count += 1
                if now - arm_t0 >= 1.0:
                    arm_hz, arm_count, arm_t0 = arm_count / (now - arm_t0), 0, now
                if cam is not None:
                    cam.tick(now)
                try:
                    kind, payload = self._requests.get_nowait()
                except queue.Empty:
                    kind = None
                if kind == "action":
                    ok = node.set_mc_action(payload)
                    self.action_result.emit(payload, bool(ok))
                    if not ok and node._last_code is not None:
                        self.message.emit(f"SetMcAction({payload}) code={node._last_code} msg='{node._last_msg}'")
                elif kind == "camera":
                    if cam is None:
                        self.message.emit("camera: no vision config")
                    else:
                        try:
                            cam.set_topic(payload)
                            self.message.emit(f"camera {'on: ' + payload if payload else 'off'}")
                        except Exception as e:  # noqa: BLE001
                            self.message.emit(f"camera error: {e}")
                if now - last_src_t >= 5.0 and node.mc_fresh(now) and node.cli_src is not None and node.cli_src.service_is_ready():
                    last_src_t = now                               # read-only: who controls the MC (vendor app / remote / ours)
                    src = node.get_input_source() or src
                if now - last_emit >= 0.5:
                    last_emit = now
                    st = RobotStatus(connected=node.mc_fresh(now), mc_action=node.mc_action or "-",
                                     mc_status=node.mc_status if node.mc_status is not None else -1, arm_hz=arm_hz,
                                     odom_z=node.odom_z, tilt_deg=node.tilt_deg, hand_types=node.hand_types,
                                     hands_joints=tuple(10 if node.hand_meas[s] is not None else 0 for s in ("left", "right")),
                                     domain=os.environ.get("ROS_DOMAIN_ID", "0"))
                    if src is not None:
                        st.input_source, st.input_priority = src[0], src[1]
                    if cam is not None and cam.topic:
                        st.cam_topic, st.cam_fps, st.cam_kbs = cam.topic, cam.fps, cam.kbs
                        st.cam_age_s = (now - cam.last_t) if cam.last_t else None
                    self.status_changed.emit(st)
        except Exception as e:  # noqa: BLE001
            self.message.emit(f"ROS monitor error: {e}")
        finally:
            if cam is not None:
                cam.close()
            if node is not None:
                executor.remove_node(node)
                node.destroy_node()
            executor.shutdown()
            try:
                rclpy.shutdown(context=ctx)
            except Exception:  # noqa: BLE001
                pass
