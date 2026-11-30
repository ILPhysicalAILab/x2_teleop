"""Robot-side recording helpers (x2_teleop/recorder.py): pure functions, no ssh / ROS needed."""
from datetime import datetime

import pytest

from x2_teleop import recorder as R
from x2_teleop.config import load_config, record_config

META = """rosbag2_bagfile_information:
  version: 5
  storage_identifier: mcap
  duration:
    nanoseconds: 11000000000
  starting_time:
    nanoseconds_since_epoch: 1794000000000000000
  message_count: 5997
  topics_with_message_count:
    - topic_metadata:
        name: /aima/hal/sensor/stereo_head_front_left/rgb_image/compressed
        type: sensor_msgs/msg/CompressedImage
        serialization_format: cdr
        offered_qos_profiles: "- history: 3"
      message_count: 113
    - topic_metadata:
        name: /aima/hal/joint/arm/state
        type: aimdk_msgs/msg/JointStateArray
        serialization_format: cdr
        offered_qos_profiles: ""
      message_count: 5490
  compression_format: ""
  compression_mode: ""
  relative_file_paths:
    - bag_0.mcap
  files:
    - path: bag_0.mcap
      starting_time:
        nanoseconds_since_epoch: 1794000000000000000
      duration:
        nanoseconds: 11000000000
      message_count: 5997
"""


def cfg():
    return R.RecordConfig(topics=({"label": "Arm", "topic": "/aima/hal/joint/arm/state"},
                                  {"label": "Stereo L", "topic": "/aima/hal/sensor/stereo_head_front_left/rgb_image/compressed"},
                                  {"label": "Depth", "topic": "/aima/hal/sensor/rgbd_head_front/depth_image", "default": False}))


def test_config_validation_and_catalogue():
    c = cfg()
    assert c.default_topics() == ["/aima/hal/joint/arm/state", "/aima/hal/sensor/stereo_head_front_left/rgb_image/compressed"]
    assert c.label_for("/aima/hal/joint/arm/state") == "Arm" and c.label_for("/x") == "/x"
    assert c.known(["/x", "/aima/hal/sensor/rgbd_head_front/depth_image", "/aima/hal/joint/arm/state", "/x"]) == \
        ["/aima/hal/joint/arm/state", "/aima/hal/sensor/rgbd_head_front/depth_image", "/x"]       # catalogue order, unknown last
    with pytest.raises(ValueError):
        R.RecordConfig(remote_dir="relative/dir")
    with pytest.raises(ValueError):
        R.RecordConfig(storage="rosbag1")
    with pytest.raises(ValueError):
        R.RecordConfig(topics=({"label": "a", "topic": "/t"}, {"label": "b", "topic": "/t"}))
    with pytest.raises(ValueError):
        R.RecordConfig(topics=({"label": "a", "topic": "no_slash"},))
    with pytest.raises(ValueError):
        R.RecordConfig(max_cache_size=10)


def test_repository_catalogue_is_consistent():
    rc = record_config(load_config())
    topics = [t.topic for t in rc.topics]
    assert len(topics) == len(set(topics)) >= 30 and rc.storage == "mcap" and rc.remote_dir.startswith("/home/")
    d = rc.default_topics()
    assert "/mc/upper_body_command" in d and "/aima/hal/joint/arm/state" in d and "/aima/hal/sensor/rgbd_head_front/depth_image" in d
    assert "/aima/hal/sensor/lidar_chest_front/lidar_pointcloud" in d and not any(t.endswith("/rgb_image") for t in d)   # raw images off


def test_session_name_and_dir():
    now = datetime(2030, 1, 2, 3, 4, 5)
    assert R.session_name("pick place/1", now) == "pick_place_1_20300102_030405"
    assert R.session_name("", now) == "episode_20300102_030405" and R.session_name("  ", now).startswith("episode_")
    assert R.session_dir(cfg(), "ep_1") == "/home/agi/x2_records/ep_1"
    with pytest.raises(ValueError):
        R.session_dir(cfg(), "../etc")


def test_scripts_and_argv():
    c = cfg()
    s = R.start_script(c, "ep_1", ["/aima/hal/sensor/rgbd_head_front/depth_image", "/aima/hal/joint/arm/state"])
    assert "ros2 bag record -s mcap -o /home/agi/x2_records/ep_1/bag --max-cache-size 536870912 " in s
    assert s.index("/aima/hal/joint/arm/state /aima/hal/sensor/rgbd_head_front/depth_image") > 0      # catalogue order
    assert "nohup" in s and "record.pid" in s and "STARTED pid=" in s and c.remote_env.split(" && ")[0] in s and "topics.txt" in s
    with pytest.raises(ValueError):
        R.start_script(c, "ep_1", [])
    assert "-b 2000000000" in R.start_script(R.RecordConfig(max_bag_size=2_000_000_000, topics=c.topics), "e", ["/aima/hal/joint/arm/state"])
    st = R.stop_script(c, "ep_1")
    assert "kill -INT" in st and "metadata.yaml" in st and "=== size ===" in st and "NO_SESSION" in st
    assert "STATE=RUNNING" in R.status_script(c, "ep_1") and "FREE=" in R.status_script(c, "ep_1")
    assert "x2_records" in R.list_script(c)
    argv = R.ssh_argv(c, "10.0.1.41", "echo hi")
    assert argv[0] == "ssh" and argv[-2] == "agi@10.0.1.41" and argv[-1] == "echo hi" and "BatchMode=yes" in argv
    f = R.fetch_argv(c, "10.0.1.41", "ep_1", "/data/x2")
    assert f[0] == "rsync" and f[-2] == "agi@10.0.1.41:/home/agi/x2_records/ep_1/" and f[-1] == "/data/x2/ep_1/"
    assert f[f.index("-e") + 1].startswith("ssh -o BatchMode=yes")
    assert R.record_argv(c, "/d/bag", ["/a"])[:3] == ["ros2", "bag", "record"]


def test_parsing():
    assert R.parse_start_output("junk\nSTARTED pid=1234 dir=/home/agi/x2_records/ep_1\n") == (1234, "/home/agi/x2_records/ep_1")
    assert R.parse_start_output("FAILED\nerror") is None
    assert R.parse_kv("STATE=RUNNING\nSIZE=1234\nFREE=99\n=== x ===") == {"STATE": "RUNNING", "SIZE": "1234", "FREE": "99"}
    m = R.parse_metadata(META)
    assert m.duration_s == 11.0 and m.message_count == 5997 and m.topics["/aima/hal/joint/arm/state"] == ("aimdk_msgs/msg/JointStateArray", 5490)
    out = "=== metadata ===\n" + META + "=== size ===\n657261215\n=== log ===\n[INFO] closing\n"
    s = R.parse_stop_output(out)
    assert s.size_bytes == 657261215 and s.log_tail == "[INFO] closing" and not s.killed
    assert R.parse_stop_output("KILLED\n" + out).killed
    assert R.parse_stop_output("NO_SESSION\n") is None and R.parse_stop_output("=== metadata ===\nNO_METADATA\n=== size ===\n\n") is None
    rows = R.summarize(cfg(), ["/aima/hal/joint/arm/state", "/aima/hal/sensor/rgbd_head_front/depth_image",
                               "/aima/hal/sensor/stereo_head_front_left/rgb_image/compressed"], s)
    by = {r["topic"]: r for r in rows}
    assert by["/aima/hal/joint/arm/state"]["count"] == 5490 and abs(by["/aima/hal/joint/arm/state"]["hz"] - 499.1) < 0.1
    assert by["/aima/hal/sensor/rgbd_head_front/depth_image"]["count"] == 0 and by["/aima/hal/sensor/rgbd_head_front/depth_image"]["label"] == "Depth"
    txt = R.format_rows(rows, s)
    assert "5490" in txt and "499.1" in txt and "657 MB" in txt and txt.splitlines()[0].startswith("topic")
    assert R.parse_rsync_progress("    123,456,789  45%   12.34MB/s    0:00:12") == 45 and R.parse_rsync_progress("sending incremental") is None
    assert R.human_bytes(657261215) == "657.3 MB" and R.human_bytes(512) == "512 B" and R.human_bytes(2.5e12) == "2.5 TB"
