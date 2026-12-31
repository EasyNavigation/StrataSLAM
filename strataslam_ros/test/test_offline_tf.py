"""Offline, a sensor's mounting the bag lacks is given live by a static publisher (`static_transform_publisher`), as on
the Summit XL's 2024 recordings, whose TF has no IMU frame: the node took the TF from the bag alone and waited for it
forever."""

import math
import os
import re
import shlex
import subprocess
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from ros_helpers import export_bag
from tf2_msgs.msg import TFMessage

from strataslam_tools import mapio


def static_transforms(bag: Path) -> list:
    """The bag's /tf_static transforms."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/tf_static"]))
    out = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        out += deserialize_message(data, TFMessage).transforms
    return out


def test_a_mounting_the_bag_lacks_is_taken_from_a_static_publisher(tmp_path: Path) -> None:
    out = tmp_path / "sim"
    bag = export_bag(out, seconds=6.0, scenario="S02")
    transforms = static_transforms(bag)
    assert transforms
    # The same bag without its /tf_static.
    info = rosbag2_py.Info().read_metadata(str(bag), "")
    topics = [t.topic_metadata.name for t in info.topics_with_message_count if t.topic_metadata.name != "/tf_static"]
    stripped = tmp_path / "stripped"
    options = tmp_path / "convert.yaml"
    options.write_text(f"output_bags:\n- uri: {stripped}\n  storage_id: mcap\n  topics: [{', '.join(topics)}]\n")
    # `ros2 bag convert`, not rosbag2_py.bag_rewrite: its arguments differ between Jazzy and Lyrical.
    subprocess.run(["ros2", "bag", "convert", "-i", str(bag), "-o", str(options)], check=True, capture_output=True)
    assert not static_transforms(stripped)
    text = (out / "profile.yaml").read_text()
    map_dir = tmp_path / "map"
    text = re.sub(r'  map_dir: ".*"\n', f'  map_dir: "{map_dir}"\n', text).replace("  threads: 0\n", "  threads: 1\n")
    (out / "profile.yaml").write_text(text)
    header = next(ln for ln in text.splitlines() if "ros2 launch" in ln)
    command = [a if not a.startswith("bag:=") else f"bag:={stripped}" for a in shlex.split(header.lstrip("# "))]
    env = {**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0", "ROS_DOMAIN_ID": str(10 + (os.getpid() + 71) % 80)}
    publishers = []
    for t in transforms:
        tr, q = t.transform.translation, t.transform.rotation
        publishers.append(
            subprocess.Popen(
                ["ros2", "run", "tf2_ros", "static_transform_publisher", "--x", str(tr.x), "--y", str(tr.y), "--z",
                 str(tr.z), "--qx", str(q.x), "--qy", str(q.y), "--qz", str(q.z), "--qw", str(q.w), "--frame-id",
                 t.header.frame_id, "--child-frame-id", t.child_frame_id],
                env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
    log = tmp_path / "launch.log"
    try:
        with open(log, "w") as f:
            subprocess.run(command, stdout=f, stderr=subprocess.STDOUT, env=env, timeout=300, check=False)
    finally:
        for p in publishers:
            p.terminate()
            p.wait(timeout=10)
    assert mapio.validate_map(map_dir) == [], log.read_text()[-3000:]
    assert len(mapio.read_keyframes(map_dir / "floor_000")) > 5, log.read_text()[-3000:]


def test_a_sensor_that_moves_on_the_base_is_said(tmp_path: Path) -> None:
    """The mountings are read once, at the start: a LiDAR on a head that turns later was mapped as if it had not, and
    only `strataslam doctor` said it (audit FUS-15). One published on /tf that stays still is not said."""
    out = tmp_path / "sim"
    bag = export_bag(out, seconds=8.0, scenario="S02")
    text = (out / "profile.yaml").read_text()
    header = next(ln for ln in text.splitlines() if "ros2 launch" in ln)
    for name, turning in (("still", False), ("head", True)):
        copy = tmp_path / name
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions("", ""))
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(copy), storage_id=reader.get_metadata().storage_identifier),
                    rosbag2_py.ConverterOptions("", ""))
        topics = reader.get_all_topics_and_types()
        for t in topics:
            if t.name != "/tf_static":
                writer.create_topic(t)
        if not any(t.name == "/tf" for t in topics):
            writer.create_topic(rosbag2_py.TopicMetadata(id=0, name="/tf", type="tf2_msgs/msg/TFMessage",
                                                         serialization_format="cdr"))
        mountings, first, last = [], None, 0
        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            if topic == "/tf_static":
                mountings += deserialize_message(data, TFMessage).transforms
                continue
            first = t_ns if first is None else first
            if t_ns - last >= 20_000_000:  # the mountings at 50 Hz, as a joint state publisher sends them
                last = t_ns
                yaw = 0.2 * max(0.0, (t_ns - first) * 1e-9 - 3.0) if turning else 0.0
                moved = []
                for t in mountings:
                    m = deserialize_message(serialize_message(t), type(t))
                    m.header.stamp.sec, m.header.stamp.nanosec = divmod(t_ns, 1_000_000_000)
                    q, c, s = t.transform.rotation, math.cos(yaw / 2), math.sin(yaw / 2)
                    r = m.transform.rotation
                    r.w, r.x, r.y, r.z = c * q.w - s * q.z, c * q.x - s * q.y, c * q.y + s * q.x, c * q.z + s * q.w
                    moved.append(m)
                writer.write("/tf", serialize_message(TFMessage(transforms=moved)), t_ns)
            writer.write(topic, data, t_ns)
        del writer
        map_dir = tmp_path / f"map_{name}"
        (out / "profile.yaml").write_text(re.sub(r'  map_dir: ".*"\n', f'  map_dir: "{map_dir}"\n', text))
        command = [a if not a.startswith("bag:=") else f"bag:={copy}" for a in shlex.split(header.lstrip("# "))]
        env = {**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0", "ROS_DOMAIN_ID": str(10 + (os.getpid() + 73) % 80)}
        log = tmp_path / f"{name}.log"
        with open(log, "w") as f:
            subprocess.run(command, stdout=f, stderr=subprocess.STDOUT, env=env, timeout=300, check=False)
        said = log.read_text()
        assert "pipeline started" in said, said[-3000:]
        assert ("moves on base" in said) == turning, said[-3000:]
