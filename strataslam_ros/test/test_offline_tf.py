"""Offline, a sensor's mounting the bag lacks is given live by a static publisher (`static_transform_publisher`), as on
the Summit XL's 2024 recordings, whose TF has no IMU frame: the node took the TF from the bag alone and waited for it
forever."""

import os
import re
import shlex
import subprocess
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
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
