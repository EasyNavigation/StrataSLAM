"""Offline bags compressed file by file (`ros2 bag record --compression-mode file`: each file `*.mcap.zstd`) are read as
`ros2 bag play` reads them; the plain reader did not open them."""

import os
import re
import shlex
import subprocess
from pathlib import Path

import rosbag2_py
from ros_helpers import export_bag

from strataslam_tools import mapio


def test_a_bag_compressed_file_by_file_is_mapped(tmp_path: Path) -> None:
    out = tmp_path / "sim"
    bag = export_bag(out, seconds=6.0, scenario="S02")
    packed = tmp_path / "packed"
    options = tmp_path / "convert.yaml"
    # The topics listed: without them the rewrite writes none.
    info = rosbag2_py.Info().read_metadata(str(bag), "")
    topics = [t.topic_metadata.name for t in info.topics_with_message_count]
    options.write_text(
        f"output_bags:\n- uri: {packed}\n  storage_id: mcap\n  compression_mode: file\n  compression_format: zstd\n"
        f"  topics: [{', '.join(topics)}]\n"
    )
    # `ros2 bag convert`, not rosbag2_py.bag_rewrite: its arguments differ between Jazzy and Lyrical.
    subprocess.run(["ros2", "bag", "convert", "-i", str(bag), "-o", str(options)], check=True, capture_output=True)
    assert list(packed.glob("*.mcap.zstd")), sorted(p.name for p in packed.iterdir())
    assert rosbag2_py.Info().read_metadata(str(packed), "").message_count == info.message_count
    text = (out / "profile.yaml").read_text()
    map_dir = tmp_path / "map"
    text = re.sub(r'  map_dir: ".*"\n', f'  map_dir: "{map_dir}"\n', text).replace("  threads: 0\n", "  threads: 1\n")
    (out / "profile.yaml").write_text(text)
    header = next(ln for ln in text.splitlines() if "ros2 launch" in ln)
    command = [a if not a.startswith("bag:=") else f"bag:={packed}" for a in shlex.split(header.lstrip("# "))]
    env = {**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0", "ROS_DOMAIN_ID": str(10 + (os.getpid() + 67) % 80)}
    log = tmp_path / "launch.log"
    with open(log, "w") as f:
        subprocess.run(command, stdout=f, stderr=subprocess.STDOUT, env=env, timeout=600, check=False)
    assert mapio.validate_map(map_dir) == [], log.read_text()[-3000:]
    assert len(mapio.read_keyframes(map_dir / "floor_000")) > 5, log.read_text()[-3000:]
