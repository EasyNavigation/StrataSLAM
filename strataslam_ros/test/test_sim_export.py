"""The simulator's bag exporter: the wheels' and the IMU's messages carry what a filter playing along needs (a
velocity, covariances from the simulator's noise), and the profile it writes beside the bag maps the bag as the
scenario is meant to (its timeouts, its wheel odometry, the vocabulary of its descriptors)."""

import itertools
import math
import os
import re
import shlex
import subprocess
from pathlib import Path

import rosbag2_py
import yaml
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from ros_helpers import export_bag
from sensor_msgs.msg import Imu

from strataslam_ros import _strataslam_py
from strataslam_tools import cli, mapio

# The simulator's noise (strataslam_sim::SimConfig): IMU densities and rate, the wheels' per-step sigmas and rate.
ACCEL_DENSITY, GYRO_DENSITY, IMU_HZ = 2.0e-3, 1.7e-4, 200.0
ODOM_TRANS_SIGMA, ODOM_ROT_SIGMA, ODOM_SCALE_SIGMA, ODOM_HZ = 5e-4, 5e-4, 0.01, 20.0


def messages(bag: Path, topic: str, kind: type) -> list:
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    out = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        out.append(deserialize_message(data, kind))
    return out


def test_the_wheels_carry_their_velocity_and_noise(tmp_path: Path) -> None:
    bag = export_bag(tmp_path, seconds=4.0, scenario="S14")
    odom = messages(bag, "/odom", Odometry)
    assert len(odom) > 60
    first = odom[0]
    assert first.twist.twist.linear.x == 0.0 and first.pose.covariance[0] == 0.0  # nothing moved yet
    for prev, cur in itertools.pairwise(odom):
        dt = (cur.header.stamp.sec - prev.header.stamp.sec) + (cur.header.stamp.nanosec - prev.header.stamp.nanosec) * 1e-9
        p, q = prev.pose.pose.position, cur.pose.pose.position
        speed = math.dist((p.x, p.y, p.z), (q.x, q.y, q.z)) / dt
        v = cur.twist.twist.linear
        assert math.isclose(math.hypot(v.x, v.y, v.z), speed, rel_tol=1e-6, abs_tol=1e-9)
        # The step's noise as a velocity's, the scale error growing with the speed.
        var_v = (ODOM_TRANS_SIGMA / dt) ** 2 + (ODOM_SCALE_SIGMA * speed) ** 2
        assert math.isclose(cur.twist.covariance[0], var_v, rel_tol=1e-6)
        assert cur.twist.covariance[0] == cur.twist.covariance[7] == cur.twist.covariance[14]
        assert math.isclose(cur.twist.covariance[35], (ODOM_ROT_SIGMA / dt) ** 2, rel_tol=1e-6)
        # The pose's: what the steps so far added.
        assert cur.pose.covariance[0] > prev.pose.covariance[0]
        assert cur.pose.covariance[35] > prev.pose.covariance[35]
    walking = odom[-1].twist.twist.linear
    assert 0.5 < math.hypot(walking.x, walking.y) < 2.0  # the simulated walk, in the base frame
    assert abs(walking.x) > abs(walking.y)  # forward
    assert math.isclose(odom[-1].pose.covariance[35], (len(odom) - 1) * ODOM_ROT_SIGMA**2, rel_tol=1e-6)


def test_the_imu_carries_its_noise(tmp_path: Path) -> None:
    bag = export_bag(tmp_path, seconds=1.0, scenario="S06")
    imu = messages(bag, "/camera/imu", Imu)
    assert len(imu) > 100
    for m in imu[:: len(imu) // 10]:
        for i in (0, 4, 8):  # the diagonal: white noise of each axis at the IMU's rate
            assert math.isclose(m.linear_acceleration_covariance[i], ACCEL_DENSITY**2 * IMU_HZ, rel_tol=1e-9)
            assert math.isclose(m.angular_velocity_covariance[i], GYRO_DENSITY**2 * IMU_HZ, rel_tol=1e-9)
        assert m.orientation_covariance[0] == -1.0  # no orientation (REP-145)


def test_the_written_profile_maps_the_bag(tmp_path: Path) -> None:
    out = tmp_path / "sim"
    bag = export_bag(out, seconds=12.0, scenario="S14")
    profile = out / "profile.yaml"
    errors, warnings = _strataslam_py.validate_profile(str(profile))
    assert errors == [] and warnings == []
    text = profile.read_text()
    # The scenario's settings: its tracking-loss timeout, its wheels on /odom, the vocabulary of its descriptors.
    assert "  tracking_loss_timeout: 0.5\n" in text
    assert re.search(r'external_odometry:\n    enabled: true\n(    time_offset: [^\n]*\n)?    topic: "/odom"', text)
    assert '  vocabulary: "vocab.bin"\n' in text and (out / "vocab.bin").exists()
    # The command in its header maps the bag; its map goes to the test's folder, not to the user's.
    header = next(ln for ln in text.splitlines() if "ros2 launch" in ln)
    command = shlex.split(header.lstrip("# "))
    assert f"bag:={bag}" in command and "features_topic:=/strataslam/features" in command
    map_dir = tmp_path / "map"
    text = re.sub(r'  map_dir: ".*"\n', f'  map_dir: "{map_dir}"\n', text)
    text = text.replace("  threads: 0\n", "  threads: 1\n")
    profile.write_text(text)
    env = {**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0", "ROS_DOMAIN_ID": str(10 + (os.getpid() + 53) % 80)}
    log = tmp_path / "launch.log"
    with open(log, "w") as f:
        subprocess.run(command, stdout=f, stderr=subprocess.STDOUT, env=env, timeout=600, check=False)
    assert mapio.validate_map(map_dir) == [], log.read_text()[-3000:]
    assert len(mapio.read_manifest(map_dir)["floors"]) == 1


def test_a_profile_that_fuses_on_save_leaves_the_fused_building_beside_the_map(tmp_path: Path) -> None:
    """output.fuse_on_save: the saved map gets `fused/` as `strataslam fuse` writes it, and the node says so; the map
    itself is the same as without it (ADR-0087). output.traversability: and `traversability/`, as the command makes it
    with the same limits (ADR-0219)."""
    out = tmp_path / "sim"
    bag = export_bag(out, seconds=8.0, scenario="S14")
    text = (out / "profile.yaml").read_text()
    map_dir = tmp_path / "map"
    text = re.sub(r'  map_dir: ".*"\n', f'  map_dir: "{map_dir}"\n', text)
    text = text.replace("  threads: 0\n", "  threads: 1\n").replace("  fuse_on_save: false\n", "  fuse_on_save: true\n")
    text, n = re.subn(r"  traversability:\n    enabled: false\n    max_step: [^\n]*\n", "  traversability:\n    enabled: true\n    max_step: 0.03\n", text)
    assert "  fuse_on_save: true\n" in text and n == 1
    (out / "profile.yaml").write_text(text)
    header = next(ln for ln in text.splitlines() if "ros2 launch" in ln)
    command = shlex.split(header.lstrip("# "))
    env = {**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0", "ROS_DOMAIN_ID": str(10 + (os.getpid() + 59) % 80)}
    log = tmp_path / "launch.log"
    with open(log, "w") as f:
        subprocess.run(command, stdout=f, stderr=subprocess.STDOUT, env=env, timeout=600, check=False)
    assert mapio.validate_map(map_dir) == [], log.read_text()[-3000:]
    assert set(mapio.read_fused(map_dir)) == {int(f["id"]) for f in mapio.read_manifest(map_dir)["floors"]}
    assert (map_dir / "fused" / "global_cloud.pcd").exists() and (map_dir / "fused" / "fusion_report.yaml").exists()
    assert "fused into" in log.read_text(), log.read_text()[-3000:]
    assert "/fused, with the profile's 3 m between floors" in log.read_text()  # as `strataslam fuse` (ADR-0280)
    assert bag.exists()
    # output.grid (on by default): each floor's occupancy grid beside it, the one `strataslam export --format grid`
    # makes, to the pixel (ADR-0193).
    assert "  grid: true\n" in text and "save_map: grid " in log.read_text(), log.read_text()[-3000:]
    assert cli.main(["export", str(map_dir), "--format", "grid"]) == 0
    for f in mapio.read_manifest(map_dir)["floors"]:
        saved = map_dir / f["dir"] / "occupancy.pgm"
        assert saved.exists() and (map_dir / f["dir"] / "occupancy.yaml").exists(), f
        assert saved.read_bytes() == (map_dir / "export" / f"{f['dir']}.pgm").read_bytes(), f
        a, b = (yaml.safe_load(p.read_text()) for p in (saved.with_suffix(".yaml"), map_dir / "export" / f"{f['dir']}.yaml"))
        assert a["origin"] == b["origin"] and a["resolution"] == b["resolution"] and a["image"] == "occupancy.pgm"
    # The traversability, after the grids it reads and with the profile's limits.
    assert "save_map: traversability " in log.read_text(), log.read_text()[-3000:]
    written = {p.relative_to(map_dir): p.read_bytes() for p in (map_dir / "traversability").rglob("*") if p.is_file()}
    assert {p.name for p in written} >= {"costmap.pgm", "costmap.yaml", "layers.yaml", "transitions.yaml"}
    assert cli.main(["traversability", str(map_dir), "--max-step", "0.03"]) == 0
    assert written == {p.relative_to(map_dir): p.read_bytes() for p in (map_dir / "traversability").rglob("*") if p.is_file()}

