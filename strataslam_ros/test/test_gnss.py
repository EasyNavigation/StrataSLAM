"""A GNSS receiver's fixes place the saved map on the Earth (ADR-0191): a simulator bag with a fix a second from its
ground truth, the antenna mounted off the base in its TF, gives a georef.yaml whose residuals are the fixes' noise and
a gps.csv with the antenna's place from the TF."""

import math
import os
import re
import subprocess
from pathlib import Path

import numpy as np
import rosbag2_py
from geometry_msgs.msg import TransformStamped
from rclpy.serialization import serialize_message
from ros_helpers import export_bag
from sensor_msgs.msg import NavSatFix, NavSatStatus
from tf2_msgs.msg import TFMessage

from strataslam_tools import mapio

ORIGIN = (40.2840102, -3.8215029, 712.0)  # the world frame's origin on the Earth
HEADING = math.radians(30.0)  # the world's x axis, counterclockwise from east
ANTENNA = (0.5, 0.2, 0.8)  # gps_link in base_link


def geodetic(east: float, north: float, up: float) -> tuple[float, float, float]:
    """A point near ORIGIN by the ellipsoid's radii of curvature there (WGS84): within a millimetre over 100 m."""
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    lat = math.radians(ORIGIN[0])
    w = math.sqrt(1 - e2 * math.sin(lat) ** 2)
    m, n = a * (1 - e2) / w**3, a / w
    return (ORIGIN[0] + math.degrees(north / m), ORIGIN[1] + math.degrees(east / (n * math.cos(lat))), ORIGIN[2] + up)


def with_fixes(src: Path, dst: Path, truth: np.ndarray, sigma: float) -> Path:
    """`src` plus /gps/fix once a second (the antenna's true place, `sigma` m of noise) and base_link -> gps_link."""
    rng = np.random.default_rng(4)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(src)), rosbag2_py.ConverterOptions("", ""))
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(dst), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    for t in reader.get_all_topics_and_types():
        writer.create_topic(t)
    writer.create_topic(rosbag2_py.TopicMetadata(id=0, name="/gps/fix", type="sensor_msgs/msg/NavSatFix",
                                                 serialization_format="cdr"))
    first, next_fix = None, None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if first is None:
            first = next_fix = t_ns
            tr = TransformStamped()
            tr.header.stamp.sec, tr.header.stamp.nanosec = divmod(t_ns, 1_000_000_000)
            tr.header.frame_id, tr.child_frame_id = "base_link", "gps_link"
            tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = ANTENNA
            tr.transform.rotation.w = 1.0
            writer.write("/tf_static", serialize_message(TFMessage(transforms=[tr])), t_ns)
        while next_fix is not None and next_fix <= t_ns:
            k = min(np.searchsorted(truth[:, 0], next_fix * 1e-9), len(truth) - 1)
            x, y, z, qx, qy, qz, qw = truth[k, 1:]
            yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            ax = x + math.cos(yaw) * ANTENNA[0] - math.sin(yaw) * ANTENNA[1]
            ay = y + math.sin(yaw) * ANTENNA[0] + math.cos(yaw) * ANTENNA[1]
            e = math.cos(HEADING) * ax - math.sin(HEADING) * ay + rng.normal(0, sigma)
            n = math.sin(HEADING) * ax + math.cos(HEADING) * ay + rng.normal(0, sigma)
            fix = NavSatFix()
            fix.header.stamp.sec, fix.header.stamp.nanosec = divmod(next_fix, 1_000_000_000)
            fix.header.frame_id = "gps_link"
            fix.status.status = NavSatStatus.STATUS_FIX
            fix.latitude, fix.longitude, fix.altitude = geodetic(e, n, z + ANTENNA[2] + rng.normal(0, sigma))
            fix.position_covariance = [sigma**2, 0.0, 0.0, 0.0, sigma**2, 0.0, 0.0, 0.0, sigma**2]
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            writer.write("/gps/fix", serialize_message(fix), next_fix)
            next_fix += 1_000_000_000
        writer.write(topic, data, t_ns)
    del writer
    return dst


def test_a_receivers_fixes_place_the_saved_map_on_the_earth(tmp_path: Path) -> None:
    sim = tmp_path / "sim"
    bag = export_bag(sim, seconds=20.0, scenario="S01")
    truth = np.loadtxt(sim / "trajectory.tum")
    fixed = with_fixes(bag, tmp_path / "fixed", truth, sigma=0.05)
    map_dir = tmp_path / "map"
    text = (sim / "profile.yaml").read_text()
    text = re.sub(r'  map_dir: ".*"\n', f'  map_dir: "{map_dir}"\n', text).replace("  threads: 0\n", "  threads: 1\n")
    assert "  gnss:\n    enabled: false\n" in text  # the exporter writes every option
    text = text.replace("  gnss:\n    enabled: false\n", "  gnss:\n    enabled: true\n", 1)
    profile = sim / "profile_gnss.yaml"  # beside the vocabulary it names
    profile.write_text(text)
    env = {**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0", "ROS_DOMAIN_ID": str(10 + (os.getpid() + 53) % 80)}
    log = tmp_path / "launch.log"
    with open(log, "w") as f:
        subprocess.run(["ros2", "launch", "strataslam_ros", "strataslam.launch.py", f"profile:={profile}",
                        f"bag:={fixed}", "features_topic:=/strataslam/features"], stdout=f, stderr=subprocess.STDOUT,
                       env=env, timeout=600, check=False)
    out = log.read_text()
    assert mapio.validate_map(map_dir) == [], out[-3000:]
    assert "gnss: antenna gps_link at (0.500, 0.200, 0.800) m in base_link" in out, out[-3000:]
    geo = mapio.read_georef(map_dir)
    assert geo is not None and geo["georeferenced"], (geo, out[-3000:])
    assert geo["fixes"]["used"] >= 15, geo
    # The map's own drift and 5 cm of noise: decimetres, not the antenna's 0.5 m nor a turn.
    assert geo["residuals"]["horizontal_rms_m"] < 0.25, geo
    gnss = mapio.read_gnss(map_dir / "floor_000")
    assert gnss is not None and np.allclose(gnss["antenna_x"], 0.5) and np.allclose(gnss["antenna_z"], 0.8)
    assert gnss["used"].sum() == geo["fixes"]["used"]
    # The map's keyframes on the Earth agree with the truth: the heading the world's plus the map's start.
    kf = mapio.read_keyframes(map_dir / "floor_000")
    start = truth[np.searchsorted(truth[:, 0], kf[0, 1] * 1e-9)]
    yaw0 = math.atan2(2 * (start[7] * start[6] + start[4] * start[5]), 1 - 2 * (start[5] ** 2 + start[6] ** 2))
    assert abs(math.remainder(math.radians(geo["heading_deg"]) - (HEADING + yaw0), 2 * math.pi)) < math.radians(1.5), geo
