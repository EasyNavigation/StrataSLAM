"""More LiDARs (`sensors.lidar.extra_topics`, ADR-0195): each one's sweeps placed by its TF in the primary's and merged
into its scans; with the primary silent, the extras lead.

A room is split between two LiDARs: the primary, at the base, sees the floor and the walls along x; the extra, mounted
0.5 m up and turned 90 deg, sees the walls across and a pillar. The scans the node tracks must hold both halves where
they are in the room, and the odometry must go on while only the extra speaks.
"""

import itertools
import math
import os
import struct
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster

PROFILE = """\
strataslam:
  version: 1
robot:
  platform: ground
  base_frame: base_link
sensors:
  lidar:
    enabled: true
    topic: /points
    extra_topics: [/points_b]
    type: 3d
    min_range: 0.2
    max_range: 50.0
    deskew: false
multifloor:
  mode: single
fusion:
  colorize_cloud: false
output:
  map_dir: {map_dir}
runtime:
  threads: 1
"""

# The extra LiDAR on the base: 0.3 m ahead, 0.5 m up, turned 90 deg about z.
EXTRA_T = np.array([0.3, 0.0, 0.5])
EXTRA_R = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def halves() -> tuple[list[tuple[float, float, float]], list[tuple[float, float, float]]]:
    """An 8 x 6 x 3 m room: the floor and the walls at y = +-3 for the primary; the walls at x = +-4 and a pillar for
    the extra (in the base's frame)."""
    a, b = [], []
    for i in range(40):
        for j in range(30):
            a.append((-4.0 + 8.0 * i / 39, -3.0 + 6.0 * j / 29, -0.5))
    for k in range(15):
        z = -0.5 + 3.0 * k / 14
        for i in range(40):
            x = -4.0 + 8.0 * i / 39
            a += [(x, -3.0, z), (x, 3.0, z)]
        for j in range(30):
            y = -3.0 + 6.0 * j / 29
            b += [(-4.0, y, z), (4.0, y, z)]
        for n in range(12):
            ang = 2 * math.pi * n / 12
            b.append((1.5 + 0.2 * math.cos(ang), 1.0 + 0.2 * math.sin(ang), z))
    return a, b


PRIMARY, EXTRA_BASE = halves()
# The extra's points as it measures them: in its own frame.
EXTRA = [tuple(EXTRA_R.T @ (np.array(p) - EXTRA_T)) for p in EXTRA_BASE]


def cloud(stamp, frame: str, pts) -> PointCloud2:  # type: ignore[no-untyped-def]
    m = PointCloud2()
    m.header.frame_id = frame
    m.header.stamp = stamp
    m.height, m.width = 1, len(pts)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
    m.point_step, m.row_step = 12, 12 * len(pts)
    m.is_dense = True
    m.data = b"".join(struct.pack("<fff", *p) for p in pts)
    return m


def xyz(m: PointCloud2) -> np.ndarray:
    off = {f.name: f.offset for f in m.fields}
    raw = bytes(m.data)
    return np.array([struct.unpack_from("<fff", raw, i * m.point_step + off["x"]) for i in range(m.width * m.height)])


@pytest.fixture()
def ros_domain(monkeypatch):  # type: ignore[no-untyped-def]
    """A ROS domain of its own, so a parallel test or a running robot cannot talk to this node."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(10 + os.getpid() % 80))
    rclpy.init()
    yield
    rclpy.shutdown()


def test_an_extra_lidar_joins_the_primary_and_leads_while_it_is_silent(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    profile = tmp_path / "profile.yaml"
    profile.write_text(PROFILE.format(map_dir=tmp_path / "map"))
    log_path = tmp_path / "node.log"
    with open(log_path, "w") as log:
        exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
        proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}"],
                                stdout=log, stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
    node = Node("strataslam_extra_lidar_probe")
    tf = StaticTransformBroadcaster(node)
    mount = TransformStamped()
    mount.header.frame_id, mount.child_frame_id = "base_link", "lidar_b"
    mount.transform.translation.x, mount.transform.translation.z = float(EXTRA_T[0]), float(EXTRA_T[2])
    mount.transform.rotation.z, mount.transform.rotation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
    tf.sendTransform(mount)
    odom: list[int] = []
    node.create_subscription(Odometry, "/strataslam/odometry",
                             lambda m: odom.append(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec), 100)
    scans: list[np.ndarray] = []
    node.create_subscription(PointCloud2, "/strataslam/scan", lambda m: scans.append(xyz(m)), qos_profile_sensor_data)
    pub_a = node.create_publisher(PointCloud2, "/points", qos_profile_sensor_data)
    pub_b = node.create_publisher(PointCloud2, "/points_b", qos_profile_sensor_data)

    def send(k: int, primary: bool) -> None:
        s = node.get_clock().now().to_msg()
        s.sec, s.nanosec = 1000 + k // 10, (k % 10) * 100_000_000
        if primary:
            pub_a.publish(cloud(s, "base_link", PRIMARY))
        pub_b.publish(cloud(s, "lidar_b", EXTRA))
        end = time.monotonic() + 0.15
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    try:
        end = time.monotonic() + 30.0
        while (pub_a.get_subscription_count() == 0 or pub_b.get_subscription_count() == 0) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert pub_b.get_subscription_count() > 0, "the node never subscribed to /points_b"
        for k in range(25):
            send(k, True)
        assert scans, f"no scan published; log:\n{log_path.read_text()[-3000:]}"
        both = scans[-1]
        # Both halves, each where it is in the room: the extra's walls at x = +-4, not at y = +-4 (unplaced).
        near = lambda c, v: np.abs(c - v) < 0.05
        assert near(both[:, 0], 4.0).sum() > 100 and near(both[:, 0], -4.0).sum() > 100, both[:5]
        assert near(both[:, 1], 3.0).sum() > 100 and near(both[:, 1], -3.0).sum() > 100
        assert not (near(np.abs(both[:, 1]), 4.0) & (np.abs(both[:, 0]) < 3.5)).any()
        # The primary stops: the extra leads.
        before = len(odom)
        for k in range(25, 50):
            send(k, False)
        led = [o for o in odom[before:] if o > 1_002_400_000_000 + 300_000_000]
        assert len(led) >= 10, (len(odom) - before, led[:3])
        # Back: the primary leads again.
        for k in range(50, 65):
            send(k, True)
        assert proc.poll() is None, f"node died (rc {proc.returncode}); log:\n{log_path.read_text()[-3000:]}"
        assert odom[-1] >= 1_006_000_000_000, odom[-3:]
        assert all(b > a for a, b in itertools.pairwise(odom)), "odometry stamps went back"
    finally:
        proc.send_signal(2)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
        node.destroy_node()
    text = log_path.read_text()
    assert "/points_b (lidar_b) joins the LiDAR /points, 0.58 m from it" in text, text[-3000:]
    assert "the LiDAR /points is silent: the scans go on with sensors.lidar.extra_topics alone" in text, text[-3000:]
    assert "the LiDAR /points is back: its sweeps lead again" in text, text[-3000:]
