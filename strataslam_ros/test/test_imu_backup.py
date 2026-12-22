"""A backup IMU (`sensors.imu.backup_topic`, ADR-0196) takes over while the primary is silent, and gives it back.

A static robot in a room: a LiDAR, the primary IMU at the base and a backup turned 90 deg about z. The primary stops
for two seconds: the node says the backup leads, then that the primary is back, and keeps tracking throughout.
"""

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
from sensor_msgs.msg import Imu, PointCloud2, PointField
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
    type: 3d
    min_range: 0.2
    max_range: 50.0
    deskew: false
  imu:
    enabled: true
    topic: /imu
    backup_topic: /imu_b
    floor_changes: false
multifloor:
  mode: single
fusion:
  colorize_cloud: false
output:
  map_dir: {map_dir}
runtime:
  threads: 1
"""


def room() -> bytes:
    pts = []
    for i in range(40):
        for j in range(30):
            pts.append((-4.0 + 8.0 * i / 39, -3.0 + 6.0 * j / 29, -0.5))
    for k in range(15):
        z = -0.5 + 3.0 * k / 14
        for i in range(40):
            x = -4.0 + 8.0 * i / 39
            pts += [(x, -3.0, z), (x, 3.0, z)]
        for j in range(30):
            y = -3.0 + 6.0 * j / 29
            pts += [(-4.0, y, z), (4.0, y, z)]
        for n in range(12):
            a = 2 * math.pi * n / 12
            pts.append((1.5 + 0.2 * math.cos(a), 1.0 + 0.2 * math.sin(a), z))
    return b"".join(struct.pack("<fff", *p) for p in pts)


ROOM = room()


def cloud(stamp) -> PointCloud2:  # type: ignore[no-untyped-def]
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = "base_link", stamp
    m.height, m.width = 1, len(ROOM) // 12
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
    m.point_step, m.row_step, m.is_dense, m.data = 12, len(ROOM), True, ROOM
    return m


def imu(stamp, frame: str, accel, gyro) -> Imu:  # type: ignore[no-untyped-def]
    m = Imu()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (float(v) for v in accel)
    m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in gyro)
    m.orientation_covariance[0] = -1.0
    return m


@pytest.fixture()
def ros_domain(monkeypatch):  # type: ignore[no-untyped-def]
    monkeypatch.setenv("ROS_DOMAIN_ID", str(10 + os.getpid() % 80))
    rclpy.init()
    yield
    rclpy.shutdown()


def test_a_backup_imu_takes_over_while_the_primary_is_silent(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    profile = tmp_path / "profile.yaml"
    profile.write_text(PROFILE.format(map_dir=tmp_path / "map"))
    log_path = tmp_path / "node.log"
    with open(log_path, "w") as log:
        exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
        proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}"],
                                stdout=log, stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
    node = Node("strataslam_imu_backup_probe")
    tf = StaticTransformBroadcaster(node)
    mount = TransformStamped()
    mount.header.frame_id, mount.child_frame_id = "base_link", "imu_b"
    mount.transform.translation.x = 0.2
    mount.transform.rotation.z, mount.transform.rotation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
    tf.sendTransform(mount)
    odom: list[int] = []
    node.create_subscription(Odometry, "/strataslam/odometry",
                             lambda m: odom.append(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec), 100)
    pub_a = node.create_publisher(PointCloud2, "/points", qos_profile_sensor_data)
    pub_i = node.create_publisher(Imu, "/imu", qos_profile_sensor_data)
    pub_b = node.create_publisher(Imu, "/imu_b", qos_profile_sensor_data)
    rng = np.random.default_rng(3)
    try:
        end = time.monotonic() + 30.0
        while (pub_a.get_subscription_count() == 0 or pub_b.get_subscription_count() == 0) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert pub_b.get_subscription_count() > 0, "the node never subscribed to /imu_b"
        # 9 s at 100 Hz: the primary silent from 4 to 6 s.
        for k in range(900):
            ns = 1_000_000_000_000 + k * 10_000_000
            s = node.get_clock().now().to_msg()
            s.sec, s.nanosec = ns // 10**9, ns % 10**9
            g = 9.81 + rng.normal(0, 0.02, 3) * [1, 1, 1]
            if not 400 <= k < 600:
                pub_i.publish(imu(s, "base_link", [g[0] - 9.81, g[1] - 9.81, g[2]], rng.normal(0, 1e-3, 3)))
            # The backup turned 90 deg about z: the base's x is its -y, the base's y its x.
            pub_b.publish(imu(s, "imu_b", [g[1] - 9.81, -(g[0] - 9.81), g[2]], rng.normal(0, 1e-3, 3)))
            if k % 10 == 0:
                pub_a.publish(cloud(s))
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(0.01)
        stop = time.monotonic() + 1.0
        while time.monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert proc.poll() is None, f"node died (rc {proc.returncode}); log:\n{log_path.read_text()[-3000:]}"
        assert [o for o in odom if 1_004_200_000_000 < o < 1_005_800_000_000], "no tracking while the primary was silent"
    finally:
        proc.send_signal(2)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
        node.destroy_node()
    text = log_path.read_text()
    assert "/imu_b (imu_b) is the backup of the IMU /imu, 0.20 m from it" in text, text[-3000:]
    assert "the IMU /imu is silent: its samples come from /imu_b as it would have read them" in text, text[-3000:]
    assert "the IMU /imu is back: its samples lead again" in text, text[-3000:]
    # Only then: the backup heard first at the start does not take over from a primary that speaks.
    assert text.count("the IMU /imu is silent") == 1 and text.count("the IMU /imu is back") == 1, text[-3000:]
