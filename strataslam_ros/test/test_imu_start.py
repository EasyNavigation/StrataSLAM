"""The pipeline waits for an enabled IMU before it starts, and says so; an IMU without a frame_id is said too.

Regression test for the 2026-12-08 audit (FUS-04): the pipeline fixes the extrinsics when it starts, and it started
with the first scan. Scans before the first IMU message, or an IMU whose messages carry no frame_id, left the IMU
mounted like the base, in silence, for the whole run.

A disabled IMU is still read to say a base whose z points down by its gravity: without the IMU the map's up is the
TF's, and NTU VIRAL's FRD base drew it upside down in silence.
"""

import os
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from test_malformed_clouds import ROOM, ROOM_N, cloud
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
multifloor:
  mode: single
fusion:
  colorize_cloud: false
output:
  map_dir: {map_dir}
runtime:
  threads: 1
"""


@pytest.fixture()
def ros_domain(monkeypatch):  # type: ignore[no-untyped-def]
    """A ROS domain of its own, so a parallel test or a running robot cannot talk to this node."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(10 + (os.getpid() + 37) % 80))
    rclpy.init()
    yield
    rclpy.shutdown()


class Run:
    """The node on a profile with a LiDAR and an IMU, and a probe that feeds it a still robot in a room."""

    def __init__(self, tmp_path: Path, imu_enabled: bool = True) -> None:
        profile = tmp_path / "profile.yaml"
        text = PROFILE.format(map_dir=tmp_path / "map")
        if not imu_enabled:
            text = text.replace("    enabled: true\n    topic: /imu", "    enabled: false\n    topic: /imu")
        profile.write_text(text)
        self.log_path = tmp_path / "node.log"
        exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
        with open(self.log_path, "w") as log:
            self.proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}"], stdout=log,
                                         stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
        self.node = Node("strataslam_imu_start_probe")
        self.odom: list[float] = []
        self.node.create_subscription(Odometry, "/strataslam/odometry", lambda m: self.odom.append(time.monotonic()), 100)
        self.points = self.node.create_publisher(PointCloud2, "/points", qos_profile_sensor_data)
        self.imu = self.node.create_publisher(Imu, "/imu", qos_profile_sensor_data)
        self.t = 1000.0
        tf = TransformStamped()
        tf.header.frame_id = "base_link"
        tf.child_frame_id = "imu_link"
        tf.transform.translation.z = 0.2
        tf.transform.rotation.w = 1.0
        self.tf = StaticTransformBroadcaster(self.node)
        self.tf.sendTransform(tf)
        end = time.monotonic() + 30.0
        while (self.points.get_subscription_count() == 0 or self.imu.get_subscription_count() == 0) and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        assert self.points.get_subscription_count() > 0, "the node never subscribed to /points"

    def stamp(self, t: float):  # type: ignore[no-untyped-def]
        s = self.node.get_clock().now().to_msg()
        s.sec, s.nanosec = int(t), round((t % 1) * 1e9) % 1_000_000_000
        return s

    def send(self, scans: int, imu_frame: str | None, gravity_z: float = 9.80665) -> None:
        """`scans` scans at 10 Hz, each with ten IMU samples of a still body before it unless `imu_frame` is None."""
        for _ in range(scans):
            if imu_frame is not None:
                for k in range(10):
                    m = Imu()
                    m.header.frame_id = imu_frame
                    m.header.stamp = self.stamp(self.t + 0.01 * k)
                    m.linear_acceleration.z = gravity_z
                    m.orientation_covariance[0] = -1.0
                    self.imu.publish(m)
            self.t += 0.1
            self.points.publish(cloud(self.stamp(self.t), ROOM_N, 16, ROOM))
            end = time.monotonic() + 0.15
            while time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.02)

    def close(self) -> str:
        self.proc.send_signal(2)
        try:
            self.proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.node.destroy_node()
        return self.log_path.read_text()


def test_scans_before_the_imu_wait_for_it(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    run = Run(tmp_path)
    try:
        run.send(30, imu_frame=None)
        assert not run.odom, "the pipeline started before the IMU sent anything"
        assert run.proc.poll() is None, f"node died; log:\n{run.log_path.read_text()[-3000:]}"
        run.send(30, imu_frame="imu_link")
        assert run.odom, f"no odometry once the IMU sent; log:\n{run.log_path.read_text()[-3000:]}"
    finally:
        text = run.close()
    assert "waiting for the IMU on /imu" in text, text[-3000:]
    assert "carry no frame_id" not in text, text[-3000:]


def test_an_imu_without_a_frame_id_is_said(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    run = Run(tmp_path)
    try:
        run.send(30, imu_frame="")
        assert run.odom, f"no odometry; log:\n{run.log_path.read_text()[-3000:]}"
    finally:
        text = run.close()
    assert "the IMU's messages carry no frame_id" in text, text[-3000:]


def test_a_disabled_imu_says_a_base_whose_z_points_down(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    # NTU VIRAL: its VN100's FRD frame (z down) as the base; without the IMU the map was drawn upside down in silence.
    run = Run(tmp_path, imu_enabled=False)
    try:
        run.send(30, imu_frame="imu_link", gravity_z=-9.80665)
        assert run.odom, f"no odometry; log:\n{run.log_path.read_text()[-3000:]}"
    finally:
        text = run.close()
    assert "sensors.imu is disabled, but its messages on /imu put up 180 deg from base_link's z" in text, text[-3000:]


def test_a_disabled_imu_says_nothing_of_a_z_up_base(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    run = Run(tmp_path, imu_enabled=False)
    try:
        run.send(30, imu_frame="imu_link")
        assert run.odom, f"no odometry; log:\n{run.log_path.read_text()[-3000:]}"
    finally:
        text = run.close()
    assert "sensors.imu is disabled" not in text, text[-3000:]
