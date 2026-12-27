"""More RGB-D cameras (`sensors.camera.extra_cameras`, ADR-0242): one pose from what all of them see, each placed by its
TF; with the primary silent, the extras go on.

The primary looks at a bare wall: it gives no keypoint, and alone it would never start. The one behind it sees a
texture, so there is odometry only if its images take part; and its frames come 10 ms after the primary's.
"""

import itertools
import math
import os
import random
import struct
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
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

PROFILE = """\
strataslam:
  version: 1
robot:
  platform: ground
  base_frame: base_link
sensors:
  camera:
    enabled: true
    rgb_topic: /front/rgb
    depth_topic: /front/depth
    info_topic: /front/info
    extra_cameras:
      - {{rgb_topic: /rear/rgb, depth_topic: /rear/depth, info_topic: /rear/info}}
multifloor:
  mode: single
output:
  map_dir: {map_dir}
runtime:
  threads: {threads}
"""
W, H, CELL = 320, 240, 8


def texture() -> bytes:
    rng = random.Random(7)
    rows = [b"".join(bytes([rng.randrange(20, 235)]) * CELL for _ in range(W // CELL)) for _ in range(H // CELL)]
    return b"".join(r * CELL for r in rows)


GREY = {"front": bytes([90]) * (W * H), "rear": texture()}
DEPTH = struct.pack("<H", 2000) * (W * H)  # mm


@pytest.fixture()
def ros_domain(monkeypatch):  # type: ignore[no-untyped-def]
    """A ROS domain of its own, so a parallel test or a running robot cannot talk to this node."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(10 + os.getpid() % 80))
    rclpy.init()
    yield
    rclpy.shutdown()


def mount(camera: str, x: float, yaw: float) -> TransformStamped:
    """An optical frame looking along `yaw` from `x` ahead of the base."""
    m = TransformStamped()
    m.header.frame_id, m.child_frame_id = "base_link", camera
    m.transform.translation.x, m.transform.translation.z = x, 0.5
    c, s = math.cos(yaw / 2), math.sin(yaw / 2)
    # Rz(yaw) * the optical frame's (-0.5, 0.5, -0.5, 0.5)
    qx, qy, qz, qw = -0.5, 0.5, -0.5, 0.5
    r = m.transform.rotation
    r.x, r.y, r.z, r.w = c * qx - s * qy, c * qy + s * qx, c * qz + s * qw, c * qw - s * qz
    return m


@pytest.mark.parametrize("threads", [1, 2])
def test_an_extra_camera_joins_the_primary_and_goes_on_without_it(ros_domain, tmp_path: Path, threads: int) -> None:  # type: ignore[no-untyped-def]
    profile = tmp_path / "profile.yaml"
    profile.write_text(PROFILE.format(map_dir=tmp_path / "map", threads=threads))
    log_path = tmp_path / "node.log"
    with open(log_path, "w") as log:
        exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
        proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}"],
                                stdout=log, stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
    node = Node("strataslam_extra_camera_probe")
    tf = StaticTransformBroadcaster(node)
    tf.sendTransform([mount("front", 0.3, 0.0), mount("rear", -0.3, math.pi)])
    odom: list[int] = []
    poses: list[tuple[float, float]] = []

    def on_odom(m: Odometry) -> None:
        odom.append(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)
        poses.append((m.pose.pose.position.x, m.pose.pose.position.y))

    node.create_subscription(Odometry, "/strataslam/odometry", on_odom, 100)
    kinds = {"rgb": Image, "depth": Image, "info": CameraInfo}
    pubs = {(c, k): node.create_publisher(t, f"/{c}/{k}", qos_profile_sensor_data)
            for c in ("front", "rear") for k, t in kinds.items()}

    def send(k: int, cameras: tuple[str, ...]) -> None:
        for c in cameras:
            stamp = node.get_clock().now().to_msg()
            stamp.sec, stamp.nanosec = 1000 + k // 10, (k % 10) * 100_000_000 + (10_000_000 if c == "rear" else 0)
            info = CameraInfo(height=H, width=W, k=[250.0, 0.0, W / 2, 0.0, 250.0, H / 2, 0.0, 0.0, 1.0])
            rgb = Image(height=H, width=W, encoding="mono8", step=W, data=GREY[c])
            depth = Image(height=H, width=W, encoding="16UC1", step=2 * W, data=DEPTH)
            for kind, m in (("info", info), ("depth", depth), ("rgb", rgb)):
                m.header.stamp, m.header.frame_id = stamp, c
                pubs[c, kind].publish(m)
        end = time.monotonic() + 0.12
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    try:
        end = time.monotonic() + 30.0
        while any(p.get_subscription_count() == 0 for p in pubs.values()) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert all(p.get_subscription_count() > 0 for p in pubs.values()), "a camera topic without subscription"
        k = 0
        while len(odom) < 10 and k < 200:  # a loaded machine drops the first ones
            send(k, ("front", "rear"))
            k += 1
        # The rear one's texture gives the odometry, at the primary's stamps, and the robot is still.
        text = log_path.read_text()
        assert len(odom) >= 10, f"{len(odom)} odometry messages; log:\n{text[-3000:]}"
        assert all(o % 100_000_000 == 0 for o in odom), odom[:3]
        assert max(math.hypot(*p) for p in poses) < 0.02, poses[-3:]
        # The primary stops: the rear one leads, at its own stamps.
        before = len(odom)
        for _ in range(25):
            send(k, ("rear",))
            k += 1
        led = [o for o in odom[before:] if o % 100_000_000 == 10_000_000]
        assert len(led) >= 10, (len(odom) - before, led[:3])
        for _ in range(15):
            send(k, ("front", "rear"))
            k += 1
        assert proc.poll() is None, f"node died (rc {proc.returncode}); log:\n{log_path.read_text()[-3000:]}"
        assert odom[-1] >= 1_000_000_000_000 + (k - 5) * 100_000_000, (odom[-3:], k)
        assert all(b > a for a, b in itertools.pairwise(odom)), "odometry stamps went back"
    finally:
        proc.send_signal(2)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
        node.destroy_node()
    text = log_path.read_text()
    assert "/rear/depth (rear) joins the camera /front/depth, 0.60 m from it and turned 180 deg" in text, text[-3000:]
    assert "is silent: sensors.camera.extra_cameras go on without it" in text, text[-3000:]
    assert "is back: it leads again" in text, text[-3000:]
