"""The camera takes colour images in rgb8, bgr8, rgba8 and bgra8 (a ZED publishes bgra8), with padded rows.

Each image is two flat colours, left and right; the live camera view (strataslam/camera_view, rgb8) must show the
same two colours whatever the encoding. Until 2026-11-16 the node took mono8, rgb8 and bgr8 only and read the rows
packed: a ZED's frames were dropped with "unsupported color encoding". The view's depth is in millimetres (16UC1):
with 32-bit metres the view took 537 KB, more than a Fast DDS shared-memory segment, and as a best-effort message
split over UDP it was lost whole now and then (this test failed 4 runs in 10).

The same view goes out as a plain image for any viewer (strataslam/camera/keypoints_image, rgb8): the same colours,
and a mono8 camera's greys.
"""

import os
import struct
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage

from strataslam_msgs.msg import CameraView

PROFILE = """\
strataslam:
  version: 1
robot:
  platform: handheld
  base_frame: base_link
sensors:
  camera:
    enabled: true
    rgb_topic: /rgb
    depth_topic: /depth
    info_topic: /info
    depth_min: 0.3
    depth_max: 6.0
multifloor:
  mode: single
fusion:
  colorize_cloud: true
output:
  map_dir: {map_dir}
runtime:
  threads: 1
"""

W, H, PAD = 320, 240, 8  # PAD bytes at the end of every row
LEFT, RIGHT = (200, 30, 10), (10, 60, 220)  # r, g, b
GREY_LEFT, GREY_RIGHT = 60, 200  # a mono8 image's two sides
ORDER = {"rgb8": "rgb", "bgr8": "bgr", "rgba8": "rgba", "bgra8": "bgra"}


def color_image(stamp, encoding: str, W: int = W, H: int = H) -> Image:  # type: ignore[no-untyped-def]
    if encoding == "mono8":
        row = bytes([GREY_LEFT]) * (W // 2) + bytes([GREY_RIGHT]) * (W // 2) + b"\x00" * PAD
        m = Image(height=H, width=W, encoding=encoding, step=W + PAD, data=row * H)
        m.header.stamp, m.header.frame_id = stamp, "camera"
        return m
    order = ORDER[encoding]
    px = {
        side: bytes({"r": c[0], "g": c[1], "b": c[2], "a": 255}[k] for k in order)
        for side, c in (("l", LEFT), ("r", RIGHT))
    }
    row = px["l"] * (W // 2) + px["r"] * (W // 2) + b"\x00" * PAD
    m = Image(height=H, width=W, encoding=encoding, step=W * len(order) + PAD, data=row * H)
    m.header.stamp, m.header.frame_id = stamp, "camera"
    return m


def depth_image(stamp, W: int = W, H: int = H) -> Image:  # type: ignore[no-untyped-def]
    m = Image(
        height=H, width=W, encoding="32FC1", step=W * 4, data=struct.pack("<f", 2.0) * (W * H)
    )
    m.header.stamp, m.header.frame_id = stamp, "camera"
    return m


def info(stamp, W: int = W, H: int = H, d: list[float] | None = None) -> CameraInfo:  # type: ignore[no-untyped-def]
    m = CameraInfo(height=H, width=W)
    if d is not None:
        m.distortion_model, m.d = "plumb_bob", d
    m.k = [250.0, 0.0, W / 2, 0.0, 250.0, H / 2, 0.0, 0.0, 1.0]
    m.header.stamp, m.header.frame_id = stamp, "camera"
    return m


def pixel(img: Image, row: int, col: int) -> tuple[int, ...]:
    i = row * img.step + col * 3
    return tuple(img.data[i : i + 3])


@pytest.fixture()
def ros_domain(monkeypatch):  # type: ignore[no-untyped-def]
    """A ROS domain of its own, so a parallel test or a running robot cannot talk to this node."""
    monkeypatch.setenv("ROS_DOMAIN_ID", str(10 + os.getpid() % 80))
    rclpy.init()
    yield
    rclpy.shutdown()


def test_every_colour_encoding_shows_its_colours_in_the_camera_view(
    ros_domain, tmp_path: Path
) -> None:  # type: ignore[no-untyped-def]
    profile = tmp_path / "profile.yaml"
    profile.write_text(PROFILE.format(map_dir=tmp_path / "map"))
    log_path = tmp_path / "node.log"
    with open(log_path, "w") as log:
        exe = (
            Path(get_package_prefix("strataslam_ros"))
            / "lib"
            / "strataslam_ros"
            / "strataslam_node_exe"
        )
        proc = subprocess.Popen(
            [str(exe), "--ros-args", "-p", f"profile:={profile}"],
            stdout=log,
            stderr=subprocess.STDOUT,
            env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"),
        )
    node = Node("strataslam_color_probe")
    views: list[CameraView] = []
    node.create_subscription(
        CameraView, "/strataslam/camera_view", views.append, qos_profile_sensor_data
    )
    plain: list[Image] = []
    node.create_subscription(Image, "/strataslam/camera/keypoints_image", plain.append, 1)
    static = node.create_publisher(
        TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    )
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = "base_link", "camera"
    tf.header.stamp = node.get_clock().now().to_msg()
    (
        tf.transform.rotation.x,
        tf.transform.rotation.y,
        tf.transform.rotation.z,
        tf.transform.rotation.w,
    ) = -0.5, 0.5, -0.5, 0.5
    static.publish(TFMessage(transforms=[tf]))
    pubs = {
        t: node.create_publisher(m, t, qos_profile_sensor_data)
        for t, m in (("/rgb", Image), ("/depth", Image), ("/info", CameraInfo))
    }
    t = [1000.0]

    def send(encoding: str) -> CameraView | None:
        """One frame in `encoding`; the view the node publishes for it (it publishes one every 200 ms at most)."""
        views.clear()
        plain.clear()
        end = time.monotonic() + 10.0
        while time.monotonic() < end:
            t[0] += 0.1
            s = node.get_clock().now().to_msg()
            s.sec, s.nanosec = int(t[0]), round((t[0] % 1) * 1e9) % 1_000_000_000
            pubs["/depth"].publish(depth_image(s))
            pubs["/info"].publish(info(s))
            pubs["/rgb"].publish(color_image(s, encoding))
            stop = time.monotonic() + 0.3
            while time.monotonic() < stop:
                rclpy.spin_once(node, timeout_sec=0.02)
            if views and views[-1].image.data and plain:
                return views[-1]
        return None

    try:
        end = time.monotonic() + 30.0
        while pubs["/rgb"].get_subscription_count() == 0 and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert pubs["/rgb"].get_subscription_count() > 0, "the node never subscribed to /rgb"
        for encoding in ORDER:
            v = send(encoding)
            assert v is not None, (
                f"{encoding}: no camera view with an image; log:\n{log_path.read_text()[-3000:]}"
            )
            img = v.image
            assert img.encoding == "rgb8"
            assert pixel(img, img.height // 2, 5) == LEFT, encoding
            assert pixel(img, img.height // 2, img.width - 5) == RIGHT, encoding
            d = v.depth
            assert d.encoding == "16UC1" and len(d.data) == d.step * d.height < 200_000
            mid = (d.height // 2) * d.step + (d.width // 2) * 2
            assert struct.unpack_from("<H", bytes(d.data), mid)[0] == 2000  # 2.0 m
            # The plain image: the same colours (a flat image has no keypoint to paint on it).
            k = plain[-1]
            assert k.encoding == "rgb8" and (k.width, k.height, k.step) == (img.width, img.height, img.width * 3)
            assert pixel(k, k.height // 2, 5) == LEFT, encoding
            assert pixel(k, k.height // 2, k.width - 5) == RIGHT, encoding
        v = send("mono8")
        assert v is not None and v.image.encoding == "mono8"
        k = plain[-1]
        assert k.encoding == "rgb8" and len(k.data) == k.width * k.height * 3
        assert pixel(k, k.height // 2, 5) == (GREY_LEFT,) * 3
        assert pixel(k, k.height // 2, k.width - 5) == (GREY_RIGHT,) * 3
        assert "unsupported color" not in log_path.read_text()
    finally:
        proc.send_signal(2)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
        node.destroy_node()


@pytest.mark.parametrize("case", ["distortion", "colour_larger", "depth_not_info", "apart"])
def test_a_camera_whose_images_do_not_fit_together_is_said(ros_domain, tmp_path: Path, case: str) -> None:  # type: ignore[no-untyped-def]
    # Audit FUS-11: a camera_info with distortion was taken as rectified without a word; a colour image larger than the
    # depth read each keypoint's depth at another pixel; a depth of another size than its camera_info was dropped
    # silently. Live, a colour image and a depth image far apart were paired as one frame (ADR-0138).
    profile = tmp_path / "profile.yaml"
    profile.write_text(PROFILE.format(map_dir=tmp_path / "map"))
    log_path = tmp_path / "node.log"
    with open(log_path, "w") as log:
        exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
        proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}"], stdout=log,
                                stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
    node = Node("strataslam_camera_fit_probe")
    static = node.create_publisher(TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = "base_link", "camera"
    tf.header.stamp = node.get_clock().now().to_msg()
    tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = -0.5, 0.5, -0.5, 0.5
    static.publish(TFMessage(transforms=[tf]))
    pubs = {topic: node.create_publisher(m, topic, qos_profile_sensor_data)
            for topic, m in (("/rgb", Image), ("/depth", Image), ("/info", CameraInfo))}
    expected = {
        "distortion": "camera_info on /info has distortion (plumb_bob: -0.1, 0.02, 0, 0, 0)",
        "colour_larger": f"colour image {2 * W}x{2 * H} and depth {W}x{H}: frames dropped",
        "depth_not_info": f"depth {W}x{H} and camera_info {2 * W}x{2 * H}: frames dropped",
        "apart": "ms apart (more than 25): frames dropped",
    }[case]
    try:
        end = time.monotonic() + 30.0
        # Every topic: a camera_info published before its subscription matched is lost (best effort).
        while any(p.get_subscription_count() == 0 for p in pubs.values()) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        for topic, p in pubs.items():
            assert p.get_subscription_count() > 0, f"the node never subscribed to {topic}"
        # Frames until the node says it (20 s at most). A fixed 15 were all lost about 1 run in 7 under load: the
        # publisher can see the node's subscription before the node has matched the publisher, and a best-effort
        # frame sent meanwhile is lost.
        end = time.monotonic() + 20.0
        k = 0
        while time.monotonic() < end and expected not in log_path.read_text():
            s = node.get_clock().now().to_msg()
            s.sec, s.nanosec = 1000 + k // 10, (k % 10) * 100_000_000
            if case == "distortion":
                frame = (color_image(s, "rgb8"), depth_image(s), info(s, d=[-0.1, 0.02, 0.0, 0.0, 0.0]))
            elif case == "colour_larger":
                frame = (color_image(s, "rgb8", 2 * W, 2 * H), depth_image(s), info(s))
            elif case == "depth_not_info":
                frame = (color_image(s, "rgb8"), depth_image(s), info(s, 2 * W, 2 * H))
            else:  # the colour image 60 ms after the depth: the synchronizer pairs it 40 or 60 ms apart
                late = node.get_clock().now().to_msg()
                late.sec, late.nanosec = s.sec, s.nanosec + 60_000_000
                frame = (color_image(late, "rgb8"), depth_image(s), info(s))
            pubs["/depth"].publish(frame[1])
            pubs["/info"].publish(frame[2])
            pubs["/rgb"].publish(frame[0])
            stop = time.monotonic() + 0.2
            while time.monotonic() < stop:
                rclpy.spin_once(node, timeout_sec=0.02)
            k += 1
    finally:
        proc.send_signal(2)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
        node.destroy_node()
    text = log_path.read_text()
    assert expected in text, text[-3000:]

