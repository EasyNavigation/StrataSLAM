"""What `/diagnostics` and the log say of each sensor on its own (ADR-0212): every extra LiDAR, a frozen IMU with a
backup, a wheel odometry read from TF, a sensor on another clock, and the SLAM itself once no scan comes.

A robot stands in a room; the sensors are published as a driver would and stop, freeze or change clock."""

import math
import os
import re
import struct
import subprocess
import time
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import FluidPressure, Imu, PointCloud2, PointField
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster

PROFILE = """\
strataslam: {{version: 1}}
robot: {{platform: ground, base_frame: base_link}}
sensors:
  lidar: {{enabled: true, topic: /points, type: 3d, min_range: 0.2, max_range: 50.0, deskew: false{lidar}}}
{sensors}
multifloor: {{mode: single}}
fusion: {{colorize_cloud: false}}
output: {{map_dir: {map_dir}, autosave_period_s: 0}}
runtime: {{threads: 1}}
"""
OK, WARN, ERROR = 0, 1, 2
T0 = 1_000_000_000_000  # ns
MS = 1_000_000
RNG = np.random.default_rng(7)


def room() -> bytes:
    pts = [(-4.0 + 8.0 * i / 39, -3.0 + 6.0 * j / 29, -0.5) for i in range(40) for j in range(30)]
    for k in range(15):
        z = -0.5 + 3.0 * k / 14
        pts += [(-4.0 + 8.0 * i / 39, y, z) for i in range(40) for y in (-3.0, 3.0)]
        pts += [(x, -3.0 + 6.0 * j / 29, z) for j in range(30) for x in (-4.0, 4.0)]
        pts += [(1.5 + 0.2 * math.cos(a), 1.0 + 0.2 * math.sin(a), z) for a in np.arange(12) * math.pi / 6]
    return b"".join(struct.pack("<fff", *p) for p in pts)


ROOM = room()


def at(ns: int) -> Time:
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


def cloud(ns: int, frame: str = "base_link") -> PointCloud2:
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = frame, at(ns)
    m.height, m.width = 1, len(ROOM) // 12
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
    m.point_step, m.row_step, m.is_dense, m.data = 12, len(ROOM), True, ROOM
    return m


def imu(ns: int, frame: str = "base_link") -> Imu:
    m = Imu()
    m.header.frame_id, m.header.stamp = frame, at(ns)
    a, w = RNG.normal(0, 0.02, 3), RNG.normal(0, 1e-3, 3)
    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = a[0], a[1], 9.81 + a[2]
    m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = w[0], w[1], w[2]
    m.orientation_covariance[0] = -1.0
    return m


def transform(ns: int, parent: str, child: str, x: float = 0.0) -> TransformStamped:
    t = TransformStamped()
    t.header.frame_id, t.header.stamp, t.child_frame_id = parent, at(ns), child
    t.transform.translation.x, t.transform.rotation.w = x, 1.0
    return t


class Rig:
    """The node with a profile, and what it says each second."""

    def __init__(self, tmp_path: Path, lidar: str = "", sensors: str = "") -> None:
        profile = tmp_path / "profile.yaml"
        profile.write_text(PROFILE.format(lidar=lidar, sensors=sensors, map_dir=tmp_path / "map"))
        self.log_path = tmp_path / "node.log"
        exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
        with open(self.log_path, "w") as log:
            self.proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}"], stdout=log,
                                         stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
        self.node = Node("strataslam_second_sensors_probe")
        self.now = 0.0
        self.said: dict[str, list[tuple[float, int, str, dict[str, str]]]] = {}
        self.odom: list[float] = []
        self.node.create_subscription(DiagnosticArray, "/diagnostics", self.on_diagnostics, 100)
        self.node.create_subscription(
            Odometry, "/strataslam/odometry",
            lambda m: self.odom.append(m.header.stamp.sec - 1000 + 1e-9 * m.header.stamp.nanosec), 100)
        self.static = StaticTransformBroadcaster(self.node)

    def on_diagnostics(self, m: DiagnosticArray) -> None:
        for s in m.status:
            level = s.level[0] if isinstance(s.level, bytes) else s.level
            self.said.setdefault(s.name.split(": ", 1)[1], []).append(
                (self.now, level, s.message, {v.key: v.value for v in s.values}))

    def publisher(self, kind: type, topic: str, reliable: bool = False):  # type: ignore[no-untyped-def]
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
        return self.node.create_publisher(kind, topic, qos)

    def run(self, seconds: float, step: Callable[[int], None], *pubs) -> None:  # type: ignore[no-untyped-def]
        """`step(k)` at 100 Hz once the node listens to every one of `pubs`."""
        end = time.monotonic() + 30.0
        while not all(p.get_subscription_count() for p in pubs) and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        assert all(p.get_subscription_count() for p in pubs), self.log_path.read_text()[-3000:]
        start = time.monotonic()
        for k in range(round(100 * seconds)):
            self.now = 0.01 * k
            step(k)
            while time.monotonic() < start + 0.01 * (k + 1):
                rclpy.spin_once(self.node, timeout_sec=0.001)
        assert self.proc.poll() is None, self.log_path.read_text()[-3000:]

    def between(self, name: str, t0: float, t1: float) -> list[tuple[float, int, str, dict[str, str]]]:
        got = [s for s in self.said.get(name, []) if t0 <= s[0] < t1]
        assert got, (name, t0, t1, sorted(self.said), self.log_path.read_text()[-3000:])
        return got

    def stop(self) -> str:
        self.proc.send_signal(2)
        try:
            self.proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.node.destroy_node()
        return self.log_path.read_text()


@pytest.fixture()
def rig(monkeypatch, tmp_path: Path):  # type: ignore[no-untyped-def]
    monkeypatch.setenv("ROS_DOMAIN_ID", str(10 + (os.getpid() + 47) % 80))
    rclpy.init()
    made: list[Rig] = []

    def make(**kw: str) -> Rig:
        made.append(Rig(tmp_path, **kw))
        return made[-1]

    yield make
    for r in made:
        if r.proc.poll() is None:
            r.proc.kill()
    rclpy.shutdown()


def test_each_extra_lidar_has_its_own_status(rig) -> None:  # type: ignore[no-untyped-def]
    """Two extras 10 ms apart, as reliable as a driver publishes them: each is subscribed once and counted on its own.
    In one status, the live one hid the one that stopped and the steps between the two counted as sweeps lost."""
    r = rig(lidar=", extra_topics: [/points_b, /points_c]")
    r.static.sendTransform([transform(0, "base_link", "lidar_b", 0.3), transform(0, "base_link", "lidar_c", -0.3)])
    a = r.publisher(PointCloud2, "/points", reliable=True)
    b = r.publisher(PointCloud2, "/points_b", reliable=True)
    c = r.publisher(PointCloud2, "/points_c", reliable=True)
    subscriptions: list[tuple[int, int]] = []

    def step(k: int) -> None:
        ns = T0 + 10 * MS * k
        if k % 10 == 0:
            a.publish(cloud(ns))
        if k % 10 == 1:
            b.publish(cloud(ns, "lidar_b"))
        if k % 10 == 2 and k < 400:
            c.publish(cloud(ns, "lidar_c"))
        if k == 300:
            subscriptions.append((b.get_subscription_count(), c.get_subscription_count()))

    r.run(9.0, step, a, b, c)
    text = r.stop()
    assert subscriptions == [(1, 1)]
    # The live one: OK to the end, nothing lost.
    live = r.between("extra lidar /points_b", 2.0, 9.0)
    assert all(s[1] == OK for s in live), live
    assert live[-1][3]["missed before the node (gaps in the stamps)"] == "0", live[-1]
    stopped = r.between("extra lidar /points_c", 7.0, 9.0)
    assert all(s[1] == ERROR and "silent" in s[2] for s in stopped), stopped
    assert "extra lidar /points_c: silent for" in text and "extra lidar /points_b: silent" not in text, text[-3000:]


def test_an_extra_lidar_on_another_clock_is_said(rig) -> None:  # type: ignore[no-untyped-def]
    """Its points join no scan: it was OK in the diagnostics, for its messages came."""
    r = rig(lidar=", extra_topics: [/points_b]")
    r.static.sendTransform([transform(0, "base_link", "lidar_b", 0.3)])
    a, b = r.publisher(PointCloud2, "/points"), r.publisher(PointCloud2, "/points_b")

    def step(k: int) -> None:
        if k % 10 == 0:
            a.publish(cloud(T0 + 10 * MS * k))
            b.publish(cloud(T0 + 10 * MS * k + 5000 * MS, "lidar_b"))

    r.run(6.0, step, a, b)
    text = r.stop()
    late = r.between("extra lidar /points_b", 4.0, 6.0)
    # 5 s but for half a period: how much is told between the two sweeps that came around it, whichever came first.
    said = [re.search(r"its stamps are ([\d.]+) s ahead of those of /points", s[2]) for s in late]
    assert late and all(s[1] == WARN and m and abs(float(m[1]) - 5.0) < 0.11 for s, m in zip(late, said)), late
    assert text.count("extra lidar /points_b: not used: its stamps are ") == 1, text[-3000:]
    assert max(r.odom) > 5.0, r.odom[-3:]  # and the primary's scans go on


def test_a_frozen_imu_with_a_backup_is_said(rig) -> None:  # type: ignore[no-untyped-def]
    """Its samples come, always the same: with the backup in its place no one refused them, and the status was OK."""
    r = rig(sensors="  imu: {enabled: true, topic: /imu, backup_topic: /imu_b, floor_changes: false}")
    r.static.sendTransform([transform(0, "base_link", "imu_b", 0.2)])
    a, i, b = r.publisher(PointCloud2, "/points"), r.publisher(Imu, "/imu"), r.publisher(Imu, "/imu_b")
    frozen = imu(0)

    def step(k: int) -> None:
        ns = T0 + 10 * MS * k
        frozen.header.stamp = at(ns)
        i.publish(imu(ns) if k < 600 else frozen)  # past the samples that tell a noise-free source
        b.publish(imu(ns, "imu_b"))
        if k % 10 == 0:
            a.publish(cloud(ns))

    r.run(11.0, step, a, i, b)
    text = r.stop()
    assert all(s[1] == OK for s in r.between("imu", 2.0, 5.9)), r.between("imu", 2.0, 5.9)
    after = r.between("imu", 8.5, 11.0)
    assert all(s[1] == WARN and "the samples of /imu_b are taken instead" in s[2] for s in after), after
    assert all(s[1] == OK for s in r.between("imu backup", 2.0, 11.0)), r.between("imu backup", 2.0, 11.0)
    assert "the IMU /imu is frozen: its samples come from /imu_b" in text, text[-3000:]


def test_odometry_from_tf_that_stops_is_said(rig) -> None:  # type: ignore[no-untyped-def]
    """/tf goes on with the robot's other transforms: they counted as the odometry's messages, and it was never silent.
    Then the LiDAR stops too: the SLAM's own status says so, and a barometer that speaks every 3 s is no silent one."""
    r = rig(sensors="  external_odometry: {enabled: true, frame: odom, prior: true}\n"
                    "  barometer: {enabled: true, topic: /pressure}")
    a = r.publisher(PointCloud2, "/points")
    p = r.publisher(FluidPressure, "/pressure")
    tf = r.publisher(TFMessage, "/tf", reliable=True)

    def step(k: int) -> None:
        ns = T0 + 10 * MS * k
        if k % 2 == 0:
            tf.publish(TFMessage(transforms=[transform(ns, "base_link", "wheel")]))
            if k < 500:
                tf.publish(TFMessage(transforms=[transform(ns, "odom", "base_link")]))
        if k % 10 == 0 and k < 1000:
            a.publish(cloud(ns))
        if k % 300 == 0:
            m = FluidPressure(fluid_pressure=95000.0)
            m.header.frame_id, m.header.stamp = "base_link", at(ns)
            p.publish(m)

    r.run(15.0, step, a, p, tf)
    text = r.stop()
    wheels = "external odometry (tf)"
    assert all(s[1] == OK for s in r.between(wheels, 2.0, 5.0)), r.between(wheels, 2.0, 5.0)
    assert all(s[1] == ERROR and "silent" in s[2] for s in r.between(wheels, 8.5, 15.0)), r.between(wheels, 8.5, 15.0)
    assert "external odometry (tf): silent for" in text, text[-3000:]
    idle = r.between("slam", 13.5, 15.0)
    assert all(s[1] != OK and "no scan or image tracked for" in s[2] for s in idle), idle
    assert all("no scan" not in s[2] for s in r.between("slam", 2.0, 9.9)), r.between("slam", 2.0, 9.9)
    slow = r.between("barometer", 7.0, 15.0)  # its period known, whether or not the first message arrived
    assert all(s[1] == OK for s in slow), slow
