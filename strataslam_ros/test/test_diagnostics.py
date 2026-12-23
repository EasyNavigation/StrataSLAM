"""`/diagnostics` and the odometry's covariance say what an operator, or a filter, has to know (ADR-0197).

A robot drives out of a room into a corridor longer than its LiDAR's range. In the room all is OK; along the corridor,
whose axis the scans do not observe, the SLAM's status is no longer OK and the odometry's sigma along it grows. Its IMU
freezes (its samples refused: a warning) and then stops (an error), and its barometer never speaks (an error).
"""

import os
import signal
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure, Imu, PointCloud2, PointField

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
    max_range: 15.0
    deskew: false
  imu:
    enabled: true
    topic: /imu
    floor_changes: false
  barometer:
    enabled: true
    topic: /pressure
multifloor:
  mode: single
fusion:
  colorize_cloud: false
output:
  map_dir: {map_dir}
runtime:
  threads: 1
"""

RNG = np.random.default_rng(5)
SPEED = 1.5  # m/s
START, BACK_WALL, DOOR = -5.0, -8.0, 7.0  # m: the room, 8 m wide, from its back wall to the corridor's mouth


def scan(x: float) -> bytes:
    """What a LiDAR of 16 rings sees at `x` in the room or in the corridor, 2 m wide and without end, 2.5 m high."""
    el, az = np.meshgrid(np.radians(np.linspace(-15, 15, 16)), np.radians(np.arange(0.3, 360, 0.6)), indexing="ij")
    d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1).reshape(-1, 3)
    d[np.abs(d) < 1e-9] = 1e-9
    side = np.where(d[:, 1] > 0, 1.0, -1.0)
    room, corridor = 4.0 * side / d[:, 1], side / d[:, 1]
    mouth = (DOOR - x) / d[:, 0]
    t = np.stack([np.where(x + room * d[:, 0] <= DOOR, room, np.inf),
                  np.where(x + corridor * d[:, 0] >= DOOR, corridor, np.inf),
                  np.where((x < DOOR) & (mouth > 0) & (np.abs(mouth * d[:, 1]) > 1.0), mouth, np.inf),
                  np.where(d[:, 2] > 0, 1.5, -1.0) / d[:, 2],
                  np.where(d[:, 0] < 0, (BACK_WALL - x) / d[:, 0], np.inf)], -1)
    r = t.min(axis=1)
    keep = r < 15.0
    return ((r[keep] + RNG.normal(0, 0.01, keep.sum()))[:, None] * d[keep]).astype("<f4").tobytes()


def cloud(stamp, data: bytes) -> PointCloud2:  # type: ignore[no-untyped-def]
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = "base_link", stamp
    m.height, m.width = 1, len(data) // 12
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
    m.point_step, m.row_step, m.is_dense, m.data = 12, len(data), True, data
    return m


@pytest.fixture()
def ros_domain(monkeypatch):  # type: ignore[no-untyped-def]
    monkeypatch.setenv("ROS_DOMAIN_ID", str(10 + (os.getpid() + 31) % 80))
    rclpy.init()
    yield
    rclpy.shutdown()


def test_the_diagnostics_say_what_fails_and_the_covariance_grows(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    profile = tmp_path / "profile.yaml"
    profile.write_text(PROFILE.format(map_dir=tmp_path / "map"))
    log_path = tmp_path / "node.log"
    with open(log_path, "w") as log:
        exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
        proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}"],
                                stdout=log, stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
    node = Node("strataslam_diagnostics_probe")
    now = [0.0]  # s of the drive
    status: dict[str, list[tuple[float, int, str, dict[str, str]]]] = {}
    odom: list[tuple[float, np.ndarray, np.ndarray, float]] = []

    def on_diagnostics(m: DiagnosticArray) -> None:
        for s in m.status:
            level = s.level[0] if isinstance(s.level, bytes) else s.level
            status.setdefault(s.name.split(": ")[1], []).append((now[0], level, s.message, {v.key: v.value for v in s.values}))

    def on_odom(m: Odometry) -> None:
        t = m.header.stamp.sec - 1000 + 1e-9 * m.header.stamp.nanosec
        odom.append((t, np.array(m.pose.covariance).reshape(6, 6), np.array(m.twist.covariance).reshape(6, 6),
                     m.twist.twist.linear.x))

    node.create_subscription(DiagnosticArray, "/diagnostics", on_diagnostics, 100)
    node.create_subscription(Odometry, "/strataslam/odometry", on_odom, 100)
    points = node.create_publisher(PointCloud2, "/points", qos_profile_sensor_data)
    imus = node.create_publisher(Imu, "/imu", qos_profile_sensor_data)
    node.create_publisher(FluidPressure, "/pressure", qos_profile_sensor_data)  # there, and silent
    try:
        end = time.monotonic() + 30.0
        while (points.get_subscription_count() == 0 or imus.get_subscription_count() == 0) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert imus.get_subscription_count() > 0, "the node never subscribed to /imu"
        m = Imu()
        start = time.monotonic()
        for k in range(1400):  # 14 s at 100 Hz
            now[0] = 0.01 * k
            ns = 1_000_000_000_000 + k * 10_000_000
            stamp = node.get_clock().now().to_msg()
            stamp.sec, stamp.nanosec = ns // 10**9, ns % 10**9
            if k < 500:  # then the same sample again and again: a frozen driver
                a, w = RNG.normal(0, 0.02, 3), RNG.normal(0, 1e-3, 3)
                m = Imu()
                m.header.frame_id = "base_link"
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = a[0], a[1], 9.81 + a[2]
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = w[0], w[1], w[2]
                m.orientation_covariance[0] = -1.0
            if k < 700:  # then none
                m.header.stamp = stamp
                imus.publish(m)
            if k % 10 == 0:
                points.publish(cloud(stamp, scan(START + SPEED * now[0])))
            while time.monotonic() < start + 0.01 * (k + 1):
                rclpy.spin_once(node, timeout_sec=0.001)
        assert proc.poll() is None, f"node died (rc {proc.returncode}); log:\n{log_path.read_text()[-3000:]}"
    finally:
        proc.send_signal(2)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
        node.destroy_node()
    text = log_path.read_text()
    ok, warn, error = (v[0] if isinstance(v, bytes) else v
                       for v in (DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR))

    def between(name: str, t0: float, t1: float) -> list[tuple[float, int, str, dict[str, str]]]:
        got = [s for s in status.get(name, []) if t0 <= s[0] < t1]
        assert got, (name, t0, t1, sorted(status), text[-3000:])
        return got

    # OK in the room; along the corridor not, and the sigma along it grows.
    assert all(s[1] == ok for s in between("slam", 2.0, 5.0)), between("slam", 2.0, 5.0)
    late = between("slam", 10.5, 14.0)
    assert any(s[1] in (warn, error) and "tracking" in s[2] for s in late), late
    assert odom, text[-3000:]
    for t, p, v, _ in odom:
        for c in (p, v):
            assert np.allclose(c, c.T) and np.linalg.eigvalsh(c).min() > 0, (t, c)
    sigma = {t: float(np.sqrt(p[0, 0])) for t, p, _, _ in odom}
    before = max(s for t, s in sigma.items() if 4.0 <= t <= 5.0)
    after = max(s for t, s in sigma.items() if t >= 11.0)
    assert after > 2.0 * before, (before, after)
    speeds = [v for t, _, _, v in odom if 2.0 <= t <= 5.0]
    assert abs(float(np.median(speeds)) - SPEED) < 0.1, speeds
    # The IMU: well, frozen (its samples refused, with the reason), silent.
    assert all(s[1] == ok for s in between("imu", 1.5, 4.9)), between("imu", 1.5, 4.9)
    frozen = [s for s in between("imu", 5.5, 7.5) if s[1] == warn and "refused" in s[2]]
    assert frozen and int(frozen[-1][3]["refused: frozen"]) > 0, [s[1:] for s in between("imu", 5.5, 7.5)]
    stopped = between("imu", 10.5, 14.0)
    assert all(s[1] == error and "silent" in s[2] for s in stopped), stopped
    assert "imu: silent for" in text, text[-3000:]
    # The barometer never spoke.
    baro = between("barometer", 3.0, 14.0)
    assert all(s[1] == error and "nothing received on /pressure" in s[2] for s in baro), baro


def test_a_scan_waits_for_the_imu_to_cover_it(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    """A scan is processed once the IMU has reached its stamp (ADR-0198), and not held for ever when the IMU stops."""
    profile = tmp_path / "profile.yaml"
    profile.write_text(PROFILE.format(map_dir=tmp_path / "map"))
    log_path = tmp_path / "node.log"
    with open(log_path, "w") as log:
        exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
        proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}"],
                                stdout=log, stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
    node = Node("strataslam_imu_wait_probe")
    seen: set[int] = set()
    node.create_subscription(Odometry, "/strataslam/odometry",
                             lambda m: seen.add(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec), 100)
    points = node.create_publisher(PointCloud2, "/points", qos_profile_sensor_data)
    imus = node.create_publisher(Imu, "/imu", qos_profile_sensor_data)

    def stamp(ns: int):  # type: ignore[no-untyped-def]
        s = node.get_clock().now().to_msg()
        s.sec, s.nanosec = ns // 10**9, ns % 10**9
        return s

    def send_imu(ns: int) -> None:
        m = Imu()
        m.header.frame_id, m.header.stamp = "base_link", stamp(ns)
        a = RNG.normal(0, 0.02, 3)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = a[0], a[1], 9.81 + a[2]
        m.orientation_covariance[0] = -1.0
        imus.publish(m)

    def spin(seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    ms = 1_000_000
    try:
        end = time.monotonic() + 30.0
        while (points.get_subscription_count() == 0 or imus.get_subscription_count() == 0) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        t = 1_000_000 * ms
        for k in range(200):  # 2 s, each scan between two samples
            send_imu(t + k * 10 * ms)
            if k % 10 == 5:
                points.publish(cloud(stamp(t + k * 10 * ms), scan(START)))
            spin(0.01)
        spin(0.5)
        assert seen, log_path.read_text()[-3000:]
        late = t + 2050 * ms
        for k in range(200, 204):
            send_imu(t + k * 10 * ms)
        points.publish(cloud(stamp(late), scan(START)))
        spin(0.4)
        assert late not in seen, "processed before the IMU reached it"
        send_imu(late)
        spin(0.4)
        assert late in seen, "not processed once the IMU reached it"
        after = [late + k * 100 * ms for k in range(1, 9)]  # and no more IMU
        for s in after:
            points.publish(cloud(stamp(s), scan(START)))
            spin(0.1)
        spin(0.3)
        assert after[0] in seen and after[2] in seen, sorted(seen)[-5:]
        assert proc.poll() is None, log_path.read_text()[-3000:]
    finally:
        proc.send_signal(2)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
        node.destroy_node()


def test_an_overloaded_node_keeps_its_pose_on_time_and_says_so(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    """Scans at 50 Hz to a node that has the CPU a twentieth of the time, then all of it (re-audit PERF-01, ADR-0199).
    Before, a hundred scans waited: every pose came seconds late for as long as it lasted, and only the log said so."""
    profile = tmp_path / "profile.yaml"
    profile.write_text(PROFILE.format(map_dir=tmp_path / "map").replace("barometer:\n    enabled: true",
                                                                        "barometer:\n    enabled: false"))
    log_path = tmp_path / "node.log"
    with open(log_path, "w") as log:
        exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
        proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}"],
                                stdout=log, stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
    node = Node("strataslam_overload_probe")
    sent: dict[int, float] = {}
    late: list[tuple[float, float]] = []  # when it was sent, how late its pose came
    slam: list[tuple[float, str, dict[str, str]]] = []

    def on_odom(m: Odometry) -> None:
        t = sent.get(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)
        if t is not None:
            late.append((t, time.monotonic() - t))

    def on_diagnostics(m: DiagnosticArray) -> None:
        slam.extend((time.monotonic(), s.message, {v.key: v.value for v in s.values})
                    for s in m.status if s.name.endswith(": slam"))

    node.create_subscription(Odometry, "/strataslam/odometry", on_odom, 100)
    node.create_subscription(DiagnosticArray, "/diagnostics", on_diagnostics, 100)
    points = node.create_publisher(PointCloud2, "/points", qos_profile_sensor_data)
    imus = node.create_publisher(Imu, "/imu", qos_profile_sensor_data)
    slow = threading.Event()
    over = threading.Event()

    def throttle() -> None:
        while not over.is_set():
            if slow.is_set():
                proc.send_signal(signal.SIGSTOP)
                time.sleep(0.095)
                proc.send_signal(signal.SIGCONT)
            time.sleep(0.005)

    throttler = threading.Thread(target=throttle, daemon=True)
    scans = [scan(START) for _ in range(8)]
    try:
        end = time.monotonic() + 30.0
        while (points.get_subscription_count() == 0 or imus.get_subscription_count() == 0) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        throttler.start()
        start = time.monotonic()
        for k in range(2800):  # 28 s at 100 Hz: 3 s well, 10 s slow, 15 s well
            (slow.set if 300 <= k < 1300 else slow.clear)()
            ns = 1_000_000_000_000 + k * 10_000_000
            stamp = node.get_clock().now().to_msg()
            stamp.sec, stamp.nanosec = ns // 10**9, ns % 10**9
            a = RNG.normal(0, 0.02, 3)
            m = Imu()
            m.header.frame_id, m.header.stamp = "base_link", stamp
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = a[0], a[1], 9.81 + a[2]
            m.angular_velocity.x = float(RNG.normal(0, 1e-3))
            m.orientation_covariance[0] = -1.0
            imus.publish(m)
            if k % 2 == 0:
                sent[ns] = time.monotonic()
                points.publish(cloud(stamp, scans[k // 2 % len(scans)]))
            while time.monotonic() < start + 0.01 * (k + 1):
                rclpy.spin_once(node, timeout_sec=0.001)
        assert proc.poll() is None, f"node died (rc {proc.returncode}); log:\n{log_path.read_text()[-3000:]}"
    finally:
        over.set()
        if throttler.is_alive():
            throttler.join()
        proc.send_signal(signal.SIGCONT)
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            proc.kill()
        node.destroy_node()
    text = log_path.read_text()
    during = [d for t, d in late if start + 5.0 <= t < start + 12.5]
    assert len(during) > 10, (len(during), len(late), text[-3000:])
    # Not their maximum: a shared CI runner that stops for a second or two holds a pose for as long. Kept in a queue, as
    # they were, half of them came seconds late.
    assert float(np.median(during)) < 0.6 and float(np.percentile(during, 95)) < 1.5, sorted(during)
    said = [s for s in slam if start + 5.0 <= s[0] < start + 13.0]
    assert said and all("overloaded" in s[1] and s[2]["overloaded"] == "yes" for s in said), said
    assert float(said[-1][2]["pose delay since the frame came (ms: mean, max in the last second)"].split(",")[0]) > 0.0
    assert slam[-1][2]["overloaded"] == "no" and "overloaded" not in slam[-1][1], slam[-1]
    after = [d for t, d in late if t >= start + 24.0]
    assert after and float(np.median(after)) < 0.1, sorted(after)
    assert "overloaded: the scans or images come faster" in text and "keeps up again" in text, text[-3000:]
