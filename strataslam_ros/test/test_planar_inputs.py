"""Inputs that only the core's tests had: a 2D scanner's `sensor_msgs/LaserScan`, a sensor whose clock is off
(`time_offset`), and a barometer with a base station (`reference_topic`) (re-audit TEST-07).

Each goes in through a rosbag that is written here, and the map is compared with the truth."""

import math
import os
import subprocess
from collections.abc import Callable
from pathlib import Path

import numpy as np
import rosbag2_py
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from rclpy.serialization import serialize_message
from sensor_msgs.msg import FluidPressure, LaserScan

from strataslam_tools import mapio

T0 = 1_000_000_000_000  # ns
PROFILE = """\
strataslam: {{version: 1}}
robot: {{platform: ground, base_frame: base_link}}
sensors:
  lidar: {{enabled: true, topic: /scan, type: 2d, min_range: 0.1, max_range: 30.0{lidar}}}
{sensors}
multifloor: {{mode: {mode}}}
fusion: {{colorize_cloud: false}}
output: {{map_dir: {map_dir}, autosave_period_s: 0, grid: false}}
runtime: {{threads: 1}}
"""
# A room of 9 x 7 m with a closet and two pillars: walls as segments (m).
CORNERS = [(-2, -3), (7, -3), (7, 4), (3, 4), (3, 2.5), (1, 2.5), (1, 4), (-2, 4)]
WALLS = [(*a, *b) for a, b in zip(CORNERS, CORNERS[1:] + CORNERS[:1])]
for cx, cy in ((5.0, -1.5), (-0.5, 2.0)):
    box = [(cx - 0.2, cy - 0.2), (cx + 0.2, cy - 0.2), (cx + 0.2, cy + 0.2), (cx - 0.2, cy + 0.2)]
    WALLS += [(*a, *b) for a, b in zip(box, box[1:] + box[:1])]
SEGMENTS = np.array(WALLS, dtype=float)


def at(ns: int) -> Time:
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


def pose(t: float) -> tuple[float, float, float]:
    """The robot: 2 s still, then 0.5 m/s along an arc that turns at 0.3 rad/s one way and the other."""
    s = max(0.0, t - 2.0)
    yaw = 0.6 * math.sin(0.5 * s)
    u = np.linspace(0.0, s, max(2, round(50 * s)))
    a = 0.6 * np.sin(0.5 * u)
    x, y = (0.5 * float(np.sum(0.5 * (f[1:] + f[:-1]) * np.diff(u))) for f in (np.cos(a), np.sin(a)))
    return x, y, yaw


def ranges(poses: np.ndarray, bearings: np.ndarray) -> np.ndarray:
    """Each ray's range, from its own pose."""
    ang = poses[:, 2] + bearings
    dx, dy = np.cos(ang)[:, None], np.sin(ang)[:, None]
    ax, ay = SEGMENTS[None, :, 0] - poses[:, None, 0], SEGMENTS[None, :, 1] - poses[:, None, 1]
    ex, ey = SEGMENTS[None, :, 2] - SEGMENTS[None, :, 0], SEGMENTS[None, :, 3] - SEGMENTS[None, :, 1]
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        r, k = (ax * ey - ay * ex) / den, (ax * dy - ay * dx) / den
    r[~((k >= 0) & (k <= 1) & (r > 0))] = np.inf
    return r.min(axis=1)


def sweep(t: float, stamp_ns: int, rng: np.random.Generator, moving: bool = True, clockwise: bool = False) -> LaserScan:
    n = 720
    m = LaserScan()
    m.header.frame_id, m.header.stamp = "base_link", at(stamp_ns)
    step = 2 * math.pi / n * (-1 if clockwise else 1)
    m.angle_min, m.angle_max, m.angle_increment = -math.copysign(math.pi, step), math.copysign(math.pi, step) - step, step
    m.range_min, m.range_max, m.scan_time, m.time_increment = 0.1, 30.0, 0.1, 0.1 / n
    if moving:
        some = np.array([pose(t + 0.1 * k / 10) for k in range(11)])
        poses = np.stack([np.interp(np.arange(n) / n, np.linspace(0, 1, 11), some[:, j]) for j in range(3)], axis=1)
    else:
        poses = np.zeros((n, 3))
    r = ranges(poses, m.angle_min + step * np.arange(n)) + rng.normal(0, 0.01, n)
    # What a driver writes where a ray meets nothing, the first ones of the sweep among them.
    r[:60], r[200:210], r[400:405] = np.inf, np.nan, 0.0
    m.ranges = r.astype(np.float32).tolist()
    return m


def run(tmp_path: Path, name: str, write: Callable[[Callable], None], topics: dict[str, str], mode: str = "single",  # type: ignore[type-arg]
        lidar: str = "", sensors: str = "") -> tuple[Path, str]:
    """The map and the log of a run on a bag that `write(put)` fills."""
    bag, map_dir = tmp_path / f"bag_{name}", tmp_path / f"map_{name}"
    messages: list[tuple[str, bytes, int]] = []
    write(lambda topic, m, ns: messages.append((topic, serialize_message(m), ns)))
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    for topic, kind in topics.items():
        writer.create_topic(rosbag2_py.TopicMetadata(id=0, name=topic, type=kind, serialization_format="cdr"))
    for m in messages:
        writer.write(*m)
    del writer
    profile = tmp_path / f"{name}.yaml"
    profile.write_text(PROFILE.format(lidar=lidar, sensors=sensors, mode=mode, map_dir=map_dir))
    exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
    env = {**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0", "ROS_DOMAIN_ID": str(10 + (os.getpid() + 77) % 80)}
    r = subprocess.run([str(exe), "--ros-args", "-p", f"profile:={profile}", "-p", f"bag:={bag}"], env=env, timeout=200,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False)
    assert mapio.validate_map(map_dir) == [], r.stdout[-3000:]
    return map_dir, r.stdout


def errors(map_dir: Path) -> np.ndarray:
    """How far each keyframe is from where the robot was at its stamp (m)."""
    kfs = mapio.read_keyframes(map_dir / "floor_000")
    assert len(kfs) > 6, len(kfs)
    assert pose((kfs[0][1] - T0) * 1e-9) == (0.0, 0.0, 0.0)
    return np.array([math.dist(k[3:5], pose((k[1] - T0) * 1e-9)[:2]) for k in kfs])


SCAN = {"/scan": "sensor_msgs/msg/LaserScan"}


def test_a_laser_scan_is_mapped_either_way_it_turns(tmp_path: Path) -> None:
    """Rays that met nothing, among them the first of each sweep, each ray at its time, and a scanner that turns
    clockwise (a negative `angle_increment`)."""
    for clockwise in (False, True):
        rng = np.random.default_rng(3)

        def write(put: Callable, rng: np.random.Generator = rng, clockwise: bool = clockwise) -> None:  # type: ignore[type-arg]
            for k in range(120):
                ns = T0 + 100_000_000 * k
                put("/scan", sweep(0.1 * k, ns, rng, clockwise=clockwise), ns)

        map_dir, said = run(tmp_path, f"turn{int(clockwise)}", write, SCAN)
        off = errors(map_dir)
        assert off.max() < 0.04, (clockwise, off, said[-2000:])


def test_a_clock_that_is_off_is_corrected_by_the_time_offset(tmp_path: Path) -> None:
    """The scanner stamps 0.4 s late: at 0.5 m/s its poses are 0.2 m from where the robot was at their stamps, unless
    `time_offset` says so."""
    worst = {}
    for name, option in (("late", ""), ("corrected", ", time_offset: -0.4")):
        rng = np.random.default_rng(3)

        def write(put: Callable, rng: np.random.Generator = rng) -> None:  # type: ignore[type-arg]
            for k in range(120):
                ns = T0 + 100_000_000 * k
                put("/scan", sweep(0.1 * k, ns + 400_000_000, rng), ns)

        worst[name] = errors(run(tmp_path, name, write, SCAN, lidar=option)[0]).max()
    assert worst["corrected"] < 0.04 and worst["late"] > 0.15, worst


def test_a_base_station_takes_the_weather_out_of_the_barometer(tmp_path: Path) -> None:
    """The robot stands and the pressure falls 40 Pa in 10 s (a door, a ventilation): to a barometer alone it is a ride of
    3.4 m. With a base station that feels the same, nothing has moved."""
    floors = {}
    for name, option in (("alone", ""), ("base", ", reference_topic: /pressure_base")):
        rng = np.random.default_rng(5)

        def write(put: Callable, rng: np.random.Generator = rng) -> None:  # type: ignore[type-arg]
            for k in range(1000):
                ns, t = T0 + 50_000_000 * k, 0.05 * k
                fall = 40.0 * min(max((t - 20.0) / 10.0, 0.0), 1.0)
                for topic, base in (("/pressure", 95000.0), ("/pressure_base", 95012.0)):
                    m = FluidPressure(fluid_pressure=base - fall + rng.normal(0, 1.0))
                    m.header.frame_id, m.header.stamp = "base_link", at(ns)
                    put(topic, m, ns)
                if k % 2 == 0:
                    put("/scan", sweep(t, ns, rng, moving=False), ns)

        map_dir, said = run(tmp_path, name, write,
                            {**SCAN, "/pressure": "sensor_msgs/msg/FluidPressure",
                             "/pressure_base": "sensor_msgs/msg/FluidPressure"},
                            mode="floors", sensors=f"  barometer: {{enabled: true, topic: /pressure{option}}}")
        floors[name] = len(mapio.read_manifest(map_dir)["floors"])
    assert floors == {"alone": 2, "base": 1}, (floors, said[-3000:])
