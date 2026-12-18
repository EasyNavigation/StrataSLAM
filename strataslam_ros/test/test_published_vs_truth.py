"""What the node publishes, against the simulator's truth, end to end (re-audit G0-5, ADR-0160): the node maps the
whole of S05 (two identical floors and an elevator, camera and barometer) from its bag, and the robot's pose it puts
in the TF tree (map -> base_link) and the floor it says it is on (/strataslam/level) are compared with the trajectory
the simulator walked. The core's scenario tests judge the SLAM's own output; this judges what a ROS user receives,
through the node's TF tree, its live placement of the floors and its messages."""

import math
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from ros_helpers import export_bag, profile_with_map_dir
from tf2_ros import Buffer, TransformException, TransformListener

from strataslam_msgs.msg import LevelLine

FLOOR_HEIGHT_M = 3.0  # the simulator's building
# The scenarios' placement criterion (strataslam_sim, kPlacementM): a floor drawn further off than this is misplaced.
PLACEMENT_M = 1.0
ON_FLOOR = 0.05  # storeys: the truth is on a floor, not between two
SETTLED_S = 5.0  # the floor said may follow the truth's by a few seconds after a ride


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pose(t: np.ndarray, q: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = quat_to_matrix(*q)
    T[:3, 3] = t
    return T


class Probe(Node):
    def __init__(self) -> None:
        super().__init__("strataslam_truth_probe")
        self.levels: list[LevelLine] = []
        self.tf = Buffer(cache_time=Duration(seconds=3600))
        self.listener = TransformListener(self.tf, self, spin_thread=False)
        self.create_subscription(LevelLine, "/strataslam/level", self.levels.append, 1000)


@pytest.fixture(scope="module")
def run(tmp_path_factory):  # type: ignore[no-untyped-def]
    """The node on the whole of S05 with the probe listening; the probe and the truth after the node ended."""
    tmp = tmp_path_factory.mktemp("truth")
    os.environ["ROS_DOMAIN_ID"] = str(10 + (os.getpid() + 41) % 80)
    bag = export_bag(tmp / "sim", scenario="S05", seconds=1e9)
    profile = profile_with_map_dir(tmp / "sim" / "profile.yaml", tmp / "map", tmp / "sim" / "profile_here.yaml")
    truth = np.loadtxt(tmp / "sim" / "trajectory.tum")
    rclpy.init()
    node = Probe()
    exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
    with open(tmp / "node.log", "w") as log:
        proc = subprocess.Popen(
            [str(exe), "--ros-args", "-p", f"profile:={profile}", "-p", f"bag:={bag}", "-p", "features_topic:=/strataslam/features",
             "-p", "wait_for_viewer_s:=30.0"],
            stdout=log, stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
    try:
        end = time.monotonic() + 600.0
        while proc.poll() is None and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert proc.poll() is not None, "the node did not finish the bag"
        stop = time.monotonic() + 1.0
        while time.monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                proc.kill()
    yield node, truth, (tmp / "node.log").read_text()
    node.destroy_node()
    rclpy.shutdown()


def published_poses(node: Probe, truth: np.ndarray) -> list[tuple[float, np.ndarray, np.ndarray]]:
    """(time, published map -> base, true world -> base), once a second where the tree has the robot."""
    out = []
    step = max(1, round(float(1.0 / np.median(np.diff(truth[:, 0])))))
    for row in truth[::step]:
        try:
            tf = node.tf.lookup_transform("map", "base_link", Time(seconds=float(row[0])))
        except TransformException:
            continue
        tr, rot = tf.transform.translation, tf.transform.rotation
        out.append((float(row[0]), pose(np.array([tr.x, tr.y, tr.z]), np.array([rot.x, rot.y, rot.z, rot.w])),
                    pose(row[1:4], row[4:8])))
    return out


def on_a_floor(truth: np.ndarray, stamp: float) -> bool:
    """The truth stood on one floor over the SETTLED_S before `stamp`: not riding, not just arrived."""
    t = truth[:, 0]
    near = (t > stamp - SETTLED_S) & (t <= stamp + 0.01)
    storeys = (truth[near, 3] - truth[0, 3]) / FLOOR_HEIGHT_M
    level = np.round(storeys)
    return bool(near.any()) and not np.any(np.abs(storeys - level) > ON_FLOOR) and len(set(level)) == 1


def test_the_published_pose_stays_within_the_placement_criterion(run) -> None:  # type: ignore[no-untyped-def]
    node, truth, log = run
    poses = published_poses(node, truth)
    assert len(poses) > 0.8 * (truth[-1, 0] - truth[0, 0]), (len(poses), log[-3000:])
    # The map is the first pose's frame: the truth is brought into it by that pose.
    _, map_0, world_0 = poses[0]
    map_from_world = map_0 @ np.linalg.inv(world_0)
    off = [(t, np.linalg.norm((map_from_world @ world)[:3, 3] - published[:3, 3])) for t, published, world in poses]
    # On a floor (SETTLED_S after a ride allowed, as for the floor said): within the placement criterion.
    on_floor = [(t, e) for t, e in off if on_a_floor(truth, t)]
    assert len(on_floor) > 0.8 * len(off)
    worst = max(on_floor, key=lambda te: te[1])
    assert worst[1] < PLACEMENT_M, f"{worst[1]:.2f} m off the truth at {worst[0] - truth[0, 0]:.1f} s, on a floor"
    # In the cabin the pose holds the floor it left until the transition closes (ADR-0137): it stays between
    # the floor left and the floor reached, a storey apart, and goes nowhere else.
    z = np.array([published[2, 3] for _, published, _ in poses])
    assert z.min() > z[0] - PLACEMENT_M and z.max() < z[0] + FLOOR_HEIGHT_M + PLACEMENT_M, (z.min(), z.max())
    # The robot ends a floor up, as it rode.
    assert abs(poses[-1][1][2, 3] - poses[0][1][2, 3] - FLOOR_HEIGHT_M) < PLACEMENT_M


def test_the_floor_said_is_the_floor_it_is_on(run) -> None:  # type: ignore[no-untyped-def]
    node, truth, _ = run
    assert node.levels, "no level line"
    z0 = truth[0, 3]
    storeys = (truth[:, 3] - z0) / FLOOR_HEIGHT_M
    t = truth[:, 0]
    wrong, judged, said = [], 0, 0
    for msg in node.levels:
        if msg.floor < 0:
            continue
        s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        near = (t > s - SETTLED_S) & (t < s + 1.0)
        if not near.any():
            continue
        said += 1
        level = np.round(storeys[near])
        if np.any(np.abs(storeys[near] - level) > ON_FLOOR) or len(set(level)) != 1:
            continue  # between floors, or just arrived
        judged += 1
        if int(level[0]) != msg.floor:
            wrong.append((round(s, 1), msg.floor, int(level[0])))
    # The level line is sampled every 50 ms of wall time: offline, how many fall on the bag's time depends on the
    # machine (97 on S05 on one). Most are said on a floor, not riding.
    assert judged >= max(20, 0.8 * said), (judged, said)
    assert not wrong, f"{len(wrong)} of {judged} said on the wrong floor, first {wrong[:3]}"
    assert math.isfinite(node.levels[-1].height)
