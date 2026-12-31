"""The TF tree the node leaves: whole without a robot odometry, a correction on top of it when the robot has one.

Audit AUD-044: the node only published floor_<k> -> odom. Without wheel odometry the robot was not in the tree; with it
(Summit, Tiago) `floor_k -> odom -> base` composed the SLAM correction with the wheels' odometry, a different `odom`.
"""

import os
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
import ros_helpers
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger
from test_malformed_clouds import PROFILE, ROOM, ROOM_N, cloud
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray


@pytest.fixture()
def ros_domain(monkeypatch):  # type: ignore[no-untyped-def]
    monkeypatch.setenv("ROS_DOMAIN_ID", str(10 + (os.getpid() + 53) % 80))
    rclpy.init()
    yield
    rclpy.shutdown()


def run_node(tmp_path: Path, wheel_odometry: bool, localizer: bool = False, publish_tf: bool = True,
             discard: bool = False, building: dict[str, list] | None = None, wheel_from: int = 0,
             odom: dict[str, list[int]] | None = None, scan_frames: list[str] | None = None) -> set[tuple[str, str]]:
    """Runs the node on 30 identical scans; returns the (parent, child) pairs the node published on /tf. `localizer`:
    another node also publishes map -> odom, as AMCL does. `building`: filled with what came on /strataslam/map_cloud
    and /strataslam/markers (the outputs in the map frame). `wheel_from`: the scan the wheels' odometry starts at
    (stamped 50 ms before it). `odom`: filled with the stamps (ns) of odom -> base_link the node sent (`node`) and the
    wheels sent (`wheels`). `scan_frames`: filled with the frame of each /strataslam/scan."""
    profile = tmp_path / "profile.yaml"
    text = PROFILE.format(map_dir=tmp_path / "map")
    if not publish_tf:
        text = text.replace("output:\n", "output:\n  publish_tf: false\n", 1)
    profile.write_text(text)
    exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
    node = Node("strataslam_tf_probe")
    pub = node.create_publisher(PointCloud2, "/points", qos_profile_sensor_data)
    tf_pub = node.create_publisher(TFMessage, "/tf", 100)
    seen: set[tuple[str, str]] = set()
    wheels: list[int] = []
    from_node: list[int] = []

    def on_tf(m: TFMessage) -> None:
        for tf in m.transforms:
            seen.add((tf.header.frame_id, tf.child_frame_id))
            ns = tf.header.stamp.sec * 10**9 + tf.header.stamp.nanosec
            if (tf.header.frame_id, tf.child_frame_id) == ("odom", "base_link") and ns not in wheels:
                from_node.append(ns)

    node.create_subscription(TFMessage, "/tf", on_tf, 100)
    if scan_frames is not None:
        node.create_subscription(PointCloud2, "/strataslam/scan", lambda m: scan_frames.append(m.header.frame_id),
                                 qos_profile_sensor_data)
    if building is not None:
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        building.update(map_cloud=[], markers=[])
        node.create_subscription(PointCloud2, "/strataslam/map_cloud", building["map_cloud"].append, latched)
        node.create_subscription(MarkerArray, "/strataslam/markers", building["markers"].append, latched)
    with open(tmp_path / "node.log", "w") as log:  # the child keeps its own descriptor
        proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}", "-p", "cloud_period_s:=0.5"],
                                stdout=log, stderr=subprocess.STDOUT,
                                env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
    try:
        end = time.monotonic() + 30.0
        # /tf too (this node hears it as well): wheels sent before the SLAM listens would be a robot odometry that starts late.
        while (pub.get_subscription_count() == 0 or tf_pub.get_subscription_count() < 2) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        t = 1000.0
        for i in range(30):
            t += 0.1
            stamp = node.get_clock().now().to_msg()
            stamp.sec, stamp.nanosec = int(t), int((t % 1) * 1e9)
            if wheel_odometry and i >= wheel_from:  # the robot's wheels: odom -> base_link, before every scan
                w = TransformStamped()
                w.header.stamp = stamp
                if wheel_from:
                    w.header.stamp.sec, w.header.stamp.nanosec = int(t - 0.05), int(((t - 0.05) % 1) * 1e9)
                wheels.append(w.header.stamp.sec * 10**9 + w.header.stamp.nanosec)
                w.header.frame_id, w.child_frame_id = "odom", "base_link"
                w.transform.rotation.w = 1.0
                transforms = [w]
                if localizer:  # map -> odom, as a localizer such as AMCL publishes it
                    m = TransformStamped()
                    m.header.stamp = stamp
                    m.header.frame_id, m.child_frame_id = "map", "odom"
                    m.transform.rotation.w = 1.0
                    transforms.append(m)
                tf_pub.publish(TFMessage(transforms=transforms))
            if wheel_odometry and i == 0 and wheel_from == 0:
                time.sleep(0.5)  # two topics: on a busy machine the first scan came before the wheels' first transform
            pub.publish(cloud(stamp, ROOM_N, 16, ROOM))
            stop = time.monotonic() + 0.15
            while time.monotonic() < stop:
                rclpy.spin_once(node, timeout_sec=0.02)
        stop = time.monotonic() + 1.0
        while time.monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=0.05)
        if discard:  # the live view's "stop without saving"
            client = node.create_client(Trigger, "/strataslam_node/discard_map")
            assert client.wait_for_service(timeout_sec=10.0)
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
            assert future.done() and future.result().success
    finally:
        ros_helpers.stop(proc)
        node.destroy_node()
    if odom is not None:
        odom.update(node=from_node, wheels=wheels)
    if wheel_odometry:
        seen.discard(("odom", "base_link"))  # ours; whether the node also sent it is checked from its log below
    if localizer:
        seen.discard(("map", "odom"))
    return seen


def test_without_a_robot_odometry_the_node_completes_the_tree(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    building: dict[str, list] = {}
    seen = run_node(tmp_path, wheel_odometry=False, building=building)
    assert ("floor_0", "odom") in seen, seen
    # The building's outputs go in the map frame the node publishes: the one floor's cloud, and its path.
    cloud = building["map_cloud"][-1]
    assert cloud.header.frame_id == "map" and [f.name for f in cloud.fields] == ["x", "y", "z", "floor", "rgb"]
    floors = point_cloud2.read_points_numpy(cloud, field_names=("floor",))
    assert len(floors) > 100 and set(floors.reshape(-1).tolist()) == {0.0}
    assert all(m.header.frame_id == "map" for m in building["markers"][-1].markers)
    assert not [m for m in building["markers"][-1].markers if m.ns.startswith("transition")]
    assert ("odom", "base_link") in seen, seen
    assert ("map", "floor_0") in seen, seen  # map -> floor_<k> -> odom -> base (REP-105)
    text = (tmp_path / "node.log").read_text()
    assert "publishing it (and floor_<k> -> odom) from the SLAM odometry" in text
    # Ctrl+C on a live run saves the map, as with a bag (audit AUD-092).
    assert "not saved: saving the map" in text, text[-2000:]
    assert (tmp_path / "map" / "manifest.yaml").exists()


def test_a_discarded_map_is_not_saved_when_the_node_stops(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    run_node(tmp_path, wheel_odometry=False, discard=True)
    text = (tmp_path / "node.log").read_text()
    assert "discarded at the user's request" in text, text[-2000:]
    assert "the map was discarded" in text, text[-2000:]
    assert "not saved: saving the map" not in text
    assert not (tmp_path / "map" / "manifest.yaml").exists()


def test_with_a_robot_odometry_the_node_publishes_the_correction_on_top_of_it(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    scan_frames: list[str] = []
    seen = run_node(tmp_path, wheel_odometry=True, scan_frames=scan_frames)
    text = (tmp_path / "node.log").read_text()
    assert "comes from the robot" in text, text[-2000:]
    assert ("floor_0", "odom") in seen, seen
    assert ("floor_0", "strataslam_odom") in seen, seen
    # The live scan is placed by the SLAM's odometry: in the wheels' frame it was off by what they had drifted.
    assert scan_frames and set(scan_frames[1:]) == {"strataslam_odom"}, scan_frames
    assert ("map", "floor_0") in seen, seen
    assert "also has the parent" not in text


def test_a_robot_odometry_that_starts_late_takes_odom_to_base(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    # Audit ROB-11: the node decided at its first scan that it published odom -> base_link, and went on publishing it
    # beside the wheels' once they came: base_link had two parents. Now it hands odom -> base_link to them.
    odom: dict[str, list[int]] = {}
    seen = run_node(tmp_path, wheel_odometry=True, wheel_from=15, odom=odom)
    text = (tmp_path / "node.log").read_text()
    assert "publishing it (and floor_<k> -> odom) from the SLAM odometry" in text, text[-2000:]
    assert "another node publishes odom -> base_link" in text, text[-2000:]
    assert odom["node"] and odom["wheels"], odom
    # The node stops within a few scans of the first wheel transform, and publishes the correction on top of it.
    assert max(odom["node"]) < min(odom["wheels"]) + 600_000_000, (max(odom["node"]) - min(odom["wheels"])) / 1e9
    assert ("floor_0", "strataslam_odom") in seen, seen


def test_a_localizer_that_also_publishes_map_to_odom_is_reported(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    # AMCL's map -> odom and the SLAM's floor_0 -> odom give odom two parents: TF keeps one and the floors hang loose
    # (seen with EasyNav in the Summit simulation). The node says so, and what to set.
    run_node(tmp_path, wheel_odometry=True, localizer=True)
    text = (tmp_path / "node.log").read_text()
    assert "TF: odom also has the parent 'map'" in text, text[-2000:]
    assert "output.publish_tf: false" in text


def test_without_publish_tf_the_node_leaves_map_and_odom_alone(ros_domain, tmp_path: Path) -> None:  # type: ignore[no-untyped-def]
    building: dict[str, list] = {}
    seen = run_node(tmp_path, wheel_odometry=True, localizer=True, publish_tf=False, building=building)
    text = (tmp_path / "node.log").read_text()
    assert "output.publish_tf is false" in text, text[-2000:]
    # The map frame is the other node's: nothing is published in it.
    assert building == {"map_cloud": [], "markers": []}
    assert ("floor_0", "strataslam_odom") in seen, seen
    assert not {p for p in seen if p[1] in ("odom", "base_link", "floor_0")}, seen  # nothing on the robot's frames or below map
    assert "also has the parent" not in text
