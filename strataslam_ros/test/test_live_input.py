"""Live, what the node is sent reaches the SLAM while it is busy: two `~/save_map` in the middle of a bag (each one
stops the processing for a moment) lose no IMU sample, and `/diagnostics` counts every message (audit ROB-02, ROB-14,
FUS-09; ADR-0123). Before, the subscription queues held 5 and DDS dropped the rest unseen. The subscription matches the
publishers' reliability (PERF-05)."""

import os
import signal
import subprocess
import threading
import time
from pathlib import Path

import pytest
import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ros_helpers import PROFILES, export_bag, profile_with_map_dir
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger


class Probe(Node):
    def __init__(self) -> None:
        super().__init__("strataslam_input_probe")
        self.imus = 0
        self.diagnostics: dict[str, dict[str, str]] = {}
        # Deep: the probe must not lose what it counts.
        self.create_subscription(Imu, "/strataslam/imu", self.on_imu,
                                 QoSProfile(depth=5000, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(DiagnosticArray, "/diagnostics", self.on_diagnostics, 100)
        self.save = self.create_client(Trigger, "/strataslam_node/save_map")

    def on_imu(self, _: Imu) -> None:
        self.imus += 1

    def on_diagnostics(self, m: DiagnosticArray) -> None:
        for s in m.status:
            self.diagnostics[s.name] = {v.key: v.value for v in s.values}

    def call(self, client, request, timeout=180.0):  # type: ignore[no-untyped-def]
        assert client.wait_for_service(timeout_sec=timeout)
        fut = client.call_async(request)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        assert fut.done(), "service call timed out"
        return fut.result()


@pytest.fixture(scope="module", autouse=True)
def ros_context():  # type: ignore[no-untyped-def]
    # A ROS domain of its own: the one the caller gave, else one from the process.
    os.environ["ROS_DOMAIN_ID"] = os.environ.get("ROS_DOMAIN_ID") or str(10 + (os.getpid() + 53) % 80)
    rclpy.init()
    yield
    rclpy.shutdown()


def test_a_busy_node_loses_no_imu_and_counts_what_it_gets(tmp_path: Path) -> None:
    name = "ground_lidar_camera_imu"
    bag_dir = tmp_path / "sim"
    export_bag(bag_dir, PROFILES / f"{name}.yaml", seconds=25.0)
    meta = yaml.safe_load((bag_dir / "bag" / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    sent = {t["topic_metadata"]["name"]: t["message_count"] for t in meta["topics_with_message_count"]}
    imus_sent = sent["/imu"]
    assert imus_sent > 2000, sent
    profile = profile_with_map_dir(PROFILES / f"{name}.yaml", tmp_path / "map", tmp_path / "profiles" / f"{name}.yaml")

    log_path = tmp_path / "launch.log"
    with open(log_path, "w") as log:  # a file, not a pipe nobody reads: a full pipe would block the node
        launch = subprocess.Popen(
            ["ros2", "launch", "strataslam_ros", "strataslam.launch.py", f"profile:={profile}",
             "features_topic:=/strataslam/features"],
            stdout=log, stderr=subprocess.STDOUT, text=True, env={**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0"},
            start_new_session=True)
    node = Probe()
    stop = threading.Event()
    spinner = threading.Thread(target=lambda: [rclpy.spin_once(node, timeout_sec=0.01) for _ in iter(stop.is_set, True)],
                               daemon=True)
    spinner.start()
    try:
        time.sleep(3.0)  # let the container come up
        # The player's publishers are up 3 s before it plays: discovered, and the node subscribed reliable to them (it
        # checks once a second), before the first message. What a publisher sends before it is matched is lost to any
        # subscriber, ros2 bag record included.
        player = subprocess.Popen(["ros2", "bag", "play", "-d", "3", str(bag_dir / "bag")], stdout=subprocess.DEVNULL,
                                  stderr=subprocess.DEVNULL, start_new_session=True)
        for wait in (9.0, 8.0):  # two saves while the bag plays: the processing stops for each
            time.sleep(wait)
            assert node.call(node.save, Trigger.Request()).success
        player.wait(timeout=120)
        time.sleep(4.0)  # the backlog processed, and one more /diagnostics
        # The bag's publishers are reliable: so is the node's subscription by now (audit PERF-05), as ros2 bag record.
        subs = [i for i in node.get_subscriptions_info_by_topic("/imu") if i.node_name == "strataslam_node"]
        assert subs and all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in subs), subs
    finally:
        stop.set()
        node.destroy_node()
        os.killpg(os.getpgid(launch.pid), signal.SIGINT)
        try:
            launch.wait(timeout=60)
        except subprocess.TimeoutExpired:
            os.killpg(os.getpgid(launch.pid), signal.SIGKILL)
    text = log_path.read_text()
    imu = next((v for k, v in node.diagnostics.items() if k.endswith(": imu")), None)
    assert imu is not None, (sorted(node.diagnostics), text[-3000:])
    received, dropped = int(imu["received"]), int(imu["dropped by the node (processing behind)"])
    assert dropped == 0, imu
    # Every IMU sample the bag sent reached the node and was used (republished on /strataslam/imu as it came); before,
    # each save lost the samples of its pause beyond the 5 DDS held.
    assert received >= 0.998 * imus_sent, (received, imus_sent)
    assert node.imus >= 0.998 * imus_sent, (node.imus, imus_sent)
    assert "input: " in text and "imu " in text, text[-3000:]
    assert "/imu: every publisher is reliable: subscribed reliable" in text, text[-3000:]
