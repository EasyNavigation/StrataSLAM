"""With `bag:=` the node answers its services while it reads the bag (audit ARQ-05): it read it whole in the executor,
so `~/save_map` and `~/discard_map` (the live view's "stop without saving") got no answer and the map was saved."""

import os
import shlex
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from ros_helpers import export_bag
from std_srvs.srv import Trigger

from strataslam_tools import mapio


@pytest.fixture(autouse=True)
def ros_context():  # type: ignore[no-untyped-def]
    os.environ["ROS_DOMAIN_ID"] = os.environ.get("ROS_DOMAIN_ID") or str(10 + (os.getpid() + 29) % 80)
    rclpy.init()
    yield
    rclpy.shutdown()


def call(node, client, launch, timeout: float = 60.0):  # type: ignore[no-untyped-def]
    """The service's answer, or None when the node ended without giving one."""
    future = client.call_async(Trigger.Request())
    end = time.monotonic() + timeout
    while not future.done() and time.monotonic() < end and launch.poll() is None:
        rclpy.spin_once(node, timeout_sec=0.05)
    return future.result() if future.done() else None


def test_the_services_are_answered_while_a_bag_is_read(tmp_path: Path) -> None:
    out = tmp_path / "sim"
    export_bag(out, seconds=60.0, scenario="S02")
    lines = (out / "profile.yaml").read_text()
    map_dir = tmp_path / "map"
    lines = "\n".join(f'  map_dir: "{map_dir}"' if ln.startswith("  map_dir:") else ln for ln in lines.splitlines())
    (out / "profile.yaml").write_text(lines + "\n")
    command = shlex.split(next(ln for ln in lines.splitlines() if "ros2 launch" in ln).lstrip("# "))
    node = rclpy.create_node("strataslam_bag_probe")
    save = node.create_client(Trigger, "/strataslam_node/save_map")
    discard = node.create_client(Trigger, "/strataslam_node/discard_map")
    log = tmp_path / "launch.log"
    with open(log, "w") as f:
        launch = subprocess.Popen(command, stdout=f, stderr=subprocess.STDOUT,
                                  env={**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0"})
    try:
        end = time.monotonic() + 60.0
        while "pipeline started" not in log.read_text() and time.monotonic() < end:
            time.sleep(0.05)
        assert save.wait_for_service(timeout_sec=30.0) and discard.wait_for_service(timeout_sec=30.0)
        discarded = call(node, discard, launch)
        assert discarded is not None and discarded.success, log.read_text()[-3000:]
        time.sleep(1.0)
        saved = call(node, save, launch)  # asked for: made whatever the end of the bag does
        assert saved is not None and saved.success, log.read_text()[-3000:]
        launch.wait(timeout=240)
    finally:
        if launch.poll() is None:
            launch.terminate()
            launch.wait(timeout=30)
        node.destroy_node()
    text = log.read_text()
    assert "no map saved: it was discarded" in text, text[-3000:]
    # The one saved is of the run as it stood, not of its end.
    assert mapio.validate_map(map_dir) == []
    stamps = [int(ln.split(",")[1]) for ln in (map_dir / "floor_000" / "keyframes.csv").read_text().splitlines()[1:]]
    assert (max(stamps) - min(stamps)) * 1e-9 < 55.0
