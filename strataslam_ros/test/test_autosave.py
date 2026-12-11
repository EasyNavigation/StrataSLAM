"""A live run with `output.autosave_period_s` killed without warning (SIGKILL: no Ctrl+C, no save) leaves the map
as it stood at most one period before (audit ROB-08, ADR-0122)."""

import os
import signal
import subprocess
import time
from pathlib import Path

import yaml
from ros_helpers import PROFILES, export_bag, profile_with_map_dir

from strataslam_tools import mapio

PERIOD_S = 10.0


def writing(parent: Path) -> list[Path]:
    """The temporary folders of a map being written (ADR-0120)."""
    return [p for p in parent.iterdir() if p.name.startswith(".map.writing-")]


def test_a_killed_live_run_leaves_its_last_autosave(tmp_path: Path) -> None:
    bag_dir = tmp_path / "sim"
    export_bag(bag_dir, PROFILES / "ground_lidar.yaml", seconds=25.0)
    map_dir = tmp_path / "map"
    profile = profile_with_map_dir(PROFILES / "ground_lidar.yaml", map_dir, tmp_path / "profiles" / "ground_lidar.yaml")
    profile.write_text(profile.read_text().replace(f"  map_dir: {map_dir}\n",
                                                   f"  map_dir: {map_dir}\n  autosave_period_s: {PERIOD_S}\n", 1))
    assert f"autosave_period_s: {PERIOD_S}" in profile.read_text()
    meta = yaml.safe_load((bag_dir / "bag" / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    bag_end_ns = meta["starting_time"]["nanoseconds_since_epoch"] + meta["duration"]["nanoseconds"]

    # A ROS domain of its own: the one the caller gave, else one from the process (another test or a robot in the
    # default one cannot answer here).
    domain = os.environ.get("ROS_DOMAIN_ID") or str(10 + (os.getpid() + 37) % 80)
    env = {**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0", "ROS_DOMAIN_ID": domain}
    log_path = tmp_path / "launch.log"
    with open(log_path, "w") as log:  # a file, not a pipe nobody reads: a full pipe would block the node
        launch = subprocess.Popen(
            ["ros2", "launch", "strataslam_ros", "strataslam.launch.py", f"profile:={profile}",
             f"vocabulary:={bag_dir / 'vocab.bin'}", "features_topic:=/strataslam/features"],
            stdout=log, stderr=subprocess.STDOUT, text=True, env=env, start_new_session=True)
    try:
        time.sleep(3.0)  # let the container come up
        subprocess.run(["ros2", "bag", "play", str(bag_dir / "bag")], stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, env=env, timeout=120, check=True)
        # One more period after the last message, the autosave that has all of it, and its writing over (its temporary
        # folder gone).
        time.sleep(PERIOD_S + 3.0)
        end = time.monotonic() + 60.0
        while time.monotonic() < end and writing(tmp_path):
            time.sleep(0.2)
    finally:
        os.killpg(os.getpgid(launch.pid), signal.SIGKILL)  # a crash: nothing is saved on the way out
        launch.wait(timeout=20)
    text = log_path.read_text()
    assert "autosave: " in text, text[-3000:]
    assert "save_map: " not in text, "the run was saved on its way out: it was not a crash"
    assert mapio.validate_map(map_dir) == []
    manifest = mapio.read_manifest(map_dir)
    stamps = [mapio.read_keyframes(map_dir / f["dir"])[:, 1] for f in manifest["floors"]]
    last_ns = max(s.max() for s in stamps if len(s))
    # The map lost at most one period of the run (and the keyframes still to come at its end).
    assert bag_end_ns - last_ns < (PERIOD_S + 3.0) * 1e9, (bag_end_ns - last_ns) / 1e9
    assert not writing(tmp_path)
