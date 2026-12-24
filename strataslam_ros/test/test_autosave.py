"""A live run with `output.autosave_period_s` killed without warning (SIGKILL: no Ctrl+C, no save) leaves the map
as it stood at most one period before (audit ROB-08, ADR-0122). What `~/save_map` and the autosaves write in one folder
does not undo each other's, and a map saved in the middle of a floor change is saved again at the end."""

import os
import signal
import subprocess
import time
from pathlib import Path

import yaml
from ros_helpers import EXPORTER, PROFILES, export_bag, profile_with_map_dir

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


STAIRS = """\
strataslam: {{version: 1}}
robot: {{platform: handheld, base_frame: base_link}}
sensors:
  lidar: {{enabled: true, topic: /points}}
  imu: {{enabled: true, topic: /imu}}
multifloor: {{mode: floors, floor_height_prior: null}}
fusion: {{colorize_cloud: false}}
output: {{map_dir: {map_dir}, autosave_period_s: 0}}
runtime: {{threads: 1}}
"""


class LiveNode:
    """The node alone (no launch), with a bag played to it."""

    def __init__(self, tmp_path: Path, profile: Path) -> None:
        domain = os.environ.get("ROS_DOMAIN_ID") or str(10 + (os.getpid() + 37) % 80)
        self.env = {**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0", "ROS_DOMAIN_ID": domain}
        self.log_path = tmp_path / "node.log"
        exe = EXPORTER.parent / "strataslam_node_exe"
        with open(self.log_path, "w") as log:
            self.proc = subprocess.Popen([str(exe), "--ros-args", "-p", f"profile:={profile}"], stdout=log,
                                         stderr=subprocess.STDOUT, env=self.env)

    def play(self, bag: Path) -> subprocess.Popen[bytes]:
        time.sleep(3.0)
        return subprocess.Popen(["ros2", "bag", "play", str(bag)], stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL, env=self.env)

    def save_map(self) -> str:
        done = subprocess.run(["ros2", "service", "call", "/strataslam_node/save_map", "std_srvs/srv/Trigger"],
                              capture_output=True, text=True, env=self.env, timeout=60, check=True)
        assert "success=True" in done.stdout, done.stdout + self.log_path.read_text()[-3000:]
        return self.log_path.read_text()


def test_a_map_saved_during_a_floor_change_is_saved_again_at_the_end(tmp_path: Path) -> None:
    """~/save_map at the top of a stair, the change still open, then Ctrl+C with nothing more mapped: the node took the
    map for saved, and the floor reached last was lost."""
    map_dir = tmp_path / "map"
    profile = tmp_path / "profile.yaml"
    profile.write_text(STAIRS.format(map_dir=map_dir))
    bag = export_bag(tmp_path / "sim", profile, scenario="S11", start=82.0, seconds=109.0)
    node = LiveNode(tmp_path, profile)
    try:
        assert node.play(bag).wait(timeout=120) == 0
        time.sleep(1.0)
        text = node.save_map()
        assert "of a floor change still open are not in this map" in text, text[-3000:]
        assert len(mapio.read_manifest(map_dir)["floors"]) == 1
        node.proc.send_signal(signal.SIGINT)
        assert node.proc.wait(timeout=60) == 0, node.log_path.read_text()[-3000:]
    finally:
        node.proc.kill()
    assert mapio.validate_map(map_dir) == []
    floors = mapio.read_manifest(map_dir)["floors"]
    assert len(floors) == 2, node.log_path.read_text()[-3000:]
    # Saved without fuse_on_save: said which building it is, and how to align its floors.
    assert "fuse" not in text and f"`strataslam fuse {map_dir}` aligns them" in node.log_path.read_text()
    for f in floors:
        assert (map_dir / f["dir"] / "occupancy.yaml").exists(), f


def test_an_autosave_leaves_the_grids_beside_a_saved_map(tmp_path: Path) -> None:
    """With `map_dir` a fixed folder an autosave replaces the map that ~/save_map wrote: without its grids, nav2 was
    left with none."""
    map_dir = tmp_path / "map"
    profile = tmp_path / "profile.yaml"
    profile.write_text(STAIRS.format(map_dir=map_dir).replace("autosave_period_s: 0", "autosave_period_s: 10"))
    bag = export_bag(tmp_path / "sim", profile, scenario="S02", seconds=25.0)
    node = LiveNode(tmp_path, profile)
    try:
        play = node.play(bag)
        time.sleep(12.0)
        text = node.save_map()
        before = text.count("autosave: ")
        saved = sum(len(mapio.read_keyframes(map_dir / f["dir"])) for f in mapio.read_manifest(map_dir)["floors"])
        assert play.wait(timeout=60) == 0
        end = time.monotonic() + 30.0
        while time.monotonic() < end and node.log_path.read_text().count("autosave: ") <= before:
            time.sleep(0.2)
        time.sleep(4.0)  # its grids
    finally:
        node.proc.kill()
        node.proc.wait()
    text = node.log_path.read_text()
    assert text.count("autosave: ") > before, text[-3000:]
    floors = mapio.read_manifest(map_dir)["floors"]
    assert sum(len(mapio.read_keyframes(map_dir / f["dir"])) for f in floors) > saved
    for f in floors:
        assert (map_dir / f["dir"] / "occupancy.yaml").exists(), text[-3000:]
    assert (map_dir / "output_jumps.csv").exists()
