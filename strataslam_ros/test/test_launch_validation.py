"""An invalid profile aborts the launch with the validation messages, before any node starts."""

import re
import subprocess
from pathlib import Path

import pytest


def test_invalid_profile_aborts_before_any_node_starts(tmp_path: Path) -> None:
    bad = tmp_path / "bad.yaml"
    bad.write_text("strataslam: {version: 1}\nsensors:\n  camra: {enabled: true}\n  lidar: {enabled: true}\n")
    proc = subprocess.run(["ros2", "launch", "strataslam_ros", "strataslam.launch.py", f"profile:={bad}"], capture_output=True, text=True, timeout=60, check=False)
    out = proc.stdout + proc.stderr
    assert proc.returncode != 0
    assert 'config error: sensors.camra: unknown key; did you mean "camera"?' in out
    assert "process started" not in out and "strataslam_container" not in out.replace("strataslam_container error", "")


def test_a_script_that_still_gives_the_removed_mode_goes_on(tmp_path: Path) -> None:
    """`mode:=map`, the only value it had, is ignored: the launch gets as far as reading the profile."""
    bad = tmp_path / "bad.yaml"
    bad.write_text("strataslam: {version: 1}\nsensors:\n  camra: {enabled: true}\n  lidar: {enabled: true}\n")
    proc = subprocess.run(["ros2", "launch", "strataslam_ros", "strataslam.launch.py", f"profile:={bad}", "mode:=map"],
                          capture_output=True, text=True, timeout=60, check=False)
    assert "sensors.camra: unknown key" in proc.stdout + proc.stderr


def test_the_documentation_has_every_launch_option_and_no_other() -> None:
    page = Path(__file__).resolve().parents[2] / "docs" / "user" / "launch-options.md"
    if not page.is_file():
        pytest.skip("the package is apart from the repository's documentation")
    proc = subprocess.run(["ros2", "launch", "strataslam_ros", "strataslam.launch.py", "--show-args"], capture_output=True, text=True, timeout=60, check=True)
    options = re.findall(r"^    '(\w+)':", proc.stdout, re.MULTILINE)
    assert options
    assert sorted(re.findall(r"^\| `(\w+):=`", page.read_text(), re.MULTILINE)) == sorted(options)
