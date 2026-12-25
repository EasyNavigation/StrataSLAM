"""Every shipped profile validates with the core's code; mistakes produce the plan's messages."""

import re
from pathlib import Path

import pytest
import yaml
from ros_helpers import PROFILES

from strataslam_ros import validate_profile


@pytest.mark.parametrize("name", ["ground_camera", "ground_lidar", "ground_lidar_camera_imu", "ground_lidar_camera_imu_baro",
                                  "ground_scan_camera_imu", "handheld_camera_imu", "aerial_lidar_camera_imu", "aerial_lidar_imu"])
def test_shipped_profiles_are_valid(name: str) -> None:
    errors, _ = validate_profile(str(PROFILES / f"{name}.yaml"))
    assert errors == []


def test_the_traversability_a_profile_offers_is_valid_once_uncommented(tmp_path: Path) -> None:
    """The commented block of `output.traversability` (ADR-0219) reads as it is, with the defaults."""
    for shipped in sorted(PROFILES.glob("*.yaml")):
        text = shipped.read_text()
        start = text.index("  # traversability:")
        block = text[start:text.index("  # autosave_period_s", start)]
        written = re.sub(r"(?m)^  # ", "  ", block).replace("enabled: false", "enabled: true")
        limits = yaml.safe_load(written)["traversability"]
        assert limits == {"enabled": True, "max_step": 0.08, "max_slope_deg": 15, "max_roughness": 0.05, "height": 0.5,
                          "width": 0.6}
        profile = tmp_path / shipped.name
        profile.write_text(text.replace(block, written))
        errors, warnings = validate_profile(str(profile))
        assert errors == [] and not any("traversability" in w for w in warnings), shipped


def test_all_errors_are_reported_with_paths_and_suggestions(tmp_path: Path) -> None:
    bad = tmp_path / "bad.yaml"
    bad.write_text("strataslam: {version: 1}\nsensors:\n  camra: {enabled: true}\n  external_odometry: {enabled: true}\noutput: {voxel_size: 5}\n")
    errors, _ = validate_profile(str(bad))
    assert 'config error: sensors.camra: unknown key; did you mean "camera"?' in errors
    assert "config error: sensors: at least one sensor must be enabled (camera or lidar)" in errors
    assert ("config error: sensors.external_odometry: needs either a topic (nav_msgs/Odometry) or a frame "
            "(TF frame -> robot.base_frame)") in errors
    assert "config error: output.voxel_size: must be in [0.005, 1.0]" in errors
    assert len(errors) >= 4
