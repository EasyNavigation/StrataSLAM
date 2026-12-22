"""A run that continues a saved map (`output.load_map`, ADR-0146): the node loads the map, places the run on it by
relocalization and saves a new map with both runs; a map it cannot load stops it at its start. A run that only
localizes on it (`output.localization_only`, ADR-0192) saves nothing."""

import os
import re
import shlex
import subprocess
from pathlib import Path

import numpy as np
from ros_helpers import export_bag

from strataslam_tools import mapio


def run_node(
    profile_text: str,
    out: Path,
    map_dir: Path,
    name: str,
    load_map: str = "",
    localization_only: bool = False,
) -> tuple[int, str]:
    """Runs the bag's launch command (from the profile the exporter wrote) with its map in `map_dir` and the map it
    continues, if any, in `load_map` (the profile writes every option: the line is there, empty), or only localizes
    on it."""
    text = re.sub(r'  map_dir: ".*"\n', f'  map_dir: "{map_dir}"\n', profile_text)
    text, n = re.subn(r"  load_map: .*\n", f'  load_map: "{load_map}"\n', text)
    assert n == 1, text
    text, n = re.subn(
        r"  localization_only: .*\n",
        f"  localization_only: {'true' if localization_only else 'false'}\n",
        text,
    )
    assert n == 1, text
    text = text.replace("  threads: 0\n", "  threads: 1\n")
    profile = out / f"{name}.yaml"
    profile.write_text(text)
    header = next(ln for ln in text.splitlines() if "ros2 launch" in ln)
    command = [
        a if not a.startswith("profile:=") else f"profile:={profile}"
        for a in shlex.split(header.lstrip("# "))
    ]
    env = {
        **os.environ,
        "RCUTILS_COLORIZED_OUTPUT": "0",
        "ROS_DOMAIN_ID": str(10 + (os.getpid() + 61) % 80),
    }
    log = out / f"{name}.log"
    with open(log, "w") as f:
        done = subprocess.run(
            command, stdout=f, stderr=subprocess.STDOUT, env=env, timeout=600, check=False
        )
    return done.returncode, log.read_text()


def test_a_saved_map_is_continued_by_a_later_run(tmp_path: Path) -> None:
    out = tmp_path / "sim"
    export_bag(out, seconds=20.0, scenario="S02")
    text = (out / "profile.yaml").read_text()
    assert "  map_dir: " in text
    first, second = tmp_path / "first", tmp_path / "second"
    _, log1 = run_node(text, out, first, "first")
    assert mapio.validate_map(first) == [], log1[-3000:]
    _, log2 = run_node(text, out, second, "second", str(first))
    assert mapio.validate_map(second) == [], log2[-3000:]
    assert "map loaded: 1 floor(s)" in log2, log2[-3000:]
    assert "relocalized: session placed on its floor" in log2, log2[-3000:]
    kfs1 = mapio.read_keyframes(first / "floor_000")
    kfs2 = mapio.read_keyframes(second / "floor_000")
    # Both runs on the one floor (columns id, stamp_ns, session, x, y, z, ...), the first run's keyframes where it
    # left them.
    assert len(mapio.read_manifest(second)["floors"]) == 1
    assert len(kfs2) > len(kfs1)
    assert {0, 1} <= set(kfs2[:, 2].astype(int))
    before = {int(k[0]): k[3:6] for k in kfs1}
    kept = [k for k in kfs2 if int(k[0]) in before]
    assert len(kept) == len(kfs1)
    for k in kept:
        assert np.linalg.norm(k[3:6] - before[int(k[0])]) < 0.02, k
    # The loaded map is not changed.
    assert np.array_equal(mapio.read_keyframes(first / "floor_000"), kfs1)


def test_a_run_only_localizes_on_a_frozen_map(tmp_path: Path) -> None:
    """ADR-0192: with `output.localization_only` the run is placed on the map and saves nothing; the map is not
    touched."""
    out = tmp_path / "sim"
    export_bag(out, seconds=20.0, scenario="S02")
    text = (out / "profile.yaml").read_text()
    first, second = tmp_path / "first", tmp_path / "second"
    _, log1 = run_node(text, out, first, "first")
    assert mapio.validate_map(first) == [], log1[-3000:]
    before = {p.relative_to(first): p.read_bytes() for p in first.rglob("*") if p.is_file()}
    code, log2 = run_node(text, out, second, "localize", str(first), localization_only=True)
    assert code == 0, log2[-3000:]
    assert "map loaded (frozen: localization only): 1 floor(s)" in log2, log2[-3000:]
    assert "relocalized: session placed on its floor" in log2, log2[-3000:]
    assert "localization only: the map was not changed, nothing saved" in log2, log2[-3000:]
    assert "on the map loaded: placed " in log2 and "localized at " in log2, log2[-3000:]
    assert not second.exists()
    after = {p.relative_to(first): p.read_bytes() for p in first.rglob("*") if p.is_file()}
    assert after == before


def test_a_map_that_cannot_be_loaded_stops_the_node(tmp_path: Path) -> None:
    out = tmp_path / "sim"
    export_bag(out, seconds=2.0, scenario="S02")
    text = (out / "profile.yaml").read_text()
    _, log = run_node(text, out, tmp_path / "map", "missing", str(tmp_path / "no_map"))
    assert "output.load_map" in log and "cannot start" in log, log[-3000:]
    assert not (tmp_path / "map").exists()
