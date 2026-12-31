"""The coverage gate (scripts/check_coverage.py): a source file without tests fails it, however good the rest is."""
import importlib.util
from pathlib import Path

SPEC = importlib.util.spec_from_file_location("check_coverage",
                                              Path(__file__).parents[2] / "scripts" / "check_coverage.py")
assert SPEC is not None and SPEC.loader is not None
gate = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(gate)


def summary(**covered: int) -> dict:
    files = {"pose4": 95, "factors4": 95, "floor_manager": 95, "config_loader": 95, "slam_system": 95, **covered}
    listed = [{"filename": f"strataslam_core/src/{n}.cpp", "line_covered": 10 * c, "line_total": 1000}
              for n, c in files.items()]
    listed.append({"filename": "strataslam_core/include/strataslam/small.hpp", "line_covered": 0, "line_total": 40})
    listed.append({"filename": "strataslam_core/src/short.cpp", "line_covered": 0, "line_total": 5})
    return {"files": listed, "line_covered": sum(f["line_covered"] for f in listed),
            "line_total": sum(f["line_total"] for f in listed)}


def test_good_coverage_passes() -> None:
    said, problems = gate.judge(summary())
    assert problems == [] and any(line.startswith("overall: 94") for line in said)


def test_a_file_without_tests_fails_though_the_rest_is_covered() -> None:
    # 20 files at 95 % and one at 30: 92 % overall.
    many = {f"other{k}": 95 for k in range(20)}
    _, problems = gate.judge(summary(**many, fusion=30))
    assert problems == ["strataslam_core/src/fusion.cpp: 30.0 % < 80.0 %"]


def test_a_named_group_and_the_whole_are_held_to_their_own() -> None:
    _, problems = gate.judge(summary(pose4=82))
    assert problems == ["geometry: 82.0 % < 85.0 %"]
    _, problems = gate.judge(summary(slam_system=80, a=84, b=84, c=84, d=84))
    assert [p.split(":")[0] for p in problems] == ["overall"]
