"""Tests for scripts/seed_gate.py: the rate check and the severe-run check (ADR-0153)."""
import importlib.util
import json
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("seed_gate", REPO / "scripts" / "seed_gate.py")
assert spec and spec.loader
gate_mod = importlib.util.module_from_spec(spec)
sys.modules["seed_gate"] = gate_mod
spec.loader.exec_module(gate_mod)

GOOD = {"floors": 2, "true_levels": 2, "false_loops": 0, "placement_err_m": 0.2, "placement_rot_deg": 1.0,
        "published_placement_err_m": 0.2, "published_placement_rot_deg": 1.0}


def run(scenario: str, seed: int, passed: bool, **values: float) -> dict:
    return {"scenario": scenario, "seed": seed, "passed": passed, "values": {**GOOD, **values}}


def test_a_severe_run_fails_even_when_the_rate_is_met() -> None:
    runs = [run("S13", 1001, True), run("S13", 1002, False, placement_err_m=43.5, placement_rot_deg=90.0)]
    failures, _ = gate_mod.gate(runs, {"S13": 0.5}, {})
    assert failures == ["S13:1002: severe and not a known failure (floor placed 43.5 m off)"]


def test_a_listed_severe_run_passes() -> None:
    runs = [run("S13", 1001, True), run("S13", 1002, False, published_placement_rot_deg=90.0)]
    failures, notes = gate_mod.gate(runs, {"S13": 0.5}, {"S13:1002": "MULTI-18"})
    assert failures == [] and notes == []


def test_a_rate_below_the_baseline_fails() -> None:
    runs = [run("S07", 1001, True), run("S07", 1002, False, ate_rmse_m=0.9)]
    failures, _ = gate_mod.gate(runs, {"S07": 0.65}, {})
    assert failures == ["S07: 50% < 65%"]


def test_a_missing_scenario_counts_as_zero() -> None:
    failures, _ = gate_mod.gate([run("S01", 1001, True)], {"S01": 1.0, "S02": 1.0}, {})
    assert failures == ["S02: 0% < 100%"]


def test_crash_wrong_floor_count_false_loop_and_nan_are_severe() -> None:
    crash = {"scenario": "S05", "seed": 1, "passed": False, "values": {}, "failures": ["runner exited with code -11"]}
    assert gate_mod.severity(crash) == "crashed or wrote no metrics"
    assert gate_mod.severity(run("S05", 2, False, floors=1)) == "1 floors, 2 true"
    assert gate_mod.severity(run("S05", 3, False, false_loops=1)) == "1 false loops"
    assert gate_mod.severity(run("S05", 4, False, placement_err_m=float("nan"))).startswith("floor placed")
    assert gate_mod.severity(run("S05", 5, False, ate_rmse_m=2.0)) == ""


def test_a_floor_the_run_did_not_place_is_severe_only_when_the_fusion_places_it_wrong() -> None:
    # ADR-0170: left unplaced (not fused, 0 m) it is not judged; fused 40 m off it is severe.
    assert gate_mod.severity(run("S17", 1, True, unplaced_floors=1, unplaced_fused_err_m=0.0)) == ""
    assert gate_mod.severity(run("S17", 2, False, unplaced_fused_err_m=40.0)) == "floor placed 40.0 m off"
    assert gate_mod.severity(run("S17", 3, False, unplaced_fused_rot_deg=90.0)) == "floor placed 90 deg off"
    # ADR-0171: a floor reached across a walk the odometry did not see, as the fusion places it.
    assert gate_mod.severity(run("S06", 4, False, gap_fused_err_m=6.0)) == "floor placed 6.0 m off"
    assert gate_mod.severity(run("S06", 5, False, gap_fused_rot_deg=12.0)) == "floor placed 12 deg off"


def test_a_listed_run_that_recovered_or_did_not_run_is_a_note() -> None:
    known = {"S16:1001": "MULTI-18", "S16:1099": "MULTI-18"}
    failures, notes = gate_mod.gate([run("S16", 1001, True)], {"S16": 0.9}, known)
    assert failures == []
    assert notes == ["S16:1001: listed as a known failure but no longer severe (MULTI-18)",
                     "S16:1099: listed as a known failure but not run"]


def test_the_command_line_and_the_repository_lists(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    seeds = tmp_path / "seeds.jsonl"
    seeds.write_text(json.dumps(run("S01", 1001, True)) + "\n")
    base = tmp_path / "base.json"
    base.write_text(json.dumps({"S01": 1.0}))
    listed = tmp_path / "known.json"
    listed.write_text(json.dumps({"runs": {"S01:1002": "a cause"}}))
    sys.argv = ["seed_gate.py", "--seeds", str(seeds), "--baseline", str(base), "--known", str(listed)]
    assert gate_mod.main() == 0
    assert "S01:1002: listed as a known failure but not run" in capsys.readouterr().out
    sys.argv = ["seed_gate.py", "--seeds", str(seeds), "--known", str(REPO / "docs" / "known_failures.json")]
    assert gate_mod.main() == 0
    known = json.loads((REPO / "docs" / "known_failures.json").read_text())["runs"]
    assert all(":" in k and v for k, v in known.items())

def test_without_a_baseline_only_severity_counts() -> None:
    runs = [run("S17", 1001, False, ate_rmse_m=0.9), run("S17", 1002, False, placement_rot_deg=90.0)]
    failures, notes = gate_mod.gate(runs, None, {"S17:1003": "MULTI-18"})
    assert failures == ["S17:1002: severe and not a known failure (floor placed 90 deg off)"]
    assert notes == []
