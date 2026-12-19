#!/usr/bin/env python3
"""Regression gate of the multi-seed runs (ADR-0035, ADR-0153).

Two checks over the runs run_seeds.py wrote (one JSON object per line):

1. Rate: no scenario passes on fewer seeds than its baseline (docs/seeds_baseline.json). Skipped without --baseline:
   the per-push runs (a few seeds) are too few for a rate, and only the severity check applies to them.
2. Severity: a severe run fails the gate unless it is listed in the known failures (docs/known_failures.json),
   whatever the scenario's rate. A severe run is one that crashed, found a number of floors other than the true
   one, accepted a false loop, or placed a floor more than 5 m or 10 deg off (placement or published).

A listed run that is no longer severe is reported, not failed: the list is then edited by hand.

Exit code: 0 when both checks pass, 1 otherwise.
"""
import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path

SEVERE_TRANSLATION_M = 5.0
SEVERE_ROTATION_DEG = 10.0


def load_runs(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def run_key(run: dict) -> str:
    return f"{run['scenario']}:{run['seed']}"


def severity(run: dict) -> str:
    """Why a run is severe, or an empty string when it is not."""
    v = run.get("values") or {}
    if not v:
        return "crashed or wrote no metrics"
    if v.get("floors") != v.get("true_levels"):
        return f"{v.get('floors')} floors, {v.get('true_levels')} true"
    if v.get("false_loops", 0) > 0:
        return f"{v.get('false_loops')} false loops"
    # Placement: the live map's, the published one, and the fusion's of the floors the run did not place (ADR-0170)
    # or reached across a walk the odometry did not see (ADR-0171).
    trans = max(v.get("placement_err_m", 0.0), v.get("published_placement_err_m", 0.0),
                v.get("unplaced_fused_err_m", 0.0), v.get("gap_fused_err_m", 0.0))
    rot = max(v.get("placement_rot_deg", 0.0), v.get("published_placement_rot_deg", 0.0),
              v.get("unplaced_fused_rot_deg", 0.0), v.get("gap_fused_rot_deg", 0.0))
    # Written so that a NaN counts as severe.
    if not trans <= SEVERE_TRANSLATION_M:
        return f"floor placed {trans:.1f} m off"
    if not rot <= SEVERE_ROTATION_DEG:
        return f"floor placed {rot:.0f} deg off"
    return ""


def rates(runs: list[dict]) -> dict[str, float]:
    by: dict[str, list[bool]] = defaultdict(list)
    for r in runs:
        by[r["scenario"]].append(bool(r.get("passed")))
    return {s: sum(p) / len(p) for s, p in by.items()}


def gate(runs: list[dict], baseline: dict[str, float] | None, known: dict[str, str]) -> tuple[list[str], list[str]]:
    """Returns (failures, notes). No baseline: the severity check alone."""
    now = rates(runs)
    failures = [f"{s}: {now.get(s, 0.0):.0%} < {r:.0%}" for s, r in sorted((baseline or {}).items())
                if now.get(s, 0.0) + 1e-9 < r]
    notes = []
    for r in runs:
        key, why = run_key(r), severity(r)
        if why and key not in known:
            failures.append(f"{key}: severe and not a known failure ({why})")
        elif not why and key in known:
            notes.append(f"{key}: listed as a known failure but no longer severe ({known[key]})")
    seen = {run_key(r) for r in runs}
    # Only for the scenarios that ran: a per-push run covers a few scenarios and seeds of the list.
    ran = {r["scenario"] for r in runs}
    notes += [f"{k}: listed as a known failure but not run" for k in sorted(known)
              if k not in seen and k.split(":")[0] in ran and baseline is not None]
    return failures, notes


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=Path, required=True, help="run_seeds.py's JSON lines")
    ap.add_argument("--baseline", type=Path, help="pass rate per scenario (omitted: no rate check)")
    ap.add_argument("--known", type=Path, required=True, help="known severe runs")
    a = ap.parse_args()
    known = json.loads(a.known.read_text()).get("runs", {})
    baseline = json.loads(a.baseline.read_text()) if a.baseline else None
    failures, notes = gate(load_runs(a.seeds), baseline, known)
    for n in notes:
        print(f"note: {n}")
    print("\n".join(failures) or "no scenario below its baseline and no unknown severe run")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
