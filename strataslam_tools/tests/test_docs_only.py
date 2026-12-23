"""Tests for scripts/docs_only.py and for how the workflows use it."""
import importlib.util
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
SCRIPT = REPO / "scripts" / "docs_only.py"
WORKFLOWS = REPO / ".github" / "workflows"
spec = importlib.util.spec_from_file_location("docs_only", SCRIPT)
assert spec and spec.loader
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


@pytest.mark.parametrize(("paths", "expected"), [
    (["docs/index.md", "docs/media/floors.png", "mkdocs.yml", "site_hooks/repo_links.py", "CHANGELOG.md"], True),
    (["docs/index.md", "strataslam_core/src/slam_system.cpp"], False),
    (["docs/known_failures.json"], False),
    (["THIRD_PARTY.md"], False),
    ([".github/workflows/core.yml"], False),
    (["strataslam_ros/profiles/ground_lidar.yaml"], False),
    (["strataslam_core/docs/x.md"], False),
    ([], False),
    (["", "\n"], False),
])
def test_only_documentation_counts(paths: list[str], expected: bool) -> None:
    assert mod.docs_only(paths) is expected


def test_the_script_prints_the_output() -> None:
    def out(files: str) -> str:
        return subprocess.run([sys.executable, str(SCRIPT)], input=files, capture_output=True, text=True, check=True).stdout

    assert out("docs/faq.md\nREADME.md\n") == "docs_only=true\n"
    assert out("docs/faq.md\nscripts/run_seeds.py\n") == "docs_only=false\n"
    assert out("") == "docs_only=false\n"


def test_a_failed_look_at_the_changes_runs_everything() -> None:
    """GitHub counts a skipped required check as passed: only docs_only == 'true' may skip, never a `changes` job that
    failed (its output is then empty)."""
    core = yaml.safe_load((WORKFLOWS / "core.yml").read_text())["jobs"]
    lint = yaml.safe_load((WORKFLOWS / "lint.yml").read_text())["jobs"]
    condition = "${{ !cancelled() && needs.changes.outputs.docs_only != 'true' }}"
    for job in (core["build-test"], core["coverage"], core["sanitizers"], lint["lint-cpp"]):
        assert job["needs"] == "changes"
        assert job["if"] == condition
    for job in (core["seeds"], core["tools"]):  # the default condition would skip them when `changes`, two jobs up, fails
        assert job["if"] == "${{ !cancelled() && needs.build-test.result == 'success' }}"
    ros = yaml.safe_load((WORKFLOWS / "ros.yml").read_text())["jobs"]["build-test"]
    assert ros["if"] == "${{ !cancelled() }}"  # the job itself always runs, so that its check is reported
    assert all(s["if"] == "${{ needs.changes.outputs.docs_only != 'true' }}" for s in ros["steps"])
