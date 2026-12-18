"""scripts/check_before_push.sh checks the worktree a push is made from, in throwaway repositories."""
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
SCRIPT = REPO / "scripts" / "check_before_push.sh"

pytestmark = pytest.mark.skipif(shutil.which("git") is None or shutil.which("bash") is None,
                                reason="needs git and bash")


def git(cwd: Path, *args: str) -> str:
    env = {"GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@t", "GIT_COMMITTER_NAME": "t",
           "GIT_COMMITTER_EMAIL": "t@t", "HOME": str(cwd), "PATH": "/usr/bin:/bin"}
    return subprocess.run(["git", *args], cwd=cwd, env=env, check=True, capture_output=True, text=True).stdout


def where(out: str) -> dict[str, str]:
    return dict(line.split(": ", 1) for line in out.strip().splitlines())


@pytest.fixture
def checkouts(tmp_path: Path) -> tuple[Path, Path, Path]:
    """A repository whose main checkout holds the script, a second worktree of it, and a bare remote."""
    main, wt, remote = tmp_path / "main", tmp_path / "other", tmp_path / "remote.git"
    main.mkdir()
    git(main, "init", "-q", "-b", "main")
    (main / "scripts").mkdir()
    shutil.copy(SCRIPT, main / "scripts" / "check_before_push.sh")
    git(main, "add", ".")
    git(main, "commit", "-q", "-m", "init")
    git(main, "worktree", "add", "-q", "-b", "feature", str(wt))
    (wt / "only_here.cpp").write_text("int x;\n")
    git(wt, "add", ".")
    git(wt, "commit", "-q", "-m", "a file only this worktree has")
    git(tmp_path, "init", "-q", "--bare", str(remote))
    git(main, "remote", "add", "origin", str(remote))
    return main, wt, remote


def run_where(script: Path, cwd: Path) -> dict[str, str]:
    out = subprocess.run(["bash", str(script), "--where"], cwd=cwd, check=True, capture_output=True, text=True)
    return where(out.stdout)


def test_a_push_from_another_worktree_checks_that_worktree(checkouts: tuple[Path, Path, Path]) -> None:
    main, wt, _ = checkouts
    # The hook every worktree of the repository shares runs the main checkout's script, as --install-hook writes it.
    hook = Path(git(main, "rev-parse", "--path-format=absolute", "--git-path", "hooks").strip()) / "pre-push"
    report = main.parent / "where.txt"
    hook.parent.mkdir(parents=True, exist_ok=True)
    hook.write_text(f'#!/usr/bin/env bash\nexec "{main}/scripts/check_before_push.sh" --where > "{report}"\n')
    hook.chmod(0o755)
    git(wt, "push", "-q", "origin", "feature")
    assert where(report.read_text())["checkout"] == str(wt)
    git(main, "push", "-q", "origin", "main")
    assert where(report.read_text())["checkout"] == str(main)


def test_run_from_outside_the_repository_it_checks_the_checkout_that_holds_it(
        checkouts: tuple[Path, Path, Path], tmp_path: Path) -> None:
    main, wt, _ = checkouts
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    assert run_where(main / "scripts" / "check_before_push.sh", elsewhere)["checkout"] == str(main)
    assert run_where(main / "scripts" / "check_before_push.sh", wt)["checkout"] == str(wt)


def test_another_repository_is_never_checked(checkouts: tuple[Path, Path, Path], tmp_path: Path) -> None:
    main, _, _ = checkouts
    stranger = tmp_path / "stranger"
    stranger.mkdir()
    git(stranger, "init", "-q")
    assert run_where(main / "scripts" / "check_before_push.sh", stranger)["checkout"] == str(main)


def test_each_checkout_has_its_own_compile_database(checkouts: tuple[Path, Path, Path]) -> None:
    main, wt, _ = checkouts
    script = main / "scripts" / "check_before_push.sh"
    assert run_where(script, main)["compile database"] != run_where(script, wt)["compile database"]
