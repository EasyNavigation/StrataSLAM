#!/usr/bin/env python3
"""Whether a change is documentation only, so that the CI skips the builds and tests that it cannot affect.

Usage: git diff --name-only --no-renames <base> <head> | docs_only.py

Prints `docs_only=true` or `docs_only=false`, a GitHub Actions output. Documentation: docs/ (but its JSON files, which
the seed gate and the nightly read), the site's configuration (mkdocs.yml, site_hooks/) and the README, CONTRIBUTING and
CHANGELOG. Anything else is not, THIRD_PARTY.md included: build-test checks the libraries the core loads against it. An
empty list is not either: with nothing known to have changed, everything runs.
"""
import sys
from collections.abc import Iterable

FILES = {"README.md", "CONTRIBUTING.md", "CHANGELOG.md", "mkdocs.yml"}


def is_doc(path: str) -> bool:
    return path in FILES or path.startswith("site_hooks/") or (path.startswith("docs/") and not path.endswith(".json"))


def docs_only(paths: Iterable[str]) -> bool:
    paths = [p.strip() for p in paths if p.strip()]
    return bool(paths) and all(is_doc(p) for p in paths)


if __name__ == "__main__":
    print(f"docs_only={str(docs_only(sys.stdin)).lower()}")
