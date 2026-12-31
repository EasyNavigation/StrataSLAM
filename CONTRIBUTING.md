# Contributing to StrataSLAM

Contributions are welcome: bug reports, fixes, sensors, profiles, documentation. This page says what a pull request
needs before it can be merged.

For anything larger than a small fix, open an issue first and describe the change. It saves you work if the change
does not fit the project.

## What a pull request needs

A pull request is merged only when all three are true:

1. **Every commit is signed off.** See [licence and sign-off](#licence-and-sign-off) below.
2. **Every CI check is green.** A red check means the pull request is not ready; its log says what to change.
3. **The maintainer has reviewed it.**

On your first pull request, the maintainer has to approve the CI run before it starts. Until then the checks show
"waiting for approval". You do not need to do anything.

## Licence and sign-off

StrataSLAM is licensed under [Apache-2.0](LICENSE). Any contribution you make to this repository is under that
licence, as its section 5 says:

> Unless You explicitly state otherwise, any Contribution intentionally submitted for inclusion in the Work by You to
> the Licensor shall be under the terms and conditions of this License, without any additional terms or conditions.

You keep the copyright of what you contribute.

Every commit must be signed off. The sign-off certifies that you have the right to submit the code under the project's
licence, as the [Developer Certificate of Origin](https://developercertificate.org/) (DCO) states. It is a line at the
end of the commit message, with your real name and an email address of yours:

```text
Signed-off-by: Your Name <you@example.com>
```

Git adds it for you with `-s`:

```bash
git commit -s -m "Fix the height of the first keyframe"
```

If you forgot it, add it and push again:

```bash
git commit --amend -s --no-edit && git push --force-with-lease   # the last commit
git rebase --signoff main && git push --force-with-lease         # every commit of the branch
```

The `DCO` check of the pull request fails while a commit has no sign-off, and it lists which ones.

## The CI checks and how to run them yourself

Every pull request runs the checks below. All of them are required but `seeds` and
`build`, which say what to look at. Run them before you push: the quick ones take
seconds, and `scripts/check_before_push.sh` runs them together.

A branch without a pull request is not checked. To see the checks before your work is ready, open the pull request as a
draft.

| Check | What it requires | Run it locally |
| --- | --- | --- |
| `DCO` | every commit has a `Signed-off-by` line | `git log main..HEAD` shows the line in each message |
| `format-cpp` | C++ formatted as `.clang-format` says (clang-format 18) | `git ls-files -z '*.cpp' '*.hpp' \| xargs -0 clang-format-18 -i` |
| `lint-cpp` | no clang-tidy warning in the core (`.clang-tidy`) | `scripts/check_before_push.sh` |
| `lint-python` | `ruff` and `mypy` clean | `ruff check . && (cd strataslam_tools && mypy strataslam_tools)` |
| `docs` | every relative link in the Markdown pages resolves | `python3 scripts/check_links.py` |
| `license-audit` | every dependency is listed in [THIRD_PARTY.md](THIRD_PARTY.md) | `python3 scripts/license_audit.py` |
| `build-test` | the core builds; unit tests and scenarios S01-S17 pass | `ctest --test-dir build --output-on-failure -j4` |
| `tools` | the Python tests pass | `pytest strataslam_tools/tests` |
| `sanitizers` | the same tests under ASan and UBSan | build with `-DSTRATASLAM_ENABLE_SANITIZERS=ON`, then `ctest` |
| `coverage` | coverage stays above the thresholds | build with `-DSTRATASLAM_ENABLE_COVERAGE=ON`, `ctest`, then `scripts/check_coverage.py` |
| `seeds` | no severe failure in five seeds of the multi-floor scenarios | `python3 scripts/run_seeds.py --runner build/strataslam_sim/strataslam_scenario_runner --seeds 1001-1005 --scenarios S05,S06,S11,S15,S17 --out seeds.jsonl`, then `python3 scripts/seed_gate.py --seeds seeds.jsonl --known docs/known_failures.json` |
| `build` | the documentation site builds without a warning | `pip install -r docs/requirements.txt && mkdocs build --strict` |
| `ros / jazzy`, `ros / lyrical` | the ROS 2 packages build and their tests pass on both distributions | `colcon build && colcon test` |

The full commands, with the build steps, are in the [README](README.md#build-and-test). The slow checks (`coverage`,
`lint-cpp`, `sanitizers`) can take over an hour on the CI.

A pull request that only changes documentation (`docs/` but its JSON files, `mkdocs.yml`, `site_hooks/`, the README, this
page and the changelog) skips the builds and the C++ checks, so it is done in minutes.

When a check fails, open it from the pull request and read the last lines of its log: they name the file, the test or
the rule. Fix it and push again to the same branch. The checks run again on their own.

## What we ask of a change

- **A test for every change of behaviour.** New code comes with a test that fails without it. Coverage must not drop.
- **General solutions.** A fix that only works for one dataset, one robot or one sequence is not merged.
- **Documentation with the code.** If the change alters what a user sees, update the page under `docs/user/` and add
  an entry to [CHANGELOG.md](CHANGELOG.md) under "Unreleased". A design decision goes in
  [docs/decisions.md](docs/decisions.md) as a new ADR. Title it `ADR-XXXX`: the maintainer gives it the next free
  number when merging, so two pull requests open at the same time never take the same one. Under the title, write
  `Status: Proposed` and `Proposed by: <your GitHub login> (PR #<n>)`; the status becomes `Accepted` when the code
  lands.
- **AI assistants are allowed; you answer for every line.** Say in the pull request's description that you used one
  and for what. Check every identifier, file and ADR it cites against the repository before you submit: a confident
  reference to something that does not exist costs the reviewer more than a gap. Commits carry your sign-off only,
  without a tool's `Co-Authored-By` or "Generated with" lines.
- **A new dependency goes in [THIRD_PARTY.md](THIRD_PARTY.md)** with its licence. That page lists the licences that
  are allowed. GPL, AGPL and non-commercial licences are not.
- **English** in code, comments, commit messages and documentation. The site is in Spanish too (`docs/**/*.es.md`): you
  need not touch it. Until the translation follows, the Spanish page says that the English one has changed; if you do
  translate it, `scripts/check_translations.py --mark <page>` says so.
- **Small pull requests.** One change per pull request is reviewed faster than several together.

## Reporting a bug

Open an issue with the StrataSLAM version, the ROS 2 distribution, the profile you used and the node's log. If you can
share a short recording that shows the problem, say so in the issue.
