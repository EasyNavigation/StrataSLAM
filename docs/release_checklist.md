# Release checklist

What was verified in the development environment is in [results.md](results.md), [scenarios.md](scenarios.md) and
[benchmarks.md](benchmarks.md). These steps need accounts and services outside the repository and are
the maintainer's:

- [ ] Let the CI pass on the release commit (`core`, `lint`, `ros`, `ros-jazzy`, `ros-lyrical`).
- [ ] Decide the version (the `[Unreleased]` section of `CHANGELOG.md`), move it to a dated section, and create a
      signed tag (`git tag -s vX.Y.Z`).
- [ ] Publish the GitHub release: Zenodo, connected to the repository, archives it under the concept DOI of
      `CITATION.cff` and the README (10.5281/zenodo.24682464), which needs no change.
- [ ] Run the nightly workflow once (`workflow_dispatch`) on the release commit: `scripts/make_results.sh`
      regenerates `docs/results.md` and `docs/scenarios.md`; commit them, and add the release's rows to
      [benchmarks.md](benchmarks.md) (TUM, KITTI and the microbenchmarks from `results.md`, coverage and test count
      from the CI).
- [ ] [known_failures.json](known_failures.json) is empty: no release ships a known severe failure (ADR-0153). Prune
      it first: the nightly's gate prints the listed runs that are no longer severe or were not run.
- [ ] Decide the open items marked `TODO(decision)`: the D435i preset's nominal IMU noise (ADR-0006). (The project
      license is Apache-2.0 and the licences of the dependencies are decided: ADR-0051; the code style is applied
      and checked: ADR-0055.)
