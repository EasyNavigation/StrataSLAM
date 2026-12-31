# Benchmarks and sanity runs

The figures of StrataSLAM **1.5.0** (2026-12-31).
Those of an earlier version are in this page [at its tag](https://github.com/EasyNavigation/StrataSLAM/tags).

TUM RGB-D and KITTI are here as regression checks of the generic pipeline (visual odometry, LiDAR SLAM with loop
closure): small enough for the nightly, which compares them with `real_data_baseline.json`. They do not evaluate the
floor handling. The multi-floor evaluation (public datasets and our own recordings, hours of runs and tens of GB) is
in [StrataSLAM_experiments](https://github.com/jmguerreroh/StrataSLAM_experiments).

## TUM RGB-D (visual frontend, ORB 1000 features, local-map tracking, no loop closure)

`strataslam_tum_run <sequence> out.tum` — ATE RMSE after SE(3) alignment.

| Sequence | Frames tracked | ATE RMSE | ATE max |
| --- | --- | --- | --- |
| fr1/xyz | 798 / 798 | 0.0133 m | 0.0518 m |
| fr2/xyz | 3669 / 3669 | 0.0159 m | 0.0350 m |

A rise above 10 % relative to the previous release is a regression; the nightly fails on it.

## KITTI raw (full LiDAR pipeline: odometry, Scan Context loop closure, backend)

`strataslam_kitti_run <drive_sync> <calib_dir> out` — ATE RMSE of the optimized keyframes after SE(3) alignment
against the OXTS GPS/INS solution. KITTI is CC BY-NC-SA 3.0: used for evaluation, never redistributed.

| Drive | Length | Scans | ATE RMSE | ATE max | Loops | Time per scan |
| --- | --- | --- | --- | --- | --- | --- |
| 2011_09_30_drive_0027 (odometry 07) | 692 m | 1106 | 0.41 m | 0.78 m | 1 | 57 ms (1 thread; 67 ms on the nightly's slower machine) |

The loop closure is the revisit near the end of the drive. Scan Context is configured for buildings (50 m range), not
tuned for this drive. The time per scan was 54 ms in 1.3.1 and 74 in 1.3.2: the drive runs as a hand-held rig, whose
keyframes also measure the floor's slope against its walls (ADR-0248), about 9 ms each with 64 beams since ADR-0256.

## Performance budgets (Google Benchmark, `strataslam_benchmarks`)

Host: 20-thread x86-64 @ up to 5.2 GHz, Release build, CPU scaling enabled (timings noisy).
Not measured on Jetson-class hardware (not available here).

| Benchmark | This host | The nightly's machine (GitHub) | Budget |
|---|---|---|---|
| ORB extraction, 640×480, 783 features | 13.5 ms | 15.1 ms | ≤ 33 ms |
| Visual tracking (simulated RGB-D, per frame) | 0.44 ms | 0.58 ms | — |
| LiDAR frontend (64 beams, GICP, per scan) | 4.0 ms | 5.7 ms | ≤ 50 ms |
| iSAM2 update (per keyframe, 400-keyframe chain) | 0.034 ms | 0.030 ms | ≤ 20 ms |

The ORB benchmark warms OpenCV up outside the timed loop: the first call in a process costs about 2 s
(initialisation of its backends), which a single measured iteration reported once as the cost of an extraction.

The iSAM2 figure is for a chain without loop closures; graphs with dense loop
closures cost more (relinearisation), see the S01–S17 reports for end-to-end runtimes.
The tracking number uses simulated feature-level frames (descriptor matching and PnP, no
image processing), so it is a lower bound for real images.

What these microbenchmarks do not show: the ORB input is a synthetic 640x480 image, the
LiDAR one a 64 x 360 simulated scan registered with 4 threads, and the iSAM2 chain has no loop closures. On real data
the LiDAR frontend is slower: the KITTI drive above (64 beams, about 120 000 points per scan) takes 57 ms per scan
with one thread, over the 50 ms budget, which real 64-beam scans meet only with several threads.

## Quality gates

Measured by the CI (`.github/workflows/core.yml` and `lint.yml`).

- Line coverage of `strataslam_core` (gcovr, `scripts/check_coverage.py`, job `coverage`): geometry 97.6 %,
  backend/factors 94.7 %, floors 94.3 %, config 97.4 %, overall 94.5 % (gates: 85 % in
  each of these four, 80 % in every source file, 90 % overall).
- All 744 core tests pass under ASan + UBSan (`-DSTRATASLAM_ENABLE_SANITIZERS=ON`, job `sanitizers`), with no
  sanitizer report.
- clang-tidy (`.clang-tidy`, job `lint-cpp`): no warning on `strataslam_core/src`.
