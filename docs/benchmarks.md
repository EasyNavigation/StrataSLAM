# Benchmarks and sanity runs

Recorded per release. Real-data runs do not block CI (nightly or manual).

TUM RGB-D and KITTI are here as regression checks of the generic pipeline (visual odometry, LiDAR SLAM with loop
closure): small enough for the nightly, which compares them with `real_data_baseline.json`. They do not evaluate the
floor handling. The multi-floor evaluation (public datasets and our own recordings, hours of runs and tens of GB) is
in [StrataSLAM_experiments](https://github.com/jmguerreroh/StrataSLAM_experiments).

## TUM RGB-D (visual frontend, ORB 1000 features, local-map tracking, no loop closure)

`strataslam_tum_run <sequence> out.tum` — ATE RMSE after SE(3) alignment.

| Sequence | Frames tracked | ATE RMSE | ATE max | Version | Date |
| --- | --- | --- | --- | --- | --- |
| fr1/xyz | 798 / 798 | 0.0143 m | 0.0551 m | 0.5.1 (49758f5, `make_results.sh`) | 2026-12-04 |
| fr2/xyz | 3669 / 3669 | 0.0152 m | 0.0326 m | 0.5.1 (49758f5, `make_results.sh`) | 2026-12-04 |
| fr1/xyz | 798 / 798 | 0.0143 m | 0.0551 m | 0.10.0 (54379e5, nightly) | 2026-12-20 |
| fr2/xyz | 3669 / 3669 | 0.0152 m | 0.0326 m | 0.10.0 (54379e5, nightly) | 2026-12-20 |
| fr1/xyz | 798 / 798 | 0.0143 m | 0.0551 m | 1.0.0 (6bdd1e3, nightly) | 2026-12-23 |
| fr2/xyz | 3669 / 3669 | 0.0152 m | 0.0326 m | 1.0.0 (6bdd1e3, nightly) | 2026-12-23 |

A rise above 10 % relative to the previous release is a regression.

## KITTI raw (full LiDAR pipeline: odometry, Scan Context loop closure, backend)

`strataslam_kitti_run <drive_sync> <calib_dir> out` — ATE RMSE of the optimized keyframes after SE(3) alignment
against the OXTS GPS/INS solution. KITTI is CC BY-NC-SA 3.0: used for evaluation, never redistributed.

| Drive | Length | Scans | ATE RMSE | ATE max | Loops | Time per scan | Version | Date |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 2011_09_30_drive_0027 (odometry 07) | 692 m | 1106 | 0.40 m | 0.76 m | 1 | 61 ms (1 thread) | 0.5.1 (49758f5, `make_results.sh`) | 2026-12-04 |
| 2011_09_30_drive_0027 (odometry 07) | 692 m | 1106 | 0.40 m | 0.76 m | 1 | 63 ms (1 thread) | 0.10.0 (54379e5, nightly) | 2026-12-20 |
| 2011_09_30_drive_0027 (odometry 07) | 692 m | 1106 | 0.41 m | 0.78 m | 1 | 59 ms (1 thread; 80 ms on the nightly's slower machine) | 1.0.0 (6bdd1e3) | 2026-12-23 |

Until 2026-11-05 no loop closure was accepted at the revisit near the end of the drive. Since the LiDAR loop gate of
ADR-0057 (the GICP residual judged against the scan's own registration) one is, and the ATE halves; Scan Context is
still configured for buildings (50 m range), not tuned for this drive.

## Performance budgets (Google Benchmark, `strataslam_benchmarks`)

Host: 20-thread x86-64 @ up to 5.2 GHz, Release build, CPU scaling enabled (timings noisy).
Not measured on Jetson-class hardware (not available here).

| Benchmark | 1.0.0, this host | 1.0.0, the nightly's machine (GitHub) | Budget |
|---|---|---|---|
| ORB extraction, 640×480, 783 features | 13.9 ms | 18.4 ms | ≤ 33 ms |
| Visual tracking (simulated RGB-D, per frame) | 0.59 ms | 0.92 ms | — |
| LiDAR frontend (64 beams, GICP, per scan) | 4.1 ms | 8.5 ms | ≤ 50 ms |
| iSAM2 update (per keyframe, 400-keyframe chain) | 0.032 ms | 0.054 ms | ≤ 20 ms |

The ORB benchmark warms OpenCV up outside the timed loop: the first call in a process costs about 2 s
(initialisation of its backends), which a single measured iteration reported once as the cost of an extraction.

The iSAM2 figure is for a mostly sequential graph with sparse loops; graphs with dense loop
closures cost more (relinearisation), see the S01–S17 reports for end-to-end runtimes.
The tracking number uses simulated feature-level frames (descriptor matching and PnP, no
image processing), so it is a lower bound for real images.

What these microbenchmarks do not show (audit AUD-048, 2026-11-04): the ORB input is a synthetic 640x480 image, the
LiDAR one a 64 x 360 simulated scan registered with 4 threads, and the iSAM2 chain has no loop closures. On real data
the LiDAR frontend is slower: the KITTI drive above (64 beams, about 120 000 points per scan) takes 59 ms per scan
with one thread, over the 50 ms budget, which real 64-beam scans meet only with several threads.

## Quality gates

Measured by the CI on every push (`.github/workflows/core.yml` and `lint.yml`); the figures are those of 1.0.0
(2026-12-23).

- Line coverage of `strataslam_core` (gcovr, `scripts/check_coverage.py`, job `coverage`): geometry 97.1 %,
  backend/factors 96.1 %, floors 92.9 %, config 96.9 %, overall 94.0 % (gates: 85 % per module, 65 % overall).
- All 585 core tests pass under ASan + UBSan (`-DSTRATASLAM_ENABLE_SANITIZERS=ON`, job `sanitizers`), with no
  sanitizer report.
- clang-tidy (`.clang-tidy`, job `lint-cpp`): no warning on `strataslam_core/src`.
