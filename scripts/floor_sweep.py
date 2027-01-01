#!/usr/bin/env python3
"""Floors under varied conditions, this build against the published one.

    scripts/floor_sweep.py --new build/strataslam_sim/strataslam_floor_sweep \\
        [--old <the same tool built with the published version>] [--seeds 1-3] [--jobs 6] [--group NAME]...

The scenarios keep fixed what buildings and sensors vary: a cabin always at 1 m/s, sensors that never
stop half-way. Each case here is run with several seeds and judged against the truth. A change is not
published if a run gets worse than the published version's, from good to worse in this order:

    OK           every level a floor of its own, at its height (0.5 m)
    SPLIT        a level twice, its second floor's height said to be unknown
    HEIGHT       a height taken as known is over 0.5 m off; SUNK: so are keyframes within a floor
    FALSE_FLOOR  a level twice, both heights as if measured; MISSING: a level in no floor
    MERGED       keyframes of two levels in one floor, or loops between levels
"""

import argparse
import concurrent.futures
import json
import os
import subprocess
import sys

RANK = {
    "OK": 0,
    "SPLIT": 1,
    "HEIGHT": 2,
    "SUNK": 2,
    "FALSE_FLOOR": 3,
    "MISSING": 3,
    "MERGED": 4,
    "CRASH": 5,
}


def cases():
    """(group, arguments) of every case."""
    c = []

    def add(group, *args):
        c.append((group, " ".join(args)))

    # A cabin the IMU alone measures, from a crawl to fast, gentle and abrupt.
    for v in (0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.5, 0.7, 1.0, 1.6):
        add("cabin", "kind=elev sensors=cam,imu", f"espeed={v}")
    for v, a in ((0.5, 0.2), (1.0, 0.2), (1.0, 1.0), (0.5, 1.0), (0.3, 1.0)):
        add("cabin", "kind=elev sensors=cam,imu", f"espeed={v} eaccel={a}")
    for v in (0.2, 0.3, 0.5, 1.0):
        add("cabin", "kind=elev sensors=lidar,imu", f"espeed={v}")
    for h in (2.5, 3.6, 4.5):
        add("cabin", "kind=elev sensors=cam,imu", f"H={h} prior=none")
    # Stairs the odometry does not see.
    for s in ("cam,imu", "lidar,imu", "cam", "lidar", "cam,baro"):
        add("dark_stairs", f"kind=stairs sensors={s} dark=0:1")
    for s in ("cam,imu", "lidar,imu"):
        add("dark_stairs", f"kind=stairs sensors={s} dark=-4:2")
        add("dark_stairs", f"kind=stairs sensors={s} dark=0:0 speed=0.6")
    for s in ("lidar,imu", "lidar", "cam", "cam,imu"):
        add("dark_stairs", f"kind=updown sensors={s} at=1 dark=-1:1")
        add("dark_stairs", f"kind=updown sensors={s} at=2 dark=-1:1")
    # Blind on a floor: no floor change, and none must come out of it.
    for s in ("cam,imu", "lidar,imu", "cam,baro"):
        for d in (3, 7, 10, 15, 25):
            add("dark_floor", f"kind=flat sensors={s} dark=@40:{40 + d}")
    add("dark_floor", "kind=stairs sensors=cam,imu dark=@40:50")
    add("dark_floor", "kind=stairs sensors=lidar,imu dark=@40:50")
    for s in ("cam", "lidar"):
        add("dark_floor", f"kind=flat sensors={s} dark=@40:50")
    # An IMU that stops, freezes, sends rubbish or changes its clock, about a ride.
    for d in (1, 2, 3, 4, 6, 10):
        add("imu_fault", f"kind=elev sensors=cam,imu imu_gap=+0:{d}")
    for d in (2, 4):
        add("imu_fault", f"kind=elev sensors=cam,imu imu_freeze=+1:{d}")
        add("imu_fault", f"kind=elev sensors=cam,imu imu_gap=+3:{d}")
    add("imu_fault", "kind=elev sensors=cam,imu imu_nan=-20:10")
    add("imu_fault", "kind=elev sensors=cam,imu imu_gap=-20:10")
    for by in (15, 1000):
        add("imu_fault", f"kind=elev sensors=cam,imu imu_back=20:{by}")
        add("imu_fault", f"kind=elev sensors=cam,imu all_back=20:{by}")
    # A barometer that stops, freezes or sends rubbish.
    add("baro_fault", "kind=stairs sensors=cam,baro baro_freeze=-60:200")
    add("baro_fault", "kind=stairs sensors=lidar,baro baro_freeze=-60:200")
    add("baro_fault", "kind=stairs sensors=cam,baro baro_freeze=-5:20")
    for k in ("baro_gap", "baro_nan"):
        add("baro_fault", f"kind=elev sensors=cam,baro {k}=-20:200")
        add("baro_fault", f"kind=elev sensors=cam,baro {k}=-50:10")
        add("baro_fault", f"kind=elev sensors=cam,imu,baro {k}=-20:10")
        add("baro_fault", f"kind=stairs sensors=cam,baro {k}=-20:10")
    add("baro_fault", "kind=flat sensors=cam,baro baro_gap=@40:80")
    # Nothing wrong: what works and has to go on working.
    for s in ("cam", "cam,imu", "cam,baro", "lidar,imu", "lidar,baro", "cam,imu,baro"):
        add("plain", f"kind=stairs sensors={s}")
    for s in ("cam,baro", "cam,imu,baro", "lidar,imu,baro"):
        add("plain", f"kind=elev sensors={s}")
        add("plain", f"kind=elev sensors={s} espeed=0.3")
    for s in ("cam", "cam,imu", "cam,baro", "lidar,baro"):
        add("plain", f"kind=ramp sensors={s}")
    add("plain", "kind=updown sensors=lidar,imu")
    add("plain", "kind=updown sensors=cam,baro")
    add("plain", "kind=elev sensors=cam same=0")
    add("plain", "kind=elev sensors=cam")
    for s in ("lidar,imu,baro", "lidar,baro", "cam,baro"):
        add("plain", f"kind=flat sensors={s} laps=5 beams=16")
    # A drone that hovers and climbs through a hall, and its camera lost about the take-off.
    for s in ("cam", "cam,imu", "cam,imu,baro", "lidar,imu"):
        add("flight", f"kind=fly sensors={s}")
    for hover in (2, 6):
        for a in (-4, -2.5, -2, -1, 0, 2):
            add("flight", f"kind=fly sensors=cam,imu hover={hover} dark=+{a}:2.3")
    for a in (-2, 0):
        add("flight", f"kind=fly sensors=lidar,imu dark=+{a}:2.3")
        add("flight", f"kind=fly sensors=cam dark=+{a}:2.3")
        add("flight", f"kind=fly sensors=cam,imu at=1 dark=+{a}:2.3")
    return c


def run(job):
    binary, args, seed = job
    env = dict(os.environ, OMP_NUM_THREADS="2")
    try:
        p = subprocess.run(
            [binary, *args.split(), f"seed={seed}"],
            capture_output=True,
            text=True,
            env=env,
            timeout=900,
            check=True,
        )
        return json.loads(p.stdout.strip().splitlines()[-1])
    except (subprocess.SubprocessError, ValueError, IndexError) as e:
        return {"verdict": "CRASH", "error": str(e)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--new", required=True, help="strataslam_floor_sweep of this build")
    ap.add_argument("--old", help="the same of the published version")
    ap.add_argument("--old-results", help="what --out wrote for the published version, not to run it again")
    ap.add_argument("--seeds", default="1-3")
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--group", action="append", help="only these groups of cases")
    ap.add_argument("--out", help="write every run's result here (JSON)")
    a = ap.parse_args()
    lo, _, hi = a.seeds.partition("-")
    seeds = range(int(lo), int(hi or lo) + 1)
    todo = [(g, args) for g, args in cases() if not a.group or g in a.group]
    keys = [(args, s) for _, args in todo for s in seeds]
    with concurrent.futures.ThreadPoolExecutor(a.jobs) as pool:
        new = dict(zip(keys, pool.map(run, [(a.new, *k) for k in keys])))
        old = {}
        if a.old:
            old = dict(zip(keys, pool.map(run, [(a.old, *k) for k in keys])))
        elif a.old_results:
            with open(a.old_results) as f:
                old = {(r["args"], r["seed"]): r for r in json.load(f)}
    if a.out:
        with open(a.out, "w") as f:
            json.dump([{"args": k[0], "seed": k[1], **v} for k, v in new.items()], f, indent=1)
    better = worse = 0
    print("| | Case | Published | This build |\n|---|---|---|---|")
    for g, args in todo:
        n = [new[args, s]["verdict"] for s in seeds]
        o = [old[args, s]["verdict"] if (args, s) in old else "-" for s in seeds]
        up = sum(RANK[x] < RANK[y] for x, y in zip(n, o) if y != "-")
        down = sum(RANK[x] > RANK[y] for x, y in zip(n, o) if y != "-")
        better, worse = better + up, worse + down
        mark = " WORSE" if down else " better" if up else ""
        print(f"| {g}{mark} | `{args}` | {' '.join(o)} | {' '.join(n)} |")
    bad = sum(RANK[v["verdict"]] >= RANK["HEIGHT"] for v in new.values())
    print(f"\n{len(new)} runs, {bad} wrong without saying so; {better} better and {worse} worse than published")
    return 1 if worse else 0


if __name__ == "__main__":
    sys.exit(main())
