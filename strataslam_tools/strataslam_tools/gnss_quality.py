"""How far off a GNSS receiver is where the robot went (ADR-0231), from the fixes a map keeps (`gps.csv`, ADR-0191).

Two things tell it: the uncertainty the receiver gave each fix, and how far the fix was from where the map says the
antenna was. The first tells good places from bad ones but is short by a factor that depends on the receiver and the
place; the second is one sample, whose errors last about a minute. For each pose of the route, over the fixes within
`REACH` of it, the variance of each horizontal axis is the mean of

- the receiver's variance there, times how much larger the residuals of the whole map are than it says, and
- the residuals', each pass counting once: a robot parked for five minutes saw one error, not three hundred.

The error is Rayleigh's: `error` is its root mean square, `trust` the probability of it being under `within`. Where the
receiver was on and gave no position (indoors) the trust is 0 and the error infinite. Nothing is said away from the
route.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from scipy.spatial import cKDTree

from . import mapio

Array = NDArray[np.float64]

WITHIN = 2.0  # m: the error a fix is trusted to be under
REACH = 5.0  # m, in plan: how far from the route a fix, or a cell, is of the same place
PASS = 60.0  # s: fixes this far apart in time are of two passes; a receiver's errors last about as long
NO_FIX = 5.0  # s without a fix, or three times what they usually are apart: there was no signal
COLUMNS = ("stamp_ns", "x", "y", "z", "error_m", "trust")


@dataclass
class Route:
    """The poses of a floor's keyframes and revisits, in time order, and what a fix is worth at each."""
    stamp: Array  # ns
    xyz: Array  # m, in the floor's frame
    error: Array  # m: inf without signal, NaN when the fixes near do not tell
    trust: Array  # 0-1, of being within `within`; NaN likewise


def _sigma(g: dict[str, Array]) -> Array:
    """The receiver's standard deviation of a horizontal axis (m); NaN when it gave none."""
    v = (g["cov_ee"] + g["cov_nn"]) / 2.0
    return np.where((g["covariance_known"] > 0) & (v > 0), np.sqrt(np.maximum(v, 0.0)), np.nan)


def scale(fixes: list[dict[str, Array]]) -> float:
    """How many times larger the errors against the map are than the receiver says (1 when neither is known)."""
    r = np.concatenate([g["residual_horizontal_m"] / _sigma(g) for g in fixes] or [np.zeros(0)])
    r = r[np.isfinite(r)]
    # The median of a Rayleigh is 1.177 sigma. Never less than the receiver says: the map was fitted to the fixes.
    return max(1.0, float(np.median(r)) / 1.177) if len(r) else 1.0


def route(floor_dir: Path, k: float, period: float, within: float = WITHIN) -> Route:
    """`k` and `period` (s, between fixes) are the whole map's: `scale`, `usual_period`."""
    kf, rv = mapio.read_keyframes(floor_dir), mapio.read_revisits(floor_dir)
    poses = np.vstack([kf[:, [1, 3, 4, 5]], rv[:, [0, 2, 3, 4]]])
    poses = poses[np.argsort(poses[:, 0], kind="stable")]
    n = len(poses)
    var = np.full(n, np.nan)
    g = mapio.read_gnss(floor_dir)
    signal = np.zeros(n, dtype=bool)
    if g is not None and len(g["stamp_ns"]):
        t = np.sort(g["stamp_ns"])
        i = np.clip(np.searchsorted(t, poses[:, 0]), 1, max(1, len(t) - 1))
        gap = np.minimum(np.abs(poses[:, 0] - t[i - 1]), np.abs(poses[:, 0] - t[np.minimum(i, len(t) - 1)])) * 1e-9
        signal = gap <= max(NO_FIX, 3.0 * period)
        said = (k * _sigma(g)) ** 2
        seen = g["residual_horizontal_m"] ** 2 / 2.0  # of each axis
        near = cKDTree(np.column_stack([g["x"], g["y"]])).query_ball_point(poses[:, 1:3], REACH)
        for j, ids in enumerate(near):
            at = np.array(sorted(ids, key=lambda q: g["stamp_ns"][q]), dtype=np.int64)
            if not len(at):
                continue
            passes = np.split(at, np.flatnonzero(np.diff(g["stamp_ns"][at]) * 1e-9 > PASS) + 1)
            seen_in = [np.nanmean(seen[p]) for p in passes if np.isfinite(seen[p]).any()]
            says = said[at][np.isfinite(said[at])]
            parts = ([float(np.mean(says))] if len(says) else []) + seen_in
            if parts:
                var[j] = float(np.mean(parts))
    none = ~signal  # whatever the fixes near say: they may be through a wall
    with np.errstate(divide="ignore"):
        error = np.where(none, np.inf, np.sqrt(2.0 * var))
        trust = np.where(none, 0.0, 1.0 - np.exp(-(within**2) / (2.0 * var)))
    return Route(poses[:, 0], poses[:, 1:4], error, trust)


def usual_period(fixes: list[dict[str, Array]]) -> float:
    """s between one fix and the next."""
    d = np.concatenate([np.diff(np.sort(g["stamp_ns"])) for g in fixes if len(g["stamp_ns"]) > 1] or [np.zeros(0)])
    return float(np.median(d)) * 1e-9 if len(d) else 0.0


def of_map(root: Path, within: float = WITHIN) -> dict[int, Route]:
    """Each floor's route. Empty for a map without fixes."""
    dirs = {int(f["id"]): root / f["dir"] for f in mapio.read_manifest(root)["floors"]}
    fixes = [g for g in map(mapio.read_gnss, dirs.values()) if g is not None and len(g["stamp_ns"])]
    if not fixes:
        return {}
    k, period = scale(fixes), usual_period(fixes)
    return {fid: route(d, k, period, within) for fid, d in dirs.items()}


def on_cells(r: Route, xy: Array) -> tuple[Array, Array]:
    """The error and trust at each of `xy` (N x 2): the nearest pose's, NaN farther than `REACH` from the route."""
    error, trust = np.full(len(xy), np.nan), np.full(len(xy), np.nan)
    if len(r.xyz):
        d, i = cKDTree(r.xyz[:, :2]).query(xy, distance_upper_bound=REACH)
        ok = np.isfinite(d)
        error[ok], trust[ok] = r.error[i[ok]], r.trust[i[ok]]
    return error, trust


def write_route(r: Route, path: Path) -> None:
    with open(path, "w") as f:
        f.write(",".join(COLUMNS) + "\n")
        f.writelines(f"{int(t)},{p[0]:.3f},{p[1]:.3f},{p[2]:.3f},"
                    + ("" if np.isnan(e) else f"{e:.2f}") + "," + ("" if np.isnan(q) else f"{q:.3f}") + "\n" for t, p, e, q in zip(r.stamp, r.xyz, r.error, r.trust, strict=True))
