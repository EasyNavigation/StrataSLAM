"""Traversability of a map's floors (ADR-0194): layers that say what the ground is like, for any robot, and the costmap
a given robot makes of them.

The layers of a floor, in cells of `resolution` m of the floor's frame, from its `floor_cloud.pcd`, its keyframes and
its occupancy grid (`occupancy.pgm`, ADR-0193):

- `ground_height` (m): the ground's height in the cell, the low points near where the robot's base puts the ground
  (the keyframes' heights and how far below the base the ground was under them), as the keyframes that passed nearest
  saw it and at the mean height of the passes over it (they disagree by some cm, up to 0.2 m); NaN where no ground
  was seen.
- `step` (m): the largest difference of the ground's height to a neighbouring cell (a kerb, a stair's edge).
- `slope` (deg) and `roughness` (m): the plane fitted to the ground around the cell (`window` m), its tilt and the
  spread of the ground about it.
- `clearance` (m): from the ground (or where it should be) up to the lowest thing more than `ground_window` above it
  (a table; a wall: `ground_window`, so what starts within 0.1 m of it is lethal to the lowest robot too); inf where nothing above was seen. Lower things are the ground's: a step.
- `no_ground` (0/1): openings seen down into: cells with no ground where the rays to points well below the ground's
  height crossed it (a stairwell, an atrium's well, a stair going down, a dock). Not the cells the points are in:
  through an opening a LiDAR sees the level below under the floor around it too. Not where rays crossed it on
  ground: a polished floor bounces them (its mirror image of the hall) and glass lets them through. Never within
  0.3 m of the route: the robot stood there.
- `driven` (m): how far the cell is from where the robot went (its keyframes and the route driven again).
- `transient` (0-1): in the occupancy grid, the share of hits of a cell seen through more often than hit (something
  that moved: a person, a door); 0 where nothing was or it stayed.
- `observed_free` (0/1): the occupancy grid's free cells (rays crossed them, nothing hit): most of a floor, whose
  ground a LiDAR sees only near itself.

`costmap()` turns them into nav2's map for a robot: lethal where its limits are passed (a step, a slope, a rough patch,
too little clearance, no ground), free where the ground is known and within them, unknown elsewhere.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from numpy.typing import NDArray

from . import mapio
from .grid import FREE_THRESH, MAX_HEIGHT, MIN_HEIGHT, OCCUPIED_THRESH

Array = NDArray[np.float64]
Occupancy = tuple[NDArray[np.uint8], dict[str, Any]]  # an occupancy grid's pixels and YAML

LAYERS = ("ground_height", "step", "slope", "roughness", "clearance", "no_ground", "driven", "transient",
          "observed_free")
UNITS = {"ground_height": "m", "step": "m", "slope": "deg", "roughness": "m", "clearance": "m", "no_ground": "0/1",
         "driven": "m", "transient": "0-1", "observed_free": "0/1"}
GROUND_QUANTILE = 0.2  # of a cell's points near where the ground should be
UNKNOWN, FREE, LETHAL = 205, 254, 0  # nav2's trinary values, as the occupancy grid
WALL = 0.1  # m: what starts this little above `ground_window` stands on the ground, whatever the robot's height
AGREE = 0.6  # m: the keyframes this near in plan (and within the ground's window in height) stood on the same ground
NEAREST = 2.0  # times the shortest range (and 1 m) at which a cell's ground was seen: from farther, it does not count
STOOD_ON = 0.3  # m: the cells this near the route are ground, whatever was seen there (the robot stood on them)


@dataclass
class Layers:
    origin: tuple[float, float]  # x, y of the lower-left corner of cell (0, 0)
    resolution: float
    values: dict[str, Array] = field(default_factory=dict)  # [rows, cols], row 0 at the lowest y
    base_above_ground: float = 0.0  # m, as measured under the keyframes
    ground_window: float = 0.3  # m, as the layers were made with

    @property
    def shape(self) -> tuple[int, int]:
        return next(iter(self.values.values())).shape  # type: ignore[return-value]


@dataclass
class RobotLimits:
    max_step: float = 0.08  # m
    max_slope: float = 15.0  # deg
    max_roughness: float = 0.05  # m
    height: float = 0.5  # m: the clearance it needs
    avoid_no_ground: bool = True


def _cells(xy: Array, origin: Array, resolution: float) -> NDArray[np.int64]:
    out: NDArray[np.int64] = np.floor((xy - origin) / resolution).astype(np.int64)
    return out


def base_above_ground(points: Array, keyframes: Array, radius: float = 0.5) -> float:
    """How far below the base the ground was under the keyframes: the median over them of the 5th percentile of the
    heights of the points within `radius` m (in plan), below the base."""
    from scipy.spatial import cKDTree

    tree = cKDTree(points[:, :2])
    below = []
    for k in keyframes[:: max(1, len(keyframes) // 400)]:
        idx = tree.query_ball_point(k[3:5], radius)
        if len(idx) >= 5:
            below.append(k[5] - np.percentile(points[idx, 2], 5))
    return float(np.median(below)) if below else 0.0


def passes_agree(keyframes: Array, window: float) -> Array:
    """What to add to each keyframe's height so that the passes over a place agree on it: up to the mean of the
    keyframes within `AGREE` m in plan and `window` in height (a level above is not a pass)."""
    from scipy.spatial import cKDTree

    z = keyframes[:, 5]
    out = np.zeros(len(z))
    for i, near in enumerate(cKDTree(keyframes[:, 3:5]).query_ball_point(keyframes[:, 3:5], AGREE)):
        dz = z[near] - z[i]
        out[i] = dz[np.abs(dz) <= window].mean()
    return out


def _seen_from_near(flat: NDArray[np.int64], rng: Array, rows: int, cols: int) -> NDArray[np.bool_]:
    """Which points were seen from no farther than `NEAREST` times the shortest range (and 1 m) of their cell and its
    neighbours: a tilt off by 1 deg is 2 cm of the ground's height 1 m away and 17 cm 10 m away."""
    from scipy import ndimage

    shortest = np.full(rows * cols, np.inf)
    np.minimum.at(shortest, flat, rng)
    shortest = ndimage.minimum_filter(shortest.reshape(rows, cols), size=3, mode="nearest").ravel()
    out: NDArray[np.bool_] = rng <= NEAREST * shortest[flat] + 1.0
    return out


def floor_layers(floor_dir: Path, resolution: float = 0.1, window: float = 0.5, ground_window: float = 0.3,
                 occupancy: Occupancy | None = None) -> Layers:
    """The layers of a floor (see the module's doc). `ground_window`: how far above or below where the keyframes put
    the ground a cell's lowest points are still its ground (a ramp's, a threshold's); lower is a drop, higher is
    something on the ground. `occupancy`: the floor's occupancy grid (pixels, YAML), for `no_ground` and `transient`."""
    from scipy import ndimage
    from scipy.spatial import cKDTree

    f = mapio.read_pcd_fields(floor_dir / "floor_cloud.pcd")
    pts = np.c_[f["x"], f["y"], f["z"]].astype(np.float64)
    kf = mapio.read_keyframes(floor_dir)
    route = mapio.read_trajectory(floor_dir)[:, 1:4]
    # Each keyframe, what it saw and the route by it, at the mean height of the passes over its place.
    agree = passes_agree(kf, ground_window)
    route[:, 2] += agree[cKDTree(kf[:, 3:6]).query(route)[1]]
    if "keyframe" in f:
        rows_of = {int(i): k for k, i in enumerate(kf[:, 0])}
        ids, inverse = np.unique(f["keyframe"], return_inverse=True)
        pts[:, 2] += np.array([agree[rows_of[int(i)]] if int(i) in rows_of else 0.0 for i in ids])[inverse]
    kf[:, 5] += agree
    offset = base_above_ground(pts, kf)
    lo = np.minimum(pts[:, :2].min(axis=0), route[:, :2].min(axis=0)) - window
    hi = np.maximum(pts[:, :2].max(axis=0), route[:, :2].max(axis=0)) + window
    cols, rows = (np.ceil((hi - lo) / resolution).astype(int) + 1).tolist()
    ij = _cells(pts[:, :2], lo, resolution)
    flat = ij[:, 1] * cols + ij[:, 0]
    # Where the ground should be: under the nearest pose of the route (its cell's mean height), as far below its base
    # as under the keyframes.
    rc = _cells(route[:, :2], lo, resolution)
    rflat = rc[:, 1] * cols + rc[:, 0]
    zsum = np.bincount(rflat, route[:, 2], rows * cols)
    zn = np.bincount(rflat, minlength=rows * cols)
    on_route = (zn > 0).reshape(rows, cols)
    dist_cells, (ni, nj) = ndimage.distance_transform_edt(~on_route, return_indices=True)
    near = (ni * cols + nj).ravel()
    expected = zsum[near] / zn[near] - offset
    dist = dist_cells.ravel() * resolution
    # The ground: the lowest points of a cell within the window around where it should be (three at least: one is noise),
    # but for those seen from far where it was seen from near too.
    z = pts[:, 2]
    in_window = np.abs(z - expected[flat]) <= ground_window
    if "range" in f:
        w = np.flatnonzero(in_window)
        in_window[w] = _seen_from_near(flat[w], np.asarray(f["range"], dtype=np.float64)[w], rows, cols)
    order = np.lexsort((z, flat))
    ground = np.full(rows * cols, np.nan)
    gf, gz = flat[order][in_window[order]], z[order][in_window[order]]
    starts = np.r_[0, np.flatnonzero(np.diff(gf)) + 1]
    counts = np.diff(np.r_[starts, len(gf)])
    ok = counts >= 3
    # A low quantile, not the lowest (a stray) nor the median (a box on the ground).
    q = starts[ok] + np.floor(GROUND_QUANTILE * (counts[ok] - 1)).astype(np.int64)
    ground[gf[starts[ok]]] = gz[q]
    # Seen down into a drop (a stairwell, a stair going down, a dock): where the rays to the points well below the
    # ground's height crossed that height, in cells with no ground. Not where the points are: through an opening a
    # LiDAR sees the level below under the floor around it too. Rays that crossed it on ground were bounced by it (a
    # polished floor: the mirror image of the hall) or went through glass. Two rays at least: one is noise.
    below = z < expected[flat] - ground_window
    crossings = np.zeros(rows * cols, dtype=np.int64)
    if below.any() and "keyframe" in f and "range" in f:
        c = _crossings(pts[below], f["keyframe"][below], f["range"][below], kf, expected[flat[below]], lo, resolution,
                       rows, cols, ray_origins(floor_dir))
        crossings = np.bincount(c[c >= 0], minlength=rows * cols)
    elif below.any():  # a map saved before 1.0.0 (no keyframe nor range per point): where the points are
        crossings = np.bincount(flat[below], minlength=rows * cols) * 2
    drop = (crossings >= 2) & np.isnan(ground) & (dist > STOOD_ON)
    # Clearance: from the ground (where it should be, unseen) to the lowest point above it.
    base = np.where(np.isnan(ground), expected, ground)
    above = z > base[flat] + ground_window  # lower, it is the ground's (a step) or the passes' disagreement
    # Not what the occupancy grid saw through more often than it hit: a person who walked by (behind the robot, all
    # along its route), a door opened since. The grid looks at its height band alone: of a point out of it (a low
    # block, with a base well above the ground) it only knows when something in the band above it moved.
    h = z - (expected[flat] + offset)
    through, moved = _seen_through(pts[:, :2], occupancy)
    above &= ~np.where((h >= MIN_HEIGHT) & (h <= MAX_HEIGHT), through, moved)
    low = np.full(rows * cols, np.inf)
    np.minimum.at(low, flat[above], z[above])
    clearance = low - base
    g2 = ground.reshape(rows, cols)
    smooth = _nanmedian3(g2)  # the passes over a floor disagree by a few cm: a step is a jump of the median
    values: dict[str, Array] = {"ground_height": g2, "clearance": clearance.reshape(rows, cols),
                                "driven": dist.reshape(rows, cols)}
    values["step"] = _step(smooth)
    values["slope"], values["roughness"] = _plane(g2, max(1, round(window / resolution / 2)), resolution)
    values["no_ground"] = drop.reshape(rows, cols).astype(np.float64)
    free, values["transient"] = _from_occupancy(occupancy, lo, resolution, rows, cols)
    values["observed_free"] = free.astype(np.float64)
    return Layers((float(lo[0]), float(lo[1])), resolution, values, offset, ground_window)


def ray_origins(floor_dir: Path) -> list[Array]:
    """Where the rays of the keyframes' clouds start in the base frame: the LiDAR's or the camera's place
    (`cloud_origin`) and, with a planar scanner, the camera's (`depth_origin`). None in an old map."""
    meta = yaml.safe_load((floor_dir / "metadata.yaml").read_text()) or {}
    return [np.asarray(meta[k], dtype=np.float64) for k in ("cloud_origin", "depth_origin") if meta.get(k)]


def _rotate(q: Array, v: Array) -> Array:
    """`v` turned by each quaternion (x, y, z, w) of `q`."""
    t = 2.0 * np.cross(q[:, :3], v)
    out: Array = v + q[:, 3:4] * t + np.cross(q[:, :3], t)
    return out


def _crossings(p: Array, keyframe: NDArray[np.generic], rng: NDArray[np.generic], kf: Array, e: Array, lo: Array,
               resolution: float, rows: int, cols: int, origins: list[Array]) -> NDArray[np.int64]:
    """For each point below the ground's height `e`, the cell (flat index) where the ray to it from the sensor of the
    keyframe that saw it crossed that height; -1 off the grid or for an unknown keyframe. The sensor: of `origins`
    (in the base frame), the one as far from the point as its range says; without any, above the keyframe's base, as
    high as the range says (the base's height where it does not fit)."""
    rows_of = {int(i): k for k, i in enumerate(kf[:, 0])}
    at = np.array([rows_of.get(int(k), -1) for k in keyframe], dtype=np.int64)
    s = kf[np.maximum(at, 0), 3:6]
    r = np.asarray(rng, dtype=np.float64)
    with np.errstate(invalid="ignore"):
        up = np.sqrt(r * r - np.sum((p[:, :2] - s[:, :2]) ** 2, axis=1))
        s = np.c_[s[:, :2], np.where(np.isfinite(up), p[:, 2] + up, s[:, 2])]
        if origins:
            q = kf[np.maximum(at, 0), 6:10]
            each = np.stack([kf[np.maximum(at, 0), 3:6] + _rotate(q, o) for o in origins])
            off = np.abs(np.linalg.norm(p[None] - each, axis=2) - r)
            s = each[np.argmin(off, axis=0), np.arange(len(p))]
        sz = s[:, 2]
        t = np.clip(np.nan_to_num((sz - e) / (sz - p[:, 2])), 0.0, 1.0)
    ij = _cells(s[:, :2] + t[:, None] * (p[:, :2] - s[:, :2]), lo, resolution)
    ok = (at >= 0) & (ij[:, 0] >= 0) & (ij[:, 0] < cols) & (ij[:, 1] >= 0) & (ij[:, 1] < rows)
    return np.where(ok, ij[:, 1] * cols + ij[:, 0], -1)


def _nanmedian3(g: Array) -> Array:
    """The median of each known cell's known 3 x 3 neighbourhood; NaN at an unknown cell."""
    rows, cols = g.shape
    pad = np.pad(g, 1, constant_values=np.nan)
    stack = np.stack([pad[1 + dy:1 + dy + rows, 1 + dx:1 + dx + cols] for dy in (-1, 0, 1) for dx in (-1, 0, 1)])
    out = np.full(g.shape, np.nan)
    known = ~np.isnan(g)
    out[known] = np.nanmedian(stack[:, known], axis=0)
    return out


def _step(g: Array) -> Array:
    """The largest |difference| of each cell's ground to its 8 neighbours with one; NaN without."""
    rows, cols = g.shape
    pad = np.pad(g, 1, constant_values=np.nan)
    out = np.full(g.shape, np.nan)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            d = np.abs(pad[1 + dy:1 + dy + rows, 1 + dx:1 + dx + cols] - g)
            out = np.fmax(out, d)
    return out


def _plane(g: Array, half: int, resolution: float) -> tuple[Array, Array]:
    """The plane z = a x + b y + c fitted to the known ground of each (2 half + 1)² window: its tilt (deg) and the RMS
    of the ground about it; NaN with fewer than 6 cells known or at an unknown cell. By sums over the window (box
    filters), so a floor of millions of cells takes seconds."""
    known = ~np.isnan(g)
    z = np.where(known, g, 0.0)
    rows, cols = g.shape
    yy, xx = np.mgrid[0:rows, 0:cols].astype(np.float64) * resolution
    w = known.astype(np.float64)

    def box(a: Array) -> Array:
        c = np.pad(a, ((half + 1, half), (half + 1, half))).cumsum(0).cumsum(1)
        k = 2 * half + 1
        out: Array = c[k:, k:] - c[:-k, k:] - c[k:, :-k] + c[:-k, :-k]
        return out

    # Coordinates relative to each window's centre keep the sums well conditioned.
    n = box(w)
    sx, sy, sz = box(w * xx), box(w * yy), box(z)
    sxx, syy, sxy = box(w * xx * xx), box(w * yy * yy), box(w * xx * yy)
    sxz, syz, szz = box(z * xx), box(z * yy), box(z * z)
    with np.errstate(invalid="ignore", divide="ignore"):
        mx, my, mz = sx / n, sy / n, sz / n
        cxx, cyy, cxy = sxx / n - mx * mx, syy / n - my * my, sxy / n - mx * my
        cxz, cyz, czz = sxz / n - mx * mz, syz / n - my * mz, szz / n - mz * mz
        det = cxx * cyy - cxy * cxy
        a = (cxz * cyy - cyz * cxy) / det
        b = (cyz * cxx - cxz * cxy) / det
        slope = np.degrees(np.arctan(np.hypot(a, b)))
        resid = czz - a * cxz - b * cyz  # the variance the plane leaves
        rough = np.sqrt(np.maximum(resid, 0.0))
    bad = (n < 6) | ~known | ~np.isfinite(det) | (np.abs(det) < 1e-12)
    slope[bad] = np.nan
    rough[bad] = np.nan
    return slope, rough


def _seen_through(xy: Array, occ: Occupancy | None) -> tuple[NDArray[np.bool_], NDArray[np.bool_]]:
    """For each point, whether the occupancy grid has its cell observed and below its occupied threshold, and whether
    it was also hit (something that moved)."""
    if occ is None:
        return np.zeros(len(xy), dtype=bool), np.zeros(len(xy), dtype=bool)
    img, meta = occ
    r, (ox, oy) = float(meta["resolution"]), meta["origin"][:2]
    p = img[::-1]
    j, i = np.floor((xy[:, 0] - ox) / r).astype(np.int64), np.floor((xy[:, 1] - oy) / r).astype(np.int64)
    inside = (i >= 0) & (i < p.shape[0]) & (j >= 0) & (j < p.shape[1])
    v = np.full(len(xy), UNKNOWN, dtype=np.int64)
    v[inside] = p[i[inside], j[inside]]
    seen: NDArray[np.bool_] = (v != UNKNOWN) & (1.0 - v / 254.0 < OCCUPIED_THRESH)
    return seen, seen & (v < FREE)


def _from_occupancy(occ: Occupancy | None, lo: Array, resolution: float, rows: int,
                    cols: int) -> tuple[NDArray[np.bool_], Array]:
    """The occupancy grid's free cells and its transient share, on the layers' cells: a layer cell is free where all
    the grid's cells in it that were observed are free, transient by the most transient of them."""
    free = np.zeros((rows, cols), dtype=bool)
    transient = np.zeros((rows, cols))
    if occ is None:
        return free, transient
    img, meta = occ
    r, (ox, oy) = float(meta["resolution"]), meta["origin"][:2]
    p = img[::-1].astype(np.float64)  # row 0 at the lowest y
    gy, gx = np.mgrid[0:p.shape[0], 0:p.shape[1]]
    cx, cy = ox + (gx + 0.5) * r, oy + (gy + 0.5) * r
    j, i = np.floor((cx - lo[0]) / resolution).astype(int), np.floor((cy - lo[1]) / resolution).astype(int)
    inside = (i >= 0) & (i < rows) & (j >= 0) & (j < cols)
    seen = inside & (p != UNKNOWN)
    occ_frac = 1.0 - p / 254.0  # the share of a cell's observations that hit it
    idx = i * cols + j
    observed = np.zeros(rows * cols, dtype=bool)
    observed[idx[seen]] = True
    any_hit = np.zeros(rows * cols, dtype=bool)
    any_hit[idx[seen & (p < FREE)]] = True
    free = (observed & ~any_hit).reshape(rows, cols)
    # Hit, but seen through more often than hit (below the grid's occupied threshold, 0.65).
    moving = seen & (occ_frac > 0.0) & (occ_frac < OCCUPIED_THRESH)
    t = np.zeros(rows * cols)
    np.maximum.at(t, idx[moving], 1.0 - occ_frac[moving])
    return free, t.reshape(rows, cols)


def read_occupancy(floor_dir: Path) -> Occupancy | None:
    """The floor's `occupancy.pgm` and its YAML (ADR-0193), or None (a map saved without `output.grid`)."""
    pgm = floor_dir / "occupancy.pgm"
    if not pgm.exists():
        return None
    data = pgm.read_bytes()
    lines = [t for t in data.split(b"\n", 4)[:4] if not t.startswith(b"#")]
    w, h = map(int, lines[1].split())
    return np.frombuffer(data[-w * h:], np.uint8).reshape(h, w), yaml.safe_load(pgm.with_suffix(".yaml").read_text())


def write_tiff(path: Path, a: Array) -> None:
    """A single-band 32-bit float TIFF (uncompressed, one strip), row 0 at the top: what OpenCV, GDAL, tifffile and
    PIL read. `a` has row 0 at the lowest y, as the layers."""
    img = np.ascontiguousarray(a[::-1], dtype="<f4")
    rows, cols = img.shape
    tags = [(256, 4, 1, cols), (257, 4, 1, rows), (258, 3, 1, 32), (259, 3, 1, 1), (262, 3, 1, 1),
            (273, 4, 1, 0), (277, 3, 1, 1), (278, 4, 1, rows), (279, 4, 1, img.nbytes), (339, 3, 1, 3)]
    ifd = 8
    data_at = ifd + 2 + 12 * len(tags) + 4
    out = bytearray(b"II*\x00" + struct.pack("<I", ifd) + struct.pack("<H", len(tags)))
    for tag, typ, count, value in tags:
        value = data_at if tag == 273 else value
        out += struct.pack("<HHI", tag, typ, count) + (struct.pack("<HH", value, 0) if typ == 3 else struct.pack("<I", value))
    out += struct.pack("<I", 0)
    path.write_bytes(bytes(out) + img.tobytes())


def read_tiff(path: Path) -> Array:
    """A TIFF `write_tiff` wrote, row 0 at the lowest y again."""
    data = path.read_bytes()
    ifd = struct.unpack_from("<I", data, 4)[0]
    n = struct.unpack_from("<H", data, ifd)[0]
    tags = {}
    for k in range(n):
        tag, typ, _, value = struct.unpack_from("<HHII", data, ifd + 2 + 12 * k)
        tags[tag] = value & 0xFFFF if typ == 3 else value
    rows, cols, at = tags[257], tags[256], tags[273]
    return np.frombuffer(data, "<f4", rows * cols, at).reshape(rows, cols)[::-1].astype(np.float64)


def write_layers(layers: Layers, out: Path) -> Path:
    """`<layer>.tif` each and `layers.yaml`: the grid's origin and resolution, each layer's file and unit."""
    out.mkdir(parents=True, exist_ok=True)
    for name in LAYERS:
        write_tiff(out / f"{name}.tif", layers.values[name])
    meta = {"resolution": layers.resolution, "origin": [layers.origin[0], layers.origin[1], 0.0],
            "rows": layers.shape[0], "cols": layers.shape[1], "base_above_ground": round(layers.base_above_ground, 4),
            "ground_window": layers.ground_window,
            "layers": {name: {"file": f"{name}.tif", "unit": UNITS[name]} for name in LAYERS}}
    y = out / "layers.yaml"
    y.write_text(yaml.safe_dump(meta, sort_keys=False))
    return y


def costmap(layers: Layers, robot: RobotLimits) -> NDArray[np.uint8]:
    """nav2's trinary map for `robot`, row 0 at the lowest y: lethal where a limit is passed, free where the ground is
    known and within them, unknown elsewhere."""
    v = layers.values
    with np.errstate(invalid="ignore"):
        lethal = ((v["step"] > robot.max_step) | (v["slope"] > robot.max_slope) | (v["roughness"] > robot.max_roughness)
                  | (v["clearance"] < max(robot.height, layers.ground_window + WALL)))
    if robot.avoid_no_ground:
        lethal |= v["no_ground"] > 0
    # Free: the ground seen, or the cell crossed by the rays with nothing in it (most of a floor: a LiDAR sees the
    # ground only near itself).
    known = ~np.isnan(v["ground_height"]) | (v["observed_free"] > 0)
    out = np.full(v["ground_height"].shape, UNKNOWN, dtype=np.uint8)
    out[known] = FREE
    out[lethal] = LETHAL
    return out


def write_costmap(img: NDArray[np.uint8], layers: Layers, pgm: Path) -> Path:
    """`<name>.pgm` and `<name>.yaml`, as nav2's map_server loads them."""
    top = img[::-1]
    with open(pgm, "wb") as f:
        f.write(f"P5\n# StrataSLAM traversability costmap\n{top.shape[1]} {top.shape[0]}\n255\n".encode())
        f.write(np.ascontiguousarray(top).tobytes())
    meta = {"image": pgm.name, "mode": "trinary", "resolution": layers.resolution,
            "origin": [layers.origin[0], layers.origin[1], 0.0], "negate": 0, "occupied_thresh": OCCUPIED_THRESH,
            "free_thresh": FREE_THRESH}
    y = pgm.with_suffix(".yaml")
    y.write_text(yaml.safe_dump(meta, sort_keys=False))
    return y


def read_layers(out: Path) -> Layers:
    """The layers `write_layers` wrote to `out`."""
    meta = yaml.safe_load((out / "layers.yaml").read_text())
    values = {name: read_tiff(out / spec["file"]) for name, spec in meta["layers"].items()}
    return Layers((float(meta["origin"][0]), float(meta["origin"][1])), float(meta["resolution"]), values,
                  float(meta.get("base_above_ground", 0.0)), float(meta.get("ground_window", 0.3)))


def transition_profiles(root: Path, steepest_over: float = 1.0) -> list[dict[str, object]]:
    """For each stairs or ramp of the map with the keyframes taken on the way (`transit`, ADR-0193): its rise (m, the
    transition's height), its run (m: the length of the way in plan, the part on each floor's keyframes), the mean
    slope over the run and the steepest over `steepest_over` m of it (deg). The way's keyframes are on the floors it
    joins, each part in its floor's frame: the run adds the parts; the step between them, unmeasured, is left out."""
    doc = yaml.safe_load((root / "transitions.yaml").read_text()) or {}
    floors = {int(f["id"]): root / f["dir"] for f in mapio.read_manifest(root)["floors"]}
    out: list[dict[str, object]] = []
    keyframes: dict[int, Array] = {}
    for t in doc.get("transitions") or []:
        if not t.get("transit"):
            continue
        ids = set(t["transit"]) | {t["kf_before"], t["kf_after"]}
        run, steepest = 0.0, 0.0
        for fl in (t["from"], t["to"]):
            if fl not in floors:
                continue
            if fl not in keyframes:
                keyframes[fl] = mapio.read_keyframes(floors[fl])
            kf = keyframes[fl]
            way = kf[np.isin(kf[:, 0], list(ids))]
            way = way[np.argsort(way[:, 0]), 3:6]
            if len(way) < 2:
                continue
            h = np.hypot(*np.diff(way[:, :2], axis=0).T)
            s = np.r_[0.0, np.cumsum(h)]
            run += float(s[-1])
            # The steepest: from each keyframe to the first at least `steepest_over` m further along the way.
            j = np.searchsorted(s, s + steepest_over)
            ok = j < len(way)
            if ok.any():
                i = np.flatnonzero(ok)
                dz = np.abs(way[j[ok], 2] - way[i, 2])
                steepest = max(steepest, float(np.degrees(np.arctan2(dz, s[j[ok]] - s[i])).max()))
        rise = t.get("delta_z")
        mean = float(np.degrees(np.arctan2(abs(rise), run))) if rise is not None and run > 0 else None
        out.append({"type": t["type"], "from": t["from"], "to": t["to"],
                    "rise": None if rise is None else round(float(rise), 3), "run": round(run, 3),
                    "mean_slope_deg": None if mean is None else round(mean, 2),
                    "steepest_slope_deg": round(steepest, 2) if run > 0 else None})
    return out


def build(root: Path, robot: RobotLimits, resolution: float | None = None, floors: list[int] | None = None,
          reuse: bool = False) -> list[tuple[int, Path, NDArray[np.uint8], float]]:
    """The layers and the costmap of each floor of the map at `root` (or of `floors`) into
    `<root>/traversability/floor_<k>/` (`layers.yaml` and a TIFF a layer; `costmap.pgm` and `.yaml`), and the profile
    of its stairs and ramps into `<root>/traversability/transitions.yaml`. `resolution`: of the cells, 0.1 m unless
    given. `reuse`: the layers written before, if any and of that resolution (another robot's costmap); otherwise
    they are measured again."""
    base = root / "traversability"
    done = []
    for f in mapio.read_manifest(root)["floors"]:
        fid = int(f["id"])
        if floors is not None and fid not in floors:
            continue
        src = root / f["dir"]
        out = base / Path(f["dir"]).name
        layers = read_layers(out) if reuse and (out / "layers.yaml").exists() else None
        if layers is None or resolution not in (None, layers.resolution):
            layers = floor_layers(src, resolution or 0.1, occupancy=read_occupancy(src))
            write_layers(layers, out)
        img = costmap(layers, robot)
        write_costmap(img, layers, out / "costmap.pgm")
        done.append((fid, out, img, layers.resolution))
    base.mkdir(parents=True, exist_ok=True)
    (base / "transitions.yaml").write_text(yaml.safe_dump({"transitions": transition_profiles(root)},
                                                          sort_keys=False))
    return done
