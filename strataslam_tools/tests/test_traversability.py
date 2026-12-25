"""The traversability layers of a floor and the costmap a robot makes of them (ADR-0194)."""

from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest
import yaml

from strataslam_tools import cli, mapio
from strataslam_tools import traversability as tv

BASE = 0.3  # m: the base above the ground
SENSOR = 0.5  # m: the sensor above the base
HOLE = ((3.5, 4.5), (1.0, 2.0))  # an opening in the floor (x, y ranges)
POLISHED = ((0.5, 2.0), (1.0, 2.0))  # a floor that bounces rays: the mirror image of the hall below it
PLATFORM = ((1.0, 2.0), (-2.0, -1.0))  # 0.15 m up
TABLE = ((2.5, 3.0), (-1.8, -1.2))  # a table top at 0.7 m
PATCH = ((4.0, 4.6), (-2.0, -1.2))  # a 20 deg slope


def write_cloud(path: Path, pts: np.ndarray, keyframe: np.ndarray | None = None,
                rng: np.ndarray | None = None) -> None:
    """A binary PCD of x y z [keyframe range], as the map writes them (ADR-0193)."""
    fields = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    if keyframe is not None:
        fields += [("keyframe", "<u4"), ("range", "<f4")]
    a = np.zeros(len(pts), dtype=fields)
    a["x"], a["y"], a["z"] = pts.T
    if keyframe is not None:
        a["keyframe"], a["range"] = keyframe, rng
    names = " ".join(n for n, _ in fields)
    head = (f"VERSION 0.7\nFIELDS {names}\nSIZE {' '.join('4' for _ in fields)}\n"
            f"TYPE {' '.join('U' if n == 'keyframe' else 'F' for n, _ in fields)}\nCOUNT {' '.join('1' for _ in fields)}\n"
            f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n")
    path.write_bytes(head.encode() + a.tobytes())


def inside(xy: np.ndarray, box: tuple[tuple[float, float], tuple[float, float]]) -> np.ndarray:
    (x0, x1), (y0, y1) = box
    return (xy[:, 0] >= x0) & (xy[:, 0] < x1) & (xy[:, 1] >= y0) & (xy[:, 1] < y1)


def floor_map(root: Path, with_fields: bool = True) -> Path:
    """One floor: keyframes along y = 0 from x = 0 to 6 (the base 0.3 m above the ground at z = 0), the ground every
    4 cm over 7 x 5 m but for an opening, a platform 0.15 m up, a 20 deg patch and a table; points 3 m below seen
    through the opening and, through the polished floor (whose ground is seen too), its mirror image."""
    d = root / "floor_000"
    d.mkdir(parents=True)
    kx = np.arange(0.0, 6.01, 0.5)
    (root / "manifest.yaml").write_text(
        "strataslam_version: 1.0.0\nformat_version: 1\nprofile: profile.yaml\ntransitions: transitions.yaml\n"
        f"floors:\n  - {{id: 0, dir: floor_000, keyframes: {len(kx)}}}\n")
    (root / "profile.yaml").write_text("strataslam: {version: 1}\n")
    (root / "transitions.yaml").write_text("transitions: []\n")
    (d / "metadata.yaml").write_text("floor_id: 0\ncloud_frame: base\n")
    (d / "keyframes.csv").write_text("id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n" + "".join(
        f"{i},{(i + 1) * 10**9},0,{x},0,{BASE},0,0,0,1\n" for i, x in enumerate(kx)))
    (d / "edges.csv").write_text("type,from,to,measurement,info_dim,information\n")
    g = np.mgrid[-0.5:6.5:0.04, -2.5:2.5:0.04].reshape(2, -1).T + 0.02  # not a divisor of the cells: none on an edge
    g = g[~inside(g, HOLE)]
    z = np.zeros(len(g))
    z[inside(g, PLATFORM)] = 0.15
    p = inside(g, PATCH)
    z[p] = np.tan(np.radians(20.0)) * (g[p, 0] - PATCH[0][0])
    ground = np.c_[g, z]
    t = np.mgrid[TABLE[0][0]:TABLE[0][1]:0.05, TABLE[1][0]:TABLE[1][1]:0.05].reshape(2, -1).T + 0.025
    table = np.c_[t, np.full(len(t), 0.7)]
    pts = [ground, table]
    kf = [np.full(len(ground), 0), np.full(len(table), 0)]
    # Below: the ray from keyframe 6 (x = 3) through each crossing point of the floor's height, 3 m further down.
    s = np.array([3.0, 0.0, BASE + SENSOR])
    for box in (HOLE, POLISHED):  # 4 rays a cell of 0.1 m
        c = np.mgrid[box[0][0]:box[0][1]:0.05, box[1][0]:box[1][1]:0.05].reshape(2, -1).T + 0.025
        c3 = np.c_[c, np.zeros(len(c))]
        below = s + (c3 - s) * (s[2] + 3.0) / s[2]
        pts.append(below)
        kf.append(np.full(len(below), 6))
    allp = np.vstack(pts)
    kfs = np.concatenate(kf)
    sensors = np.c_[kx[kfs], np.zeros(len(kfs)), np.full(len(kfs), BASE + SENSOR)]
    rng = np.linalg.norm(allp - sensors, axis=1)
    write_cloud(d / "floor_cloud.pcd", allp, kfs if with_fields else None, rng if with_fields else None)
    return root


def cell(layers: tv.Layers, x: float, y: float) -> tuple[int, int]:
    return (int(np.floor((y - layers.origin[1]) / layers.resolution)),
            int(np.floor((x - layers.origin[0]) / layers.resolution)))


def near(a: np.ndarray, layers: tv.Layers, x: float, y: float) -> np.ndarray:
    """The 3 x 3 cells about (x, y): an edge falls in a cell or its neighbour, as the grid's origin goes."""
    i, j = cell(layers, x, y)
    return a[i - 1:i + 2, j - 1:j + 2]


# Where a ray through the opening's corner (4.025, 1.025) from the sensor at (3, 0) ends, 3 m below the floor.
LANDED = (3.0 + 1.025 * 3.8 / 0.8, 1.025 * 3.8 / 0.8)


@pytest.fixture
def layers(tmp_path: Path) -> tv.Layers:
    return tv.floor_layers(floor_map(tmp_path) / "floor_000")


def test_the_ground_its_steps_and_slopes(layers: tv.Layers) -> None:
    v = layers.values
    assert layers.base_above_ground == pytest.approx(BASE, abs=0.02)
    assert v["ground_height"][cell(layers, 5.5, 0.5)] == pytest.approx(0.0, abs=0.01)
    assert v["ground_height"][cell(layers, 1.5, -1.5)] == pytest.approx(0.15, abs=0.01)
    assert v["step"][cell(layers, 1.5, -1.5)] < 0.02  # on the platform
    assert np.nanmax(near(v["step"], layers, 1.5, -1.0)) == pytest.approx(0.15, abs=0.02)  # at its edge
    assert v["slope"][cell(layers, 4.3, -1.6)] == pytest.approx(20.0, abs=1.5)
    assert v["slope"][cell(layers, 5.5, 0.5)] < 1.0
    assert v["roughness"][cell(layers, 5.5, 0.5)] < 0.01
    assert v["driven"][cell(layers, 3.0, 0.0)] < 0.1
    assert v["driven"][cell(layers, 3.0, 2.0)] == pytest.approx(2.0, abs=0.15)


def test_the_clearance_is_from_the_ground_up_to_what_is_above_it(layers: tv.Layers) -> None:
    v = layers.values
    assert v["clearance"][cell(layers, 2.75, -1.5)] == pytest.approx(0.7, abs=0.03)
    assert np.isinf(v["clearance"][cell(layers, 5.5, 0.5)])


def test_an_opening_is_where_the_rays_crossed_the_floor_not_where_they_ended(layers: tv.Layers) -> None:
    ng = layers.values["no_ground"]
    assert ng[cell(layers, 4.0, 1.5)] == 1  # the opening
    assert ng[cell(layers, *LANDED)] == 0  # the level below seen through it: not an opening
    # All in the opening (1 x 1 m: 81 cells whole, more in part); none where the polished floor's mirror image is,
    # whose rays crossed the floor where its ground is.
    i, j = np.nonzero(ng)
    xs, ys = layers.origin[0] + (j + 0.5) * 0.1, layers.origin[1] + (i + 0.5) * 0.1
    assert inside(np.c_[xs, ys], ((3.4, 4.6), (0.9, 2.1))).all()
    assert 70 <= len(i) <= 121


def test_a_map_without_rays_marks_where_the_points_below_are(tmp_path: Path) -> None:
    layers = tv.floor_layers(floor_map(tmp_path, with_fields=False) / "floor_000")
    ng = layers.values["no_ground"]
    assert ng[cell(layers, 4.0, 1.5)] == 0  # without the rays, where the points below landed instead
    assert ng[cell(layers, *LANDED)] == 1


def test_the_costmap_follows_the_robots_limits(layers: tv.Layers) -> None:
    default = tv.costmap(layers, tv.RobotLimits())
    assert default[cell(layers, 5.5, 0.5)] == tv.FREE
    assert (near(default, layers, 1.5, -1.0) == tv.LETHAL).any()  # the platform's edge: 0.15 m > 0.08
    assert default[cell(layers, 1.5, -1.5)] == tv.FREE  # on it
    assert default[cell(layers, 4.3, -1.6)] == tv.LETHAL  # 20 deg > 15
    assert default[cell(layers, 4.0, 1.5)] == tv.LETHAL  # the opening
    assert default[cell(layers, 2.75, -1.5)] == tv.FREE  # under the table: 0.7 m > 0.5
    assert default[cell(layers, 6.2, 2.2)] == tv.FREE
    assert default[cell(layers, -0.9, -2.9)] == tv.UNKNOWN  # never seen
    # As nav2's map_server reads what is written: what was not seen is not free (audit MAPA-02).
    assert (255 - tv.UNKNOWN) / 255 > tv.FREE_THRESH > (255 - tv.FREE) / 255
    climber = tv.costmap(layers, tv.RobotLimits(max_step=0.2, max_slope=25.0, height=1.0, avoid_no_ground=False))
    assert (near(climber, layers, 1.5, -1.0) == tv.FREE).all()
    assert climber[cell(layers, 4.3, -1.6)] == tv.FREE
    assert climber[cell(layers, 2.75, -1.5)] == tv.LETHAL  # 0.7 m < 1.0
    assert climber[cell(layers, 4.0, 1.5)] == tv.UNKNOWN  # no ground: not free either


def test_where_the_robot_stood_is_free_though_nothing_was_seen_under_it() -> None:
    nothing = np.full((1, 4), np.nan)
    layers = tv.Layers((0.0, 0.0), 0.1, {name: nothing.copy() for name in tv.LAYERS})
    layers.values["driven"] = np.array([[0.0, 0.25, 0.5, 0.0]])
    layers.values["step"][0, 3] = 0.3  # an edge is one, stood on or not
    assert tv.costmap(layers, tv.RobotLimits())[0].tolist() == [tv.FREE, tv.FREE, tv.UNKNOWN, tv.LETHAL]
    assert tv.costmap(layers, tv.RobotLimits(width=0.4))[0].tolist() == [tv.FREE, tv.UNKNOWN, tv.UNKNOWN, tv.LETHAL]
    assert tv.costmap(layers, tv.RobotLimits(width=1.1))[0].tolist() == [tv.FREE, tv.FREE, tv.FREE, tv.LETHAL]
    layers.values["driven"][0, 2] = 3 * 0.1  # 0.30000000000000004: at the very edge, whichever way it is rounded
    assert tv.costmap(layers, tv.RobotLimits(width=0.6))[0, 2] == tv.FREE


def test_the_occupancy_grid_gives_the_free_cells_and_what_moved(tmp_path: Path) -> None:
    d = floor_map(tmp_path) / "floor_000"
    # 10 x 10 cells of 0.1 m from (5, -0.5): free but for one hit always (wall) and one hit 1 time in 4 (moved).
    img = np.full((10, 10), tv.FREE, dtype=np.uint8)
    img[0, 0] = 0
    img[9, 9] = round(254 * 0.75)  # top-left row of the PGM is the highest y
    (d / "occupancy.pgm").write_bytes(b"P5\n10 10\n255\n" + img.tobytes())
    (d / "occupancy.yaml").write_text("resolution: 0.1\norigin: [5.0, -0.5, 0.0]\n")
    occ = tv.read_occupancy(d)
    assert occ is not None
    layers = tv.floor_layers(d, occupancy=occ)
    free, moved = layers.values["observed_free"], layers.values["transient"]
    assert free[cell(layers, 5.45, -0.05)] == 1
    assert free[cell(layers, 5.05, 0.45)] == 0  # the wall
    assert moved[cell(layers, 5.95, -0.45)] == pytest.approx(0.75, abs=0.01)
    assert moved[cell(layers, 5.45, -0.05)] == 0
    assert tv.read_occupancy(tmp_path) is None


def hall_map(root: Path, base: float, forward: float = 0.0, block: float = 0.0, opening: bool = False,
             heading: float = 0.0) -> Path:
    """A 12 x 8 m hall driven along y = 0 (13 keyframes from x = 0 to 6, the base `base` m above the ground and turned
    by `heading`), seen by a LiDAR 0.4 m above the base and `forward` m ahead of it: walls, a solid block `block` m
    high over (2.5-3.5, 1-2) or an opening there, 3 m deep. With its occupancy grid."""
    import shutil

    from strataslam_tools import grid

    d = root / "floor_000"
    shutil.rmtree(root, ignore_errors=True)
    (d / "clouds").mkdir(parents=True)
    kx = np.arange(0.0, 6.01, 0.5)
    c, s = np.cos(heading), np.sin(heading)
    turn = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    origin = np.array([forward, 0.0, 0.4])
    (root / "manifest.yaml").write_text(
        "strataslam_version: 1.0.0\nformat_version: 1\nprofile: profile.yaml\ntransitions: transitions.yaml\n"
        f"floors:\n  - {{id: 0, dir: floor_000, keyframes: {len(kx)}}}\n")
    (root / "profile.yaml").write_text("strataslam: {version: 1}\n")
    (root / "transitions.yaml").write_text("transitions: []\n")
    (d / "metadata.yaml").write_text(f"floor_id: 0\ncloud_frame: base\ncloud_origin: [{forward}, 0, 0.4]\n")
    (d / "keyframes.csv").write_text("id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n" + "".join(
        f"{i},{(i + 1) * 10**9},0,{x},0,{base},0,0,{np.sin(heading / 2)},{np.cos(heading / 2)}\n"
        for i, x in enumerate(kx)))
    (d / "edges.csv").write_text("type,from,to,measurement,info_dim,information\n")
    a, e = np.meshgrid(np.radians(np.arange(0, 360, 0.8)), np.radians(np.arange(-45, 30, 1.0)))
    rays = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], -1).reshape(-1, 3) + 1e-9
    clouds = []
    for i, x in enumerate(kx):
        at = np.array([x, 0.0, base])
        p = at + turn @ origin

        def box(lo: tuple[float, ...], hi: tuple[float, ...], p: np.ndarray = p) -> tuple[np.ndarray, np.ndarray]:
            t0, t1 = (np.array(lo) - p) / rays, (np.array(hi) - p) / rays
            return np.minimum(t0, t1).max(axis=1), np.maximum(t0, t1).min(axis=1)

        t = box((-3.0, -4.0, 0.0), (9.0, 4.0, 3.0))[1]
        if block:
            near_, far_ = box((2.5, 1.0, 0.0), (3.5, 2.0, block))
            t = np.where((near_ <= far_) & (near_ > 0), np.minimum(t, near_), t)
        if opening:
            hit = p + rays * t[:, None]
            through = (hit[:, 2] < 1e-6) & inside(hit[:, :2], ((2.5, 3.5), (1.0, 2.0)))
            t = np.where(through, (-3.0 - p[2]) / np.minimum(rays[:, 2], -1e-9), t)
        pts = p + rays * t[:, None]
        mapio.write_pcd(d / "clouds" / f"{i}.pcd", (pts - at) @ turn)
        clouds.append((pts, np.full(len(pts), i), t))
    pts, kfs, rng = (np.concatenate(v) for v in zip(*clouds, strict=True))
    _, first = np.unique(np.floor(pts / 0.05).astype(int), axis=0, return_index=True)
    write_cloud(d / "floor_cloud.pcd", pts[first], kfs[first], rng[first])
    grid.write_grid(grid.build_grid(grid.floor_rays(d), grid.MIN_HEIGHT, grid.MAX_HEIGHT), d / "occupancy.pgm")
    return d


def middle(layers: tv.Layers) -> tuple[slice, slice]:
    """The cells well inside (2.5-3.5, 1-2)."""
    (i0, j0), (i1, j1) = cell(layers, 2.65, 1.15), cell(layers, 3.35, 1.85)
    return slice(i0, i1 + 1), slice(j0, j1 + 1)


@pytest.mark.parametrize(("forward", "heading"), [(0.0, 0.0), (0.6, 0.0), (-0.4, 1.0)])
def test_an_opening_is_where_it_is_with_the_lidar_ahead_of_the_base(tmp_path: Path, forward: float,
                                                                    heading: float) -> None:
    """The rays start at the sensor, not above the base (audit MAPA-03: with the LiDAR 0.4 m ahead a quarter of an
    opening came out free, and as many cells beside it were taken for one)."""
    d = hall_map(tmp_path / "m", 0.1, forward, opening=True, heading=heading)
    layers = tv.floor_layers(d, occupancy=tv.read_occupancy(d))
    out = tv.costmap(layers, tv.RobotLimits())
    assert not (out[middle(layers)] == tv.FREE).any()
    i, j = np.nonzero(layers.values["no_ground"])
    xy = np.c_[layers.origin[0] + (j + 0.5) * 0.1, layers.origin[1] + (i + 0.5) * 0.1]
    assert len(xy) > 40
    assert inside(xy, ((2.35, 3.65), (0.85, 2.15))).all()


def test_a_low_block_under_the_grids_band_is_an_obstacle(tmp_path: Path) -> None:
    """The occupancy grid starts 0.05 m above the base: with the base 0.5 m up the rays pass over a block 0.4 m high
    and its cells are free there, which says nothing of the block (audit MAPA-04: it came out free)."""
    d = hall_map(tmp_path / "m", 0.5, block=0.4)
    layers = tv.floor_layers(d, occupancy=tv.read_occupancy(d))
    out = tv.costmap(layers, tv.RobotLimits())
    assert not (out[middle(layers)] == tv.FREE).any()
    assert (out[middle(layers)] == tv.LETHAL).mean() > 0.5


def corridor_map(root: Path, apart: float, far_off: float = 0.0) -> Path:
    """A corridor 10 x 3 m with a kerb 0.12 m high along it at y = 0.7, driven to x = 6 and back, the way back with every
    height `apart` lower: each keyframe sees some of the ground within 1.8 m of it. With `far_off`, the first one also
    sees the whole ground, that much too low for each metre of range."""
    d = floor_map(root) / "floor_000"
    kx = np.r_[np.arange(0.0, 6.01, 0.25), np.arange(6.0, -0.01, -0.25)]
    kz = np.where(np.arange(len(kx)) < len(kx) // 2, BASE, BASE - apart)
    (d / "keyframes.csv").write_text("id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n" + "".join(
        f"{i},{(i + 1) * 10**9},0,{x},0,{z},0,0,0,1\n" for i, (x, z) in enumerate(zip(kx, kz))))
    g = np.mgrid[-1.0:9.0:0.04, -1.5:1.5:0.04].reshape(2, -1).T + 0.02
    pts, kfs, rng = [], [], []
    random = np.random.default_rng(7)
    for i, (x, z) in enumerate(zip(kx, kz)):
        r = np.sqrt(np.sum((g - [x, 0.0]) ** 2, axis=1) + (BASE + SENSOR) ** 2)
        for seen, off in [((r < 2.0) & (random.random(len(g)) < 0.04), 0.0)] + ([(r >= 2.0, far_off)] if i == 0 and far_off else []):
            pts.append(np.c_[g[seen], (z - BASE) + 0.12 * (g[seen, 1] > 0.7) - off * r[seen]])
            kfs.append(np.full(int(seen.sum()), i))
            rng.append(r[seen])
    write_cloud(d / "floor_cloud.pcd", np.vstack(pts), np.concatenate(kfs), np.concatenate(rng))
    return d


def test_passes_that_disagree_in_height_are_no_rough_ground(tmp_path: Path) -> None:
    """The map's passes over a corridor may be 0.15 m apart in height: its ground is as flat as it was, not rough nor
    stepped, and the kerb along it is still one (8 % of a Summit XL's own route came out lethal)."""
    layers = tv.floor_layers(corridor_map(tmp_path, apart=0.15))
    v = layers.values
    route = (v["driven"] < 0.3) & ~np.isnan(v["ground_height"])
    assert route.sum() > 200
    assert not (tv.costmap(layers, tv.RobotLimits())[route] == tv.LETHAL).any()
    assert np.nanmax(v["roughness"][route]) < 0.02
    assert v["ground_height"][cell(layers, 3.0, 0.1)] == pytest.approx(-0.075, abs=0.02)  # the passes' mean
    assert np.nanmax(near(v["step"], layers, 3.0, 0.7)) == pytest.approx(0.12, abs=0.02)


def test_a_pass_is_not_the_level_above() -> None:
    kf = np.zeros((4, 10))
    kf[:, 5] = [0.0, 0.1, 3.0, 0.0]
    kf[3, 3] = 5.0  # elsewhere
    assert tv.passes_agree(kf, 0.3) == pytest.approx([0.05, -0.05, 0.0, 0.0])


def test_the_ground_is_as_seen_from_near(tmp_path: Path) -> None:
    """A keyframe tilted by 1.5 deg puts the ground 0.026 m lower for each metre away. Where others saw it from near
    it does not count; where only it did, it is the ground there."""
    layers = tv.floor_layers(corridor_map(tmp_path, apart=0.0, far_off=0.026))
    v = layers.values
    # From 3 m on: nearer than that, both are near.
    x = layers.origin[0] + (np.arange(v["driven"].shape[1]) + 0.5) * layers.resolution
    route = (v["driven"] < 0.3) & ~np.isnan(v["ground_height"]) & (x > 3.0)
    assert np.nanmax(np.abs(v["ground_height"][route])) < 0.01 and np.nanmax(v["roughness"][route]) < 0.01
    assert v["ground_height"][cell(layers, 8.7, 0.0)] == pytest.approx(-0.026 * 8.7, abs=0.03)


def test_a_wall_is_a_wall_to_the_lowest_robot(layers: tv.Layers) -> None:
    """The clearance starts `ground_window` (0.3 m) above the ground: a robot lower than that had no walls (audit
    MAPA-05). A table over it is none."""
    at = cell(layers, 5.5, 0.5)
    layers.values["clearance"][at] = 0.33  # a wall whose foot was not seen
    out = tv.costmap(layers, tv.RobotLimits(height=0.2))
    assert out[at] == tv.LETHAL
    assert out[cell(layers, 2.75, -1.5)] == tv.FREE  # under the table, 0.7 m


def test_tiff_layers_round_trip(tmp_path: Path, layers: tv.Layers) -> None:
    a = np.array([[0.0, np.nan, np.inf], [-1.5, 2.25, 1e-3]])
    tv.write_tiff(tmp_path / "a.tif", a)
    np.testing.assert_array_equal(tv.read_tiff(tmp_path / "a.tif"), a.astype(np.float32).astype(np.float64))
    tv.write_layers(layers, tmp_path / "out")
    back = tv.read_layers(tmp_path / "out")
    assert back.origin == pytest.approx(layers.origin) and back.resolution == layers.resolution
    for name in tv.LAYERS:
        np.testing.assert_array_equal(back.values[name], layers.values[name].astype(np.float32).astype(np.float64))
    pil = pytest.importorskip("PIL.Image")
    with pil.open(tmp_path / "out" / "slope.tif") as im:  # what other tools read
        assert im.size == (layers.shape[1], layers.shape[0])
        assert im.mode == "F"


def ramp_map(root: Path) -> Path:
    """Two floors joined by a ramp of 10 deg: 6 keyframes 1 m apart on it, the first 3 on floor 0 and the rest on
    floor 1 (each in its frame), and an elevator, which has no way to measure."""
    run = 1.0
    rise = float(np.tan(np.radians(10.0))) * run
    for k, (ids, z0) in enumerate((([0, 1, 2, 3], 0.0), ([4, 5, 6, 7], -1.0))):
        d = root / f"floor_00{k}"
        d.mkdir(parents=True)
        (d / "keyframes.csv").write_text("id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n" + "".join(
            f"{i},{(i + 1) * 10**9},0,{j * run},0,{z0 + j * rise},0,0,0,1\n" for j, i in enumerate(ids)))
    (root / "manifest.yaml").write_text(
        "format_version: 1\nfloors:\n  - {id: 0, dir: floor_000, keyframes: 4}\n  - {id: 1, dir: floor_001, keyframes: 4}\n")
    (root / "transitions.yaml").write_text(yaml.safe_dump({"transitions": [
        {"type": "ramp", "from": 0, "to": 1, "kf_before": 1, "kf_after": 6, "delta_z": float(5 * rise),
         "transit": [2, 3, 4, 5]},
        {"type": "elevator", "from": 1, "to": 0, "kf_before": 7, "kf_after": 0, "delta_z": -3.0}]}))
    return root


def test_a_ramps_rise_run_and_slope(tmp_path: Path) -> None:
    out = tv.transition_profiles(ramp_map(tmp_path))
    assert len(out) == 1  # not the elevator
    r = out[0]
    assert (r["type"], r["from"], r["to"]) == ("ramp", 0, 1)
    assert r["run"] == pytest.approx(4.0)  # 2 m on each floor: the step between them is not measured
    assert r["steepest_slope_deg"] == pytest.approx(10.0, abs=0.01)
    assert r["mean_slope_deg"] == pytest.approx(np.degrees(np.arctan2(5 * np.tan(np.radians(10.0)), 4.0)), abs=0.01)


def test_the_command_writes_layers_costmap_and_transitions(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    m = floor_map(tmp_path)
    assert cli.main(["traversability", str(m)]) == 0
    out = m / "traversability" / "floor_000"
    assert {f"{n}.tif" for n in tv.LAYERS} <= {p.name for p in out.iterdir()}
    meta = yaml.safe_load((out / "costmap.yaml").read_text())
    assert meta["image"] == "costmap.pgm" and meta["mode"] == "trinary" and meta["resolution"] == 0.1
    first = (out / "costmap.pgm").read_bytes()
    assert yaml.safe_load((m / "traversability" / "transitions.yaml").read_text()) == {"transitions": []}
    assert "floor 0:" in capsys.readouterr().out
    # Another robot: the layers as they are, a costmap of its limits.
    stamp = (out / "step.tif").stat().st_mtime_ns
    assert cli.main(["traversability", str(m), "--reuse", "--max-step", "0.2", "--max-slope", "25"]) == 0
    assert (out / "step.tif").stat().st_mtime_ns == stamp
    assert (out / "costmap.pgm").read_bytes() != first
    # Other cells: measured again, and said as they are (audit MAPA-14: said 0.05 m, written 0.1).
    assert cli.main(["traversability", str(m), "--reuse", "--resolution", "0.05"]) == 0
    assert "cells of 0.05 m" in capsys.readouterr().out
    assert yaml.safe_load((out / "costmap.yaml").read_text())["resolution"] == 0.05
    assert (out / "step.tif").stat().st_mtime_ns != stamp
    assert cli.main(["traversability", str(m), "--reuse"]) == 0
    assert "cells of 0.05 m" in capsys.readouterr().out
    assert cli.main(["traversability", str(m), "--floors", "3"]) == 1  # no such floor


def test_the_command_refuses_an_invalid_map(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    m = floor_map(tmp_path)
    (m / "floor_000" / "keyframes.csv").unlink()
    assert cli.main(["traversability", str(m)]) == 1
    assert capsys.readouterr().err
    assert mapio.validate_map(m)


def beside_the_route(root: Path, height: Callable[[np.ndarray], np.ndarray]) -> tv.Layers:
    """A floor driven along x = 0, whose ground beside the route is `height(x)`, as a LiDAR sees it: where each of its
    beams first meets it, up to 30 m away."""
    d = floor_map(root) / "floor_000"
    ky = np.arange(-4.0, 4.01, 1.0)
    (d / "keyframes.csv").write_text("id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n" + "".join(
        f"{i},{(i + 1) * 10**9},0,0,{y},{BASE},0,0,0,1\n" for i, y in enumerate(ky)))
    out = np.arange(0.2, 30.0, 0.01)
    pts, kf, rng = [], [], []
    for down in np.tan(np.radians(np.arange(1.0, 40.0, 0.5))):
        for turn in np.radians(np.arange(-60.0, 60.0, 0.5)):
            under = BASE + SENSOR - down * out <= height(out * np.cos(turn))
            if under.any():
                r = out[np.argmax(under)]
                x, dy = r * np.cos(turn), r * np.sin(turn)
                z = float(height(np.array([x]))[0]) if down * r < 6.0 else 0.0
                pts += [(x, y + dy, z) for y in ky]
                kf += list(range(len(ky)))
                rng += [np.hypot(r, BASE + SENSOR - z)] * len(ky)
    write_cloud(d / "floor_cloud.pcd", np.array(pts), np.array(kf), np.array(rng))
    return tv.floor_layers(d)


def openings(layers: tv.Layers, x0: float, x1: float) -> int:
    """The cells with no ground from x0 to x1 m of the route, abreast of it."""
    i, j = np.nonzero(layers.values["no_ground"])
    return int(inside(np.c_[layers.origin[0] + (j + 0.5) * layers.resolution,
                            layers.origin[1] + (i + 0.5) * layers.resolution], ((x0, x1), (-4.0, 4.0))).sum())


def test_a_ramp_the_robot_did_not_drive_is_ground(tmp_path: Path) -> None:
    layers = beside_the_route(tmp_path, lambda x: -np.tan(np.radians(4.0)) * np.clip(x - 4.0, 0.0, 14.0))
    assert openings(layers, 0.0, 20.0) == 0
    foot = layers.values["ground_height"][:, cell(layers, 14.0, 0.0)[1]:cell(layers, 15.0, 0.0)[1]]
    assert np.nanmedian(foot) == pytest.approx(-np.tan(np.radians(4.0)) * 10.5, abs=0.05)


@pytest.mark.parametrize("drop, edge", [(0.6, 6.0), (0.8, 8.0), (2.0, 4.0)])
def test_a_drop_beside_the_route_is_not_a_ramp(tmp_path: Path, drop: float, edge: float) -> None:
    layers = beside_the_route(tmp_path, lambda x: np.where(x < edge, 0.0, -drop))
    assert openings(layers, edge - 0.1, edge + 6.0) > 100


def test_a_stair_down_beside_the_route_is_not_a_ramp(tmp_path: Path) -> None:
    layers = beside_the_route(tmp_path, lambda x: -0.17 * np.clip(np.ceil((x - 4.0) / 0.28), 0, 11))
    assert openings(layers, 3.9, 7.5) > 50


def test_a_drop_at_the_foot_of_a_ramp_is_still_one(tmp_path: Path) -> None:
    ramp = np.tan(np.radians(4.0))
    layers = beside_the_route(tmp_path, lambda x: np.where(x < 9.0, -ramp * np.clip(x - 3.0, 0.0, 6.0), -2.0))
    assert openings(layers, 8.9, 14.0) > 50


def with_points(root: Path, extra: np.ndarray) -> tv.Layers:
    """`floor_map` and more points beside its route, seen by its first keyframe."""
    d = floor_map(root) / "floor_000"
    f = mapio.read_pcd_fields(d / "floor_cloud.pcd")
    pts = np.vstack([np.c_[f["x"], f["y"], f["z"]], extra])
    rng = np.linalg.norm(extra - np.array([0.0, 0.0, BASE + SENSOR]), axis=1)
    write_cloud(d / "floor_cloud.pcd", pts, np.r_[f["keyframe"], np.zeros(len(extra))], np.r_[f["range"], rng])
    return tv.floor_layers(d)


def flight(x0: float, z0: float, n: int, way: float = 1.0) -> np.ndarray:
    """`n` treads of 0.28 m, 0.17 m apart, that go up from (x0, z0) along x (`way` 1 or -1), 1.6 m wide; the treads'
    middle is sparse, as a low sensor sees them."""
    y = np.arange(3.01, 4.6, 0.04)
    out = []
    for k in range(n):
        for along, up in ([(a, 0.17) for a in np.arange(0.01, 0.28, 0.04)] + [(0.0, h) for h in np.arange(0.02, 0.17, 0.04)]):
            out.append(np.c_[np.full(len(y), x0 + way * (0.28 * k + along)), y, np.full(len(y), z0 + 0.17 * k + up)])
    return np.vstack(out)


def test_a_stair_up_beside_the_route_has_all_its_treads(tmp_path: Path) -> None:
    layers = with_points(tmp_path, flight(1.0, 0.0, 10))
    v, there = layers.values, np.s_[cell(layers, 1.0, 3.3)[0]:cell(layers, 1.0, 4.3)[0],
                                    cell(layers, 1.3, 3.3)[1]:cell(layers, 3.5, 3.3)[1]]
    assert np.nanmedian(v["slope"][there]) == pytest.approx(np.degrees(np.arctan(0.17 / 0.28)), abs=3.0)
    assert np.nanmax(v["ground_height"][there]) == pytest.approx(1.53, abs=0.2)  # up to its last treads
    assert np.nanpercentile(v["step"][there], 75) == pytest.approx(0.17, abs=0.04)
    assert (tv.costmap(layers, tv.RobotLimits(max_step=0.05, max_slope=10.0, height=0.8))[there] == tv.LETHAL).all()
    climber = tv.costmap(layers, tv.RobotLimits(max_step=0.25, max_slope=45.0, height=0.8, max_roughness=1.0))[there]
    assert (climber == tv.FREE).mean() > 0.7


def test_the_second_flight_of_a_stair_starts_at_its_landing(tmp_path: Path) -> None:
    back = flight(3.0, 1.36, 8, way=-1.0) + np.array([0.0, 1.8, 0.0])
    layers = with_points(tmp_path / "both", np.vstack([flight(1.0, 0.0, 8), back]))
    assert np.nanmax(near(layers.values["ground_height"], layers, 1.5, 5.6)) > 2.0
    alone = with_points(tmp_path / "alone", back)  # in the air, with no way up to it
    assert np.isnan(near(alone.values["ground_height"], alone, 1.5, 5.6)).all()


@pytest.mark.parametrize("what", ["wall", "table", "board"])
def test_furniture_and_walls_are_not_stairs(tmp_path: Path, what: str) -> None:
    a, b = (g.ravel() for g in np.meshgrid(np.arange(0.0, 2.0, 0.03), np.arange(0.0, 1.5, 0.03)))
    pts = {"wall": np.c_[1.0 + a, np.full(len(a), 3.5), b], "table": np.c_[1.0 + a, 3.0 + b, np.full(len(a), 0.7)],
           "board": np.c_[1.0 + a / 4, 3.0 + b / 2, a / 7]}[what]  # 0.5 m long, 0.29 m up
    layers = with_points(tmp_path, pts)
    assert np.nanmax(np.r_[0.0, layers.values["ground_height"][~np.isnan(layers.values["ground_height"])]]) < 0.4
