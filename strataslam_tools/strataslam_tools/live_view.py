"""Live view of a StrataSLAM run in Rerun: the 3D map with each floor in its colour (or, layers of the same view
shown with their eye, coloured by height, or with the camera's colours when the map has them), the top view, the
level line (height of the robot over time, coloured by floor; with a barometer, its height too) and the
log of the run below them. With a camera, its image with the keypoints and the depth image used appear
next to the log.

ROS-free: `strataslam_ros/viewer.py` feeds it from the node's topics; anything that has poses, floor
states and floor clouds can. Needs the optional extra `viewer` (`pip install "rerun-sdk[numpy1]==0.45.0"`): the
extra `numpy1` brings a pyarrow that loads with the numpy 1.x of ROS 2 Jazzy.
"""

from __future__ import annotations

import bisect
import time
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

Points = NDArray[np.floating[Any]]

# Distinct colours, one per floor (cycled after ten floors); transitions in cyan and lost tracking in grey, in the level
# line and on the path (where the path is white on the floors): a ride the odometry did not see is the join of its two
# floors. `pose` takes floor -1 for a transition and LOST (-2) for lost tracking or a session whose floor is pending.
FLOOR_COLOURS = [(31, 119, 180), (255, 127, 14), (44, 160, 44), (214, 39, 40), (148, 103, 189),
                 (140, 86, 75), (227, 119, 194), (188, 189, 34), (23, 190, 207), (127, 127, 127)]
TRANSIT_COLOUR = (0, 220, 255)
LOST_COLOUR = (160, 160, 160)
LOST = -2
# The robot and its path must stand out on clouds of any floor colour.
ROBOT_COLOUR = (255, 215, 0)
# The IMU's angular velocity and acceleration, each axis a line (x red, y green, z blue, as the axes are drawn), in
# the IMU's own frame as it sends them. Averaged over 1 / IMU_PLOT_HZ: a 200-400 Hz IMU drawn sample by sample filled
# the recording and the plot with vibration.
IMU_AXIS_COLOURS = ((230, 60, 60), (60, 180, 75), (60, 120, 230))
IMU_PLOT_HZ = 20.0
PATH_COLOUR = (245, 245, 245)
SENSOR_COLOUR = (255, 64, 255)  # what the sensors see right now (and the barometer in the level line)
# Keypoints of the camera view by what the tracking did with them (`use` of strataslam_msgs/CameraView).
KEYPOINT_CLASSES = [(0, "unmatched", (230, 40, 40)), (1, "matched, rejected", (255, 140, 0)),
                    (2, "used for tracking", (40, 220, 40)), (3, "kept for loop closures", (0, 200, 255))]
# The views fit what is drawn: the live scan (far returns that change every frame) is cut to the map's extent
# plus this margin, so the framing follows the map and does not jump with each scan.
SENSOR_MARGIN_M = 1.0
# The robot in 3D is a map pin: a pole from where it is up to just above the cloud over it, and at its top the mark,
# where no cloud hides it (at the robot's height the floor's and the walls' points covered it). The pole's lower end is
# the robot's place, its floor the level it is on. It rises POLE_ABOVE_M above the highest point mapped within
# PIN_RADIUS_M of the robot (cells of PIN_CELL_M), not above the whole map: on the ground floor of a tall building the
# pole crossed every floor above even where none was over the robot.
POLE_ABOVE_M = 0.5
PIN_CELL_M = 1.0
PIN_RADIUS_M = 1.5
PIN_SAMPLE = 200_000  # points of a floor that its columns' heights are taken from
POLE_RADIUS = 3.0  # UI points: the pole finds the robot from afar, a line keeping its look at any zoom
# The robot: a flat arrowhead with a notch at its back (a navigation app's), centred on where it is and pointing where
# it faces, wholly in the scene's units: the camera's distance scales all of it alike. An arrow from a ball, its
# length in metres and the ball and its thickness in UI points (Rerun sizes only radii in UI points), grew long and
# thin up close and short and fat from afar, and in the top view dwarfed the ball or vanished under it. In 3D it is
# filled, ROBOT_MARK_M long, with a thin dark outline that keeps it apart from light clouds. In the top view, which
# frames the whole map, it is an outline TOPDOWN_MARK_SHARE of what the view draws long (at least ROBOT_MARK_M); an
# invisible frame round the map, as far out as the mark reaches, keeps it from moving the framing (one pointing out of
# the map at its edge zoomed the view out and in as the robot turned). Without a direction yet, an octagon. In 3D it is
# the head of the robot's pin (POLE_ABOVE_M).
ROBOT_MARK_M = 1.5
TOPDOWN_MARK_SHARE = 0.04
OUTLINE_RADIUS = 1.5  # UI points
OUTLINE_COLOUR = (40, 40, 40)
# The top view has no filled shapes: the outline is drawn yellow over a wider dark one, a dark border either side.
TOPDOWN_MARK_RADIUS, TOPDOWN_BORDER_RADIUS = 2.5, 4.0  # UI points
# A ball at the pin's foot, where the robot is: in metres too, about a robot's size.
ROBOT_BASE_M = 0.3
# The arrowhead in the robot's frame (x forward, y left), in lengths of the mark: tip, back left, notch, back right.
ARROWHEAD = np.array([(0.55, 0.0), (-0.45, 0.375), (-0.15, 0.0), (-0.45, -0.375)])
OCTAGON = 0.4 * np.array([(np.cos(a), np.sin(a)) for a in np.arange(8) * np.pi / 4])
# Top view layering (Rerun draws 2D points above lines by default): clouds, live scan, path, transitions, robot.
DRAW_SENSOR, DRAW_PATH, DRAW_TRANSITION, DRAW_ROBOT = 35.0, 40.0, 45.0, 50.0
# Where floors join: a transition's arrival (labelled with its type and height) and its departure, in UI points.
ARRIVAL_RADIUS, DEPARTURE_RADIUS = 8.0, 5.0
RIDE_SHARE = 0.5  # a join that climbs this share of the transition's height is a ride the odometry did not see
KEYPOINT_RADIUS = 3.0  # UI points
LEVEL_JOIN_S = 1e-3  # s after a change of floor at which the level line of the series just left stops
PATH_PERIOD_S = 0.25  # the paths are re-sent at most this often (wall clock): they grow with the run
JOIN_WINDOW_S = 10.0  # s: a join meets a floor's path or a transition's trail only at a point this near its time (a floor
# reached gets its first keyframe once the transition settles, 3 s after on a Summit XL elevator recording)
# s: a floor's path corrects the end of a transition's trail (the part of a climb that joined the floor, a floor reached)
# when it has a point this near that end in time.
CUT_WINDOW_S = 2.0
TRANSIT_MARGIN_S = 0.5  # s around a floor's keyframes whose transition poses its path replaces (a keyframe's spacing)
TOPDOWN_MAX_POINTS = 300_000
# Points of one floor sent to the 3D views (each tab): a floor of a 1 km drive has 9 million, more than the viewer
# and the graphics card take every refresh.
WORLD_MAX_POINTS = 1_500_000
# The height colours span the lowest to the highest point mapped so far; when that range grows by more than this, every
# floor is coloured again, so that one height has one colour across the map.
HEIGHT_RECOLOUR_M = 0.5
# StrataSLAM's height colours, those of its videos and logo, low to high: blue, cyan, aqua green, magenta. None near
# black: it would vanish on the viewer's dark background.
HEIGHT_STOPS = np.array([[0, 90, 200], [0, 220, 255], [0, 255, 170], [235, 70, 255]], dtype=np.float64)


def height_colours(z: NDArray[np.float32], lo: float, hi: float) -> NDArray[np.uint8]:
    """StrataSLAM's height colours (HEIGHT_STOPS, blue low, magenta high, linear between them) of heights between lo
    and hi: N x 3 RGB."""
    x = np.clip((np.asarray(z, dtype=np.float64) - lo) / max(hi - lo, 1e-6), 0.0, 1.0) * (len(HEIGHT_STOPS) - 1)
    i = np.clip(x.astype(int), 0, len(HEIGHT_STOPS) - 2)
    f = (x - i)[:, None]
    rgb: NDArray[np.uint8] = np.rint(HEIGHT_STOPS[i] * (1.0 - f) + HEIGHT_STOPS[i + 1] * f).astype(np.uint8)
    return rgb


def robot_mark(heading: tuple[float, float] | None) -> NDArray[np.float64]:
    """The robot's mark, unit length, centred on it (N x 2, map frame, x y): the arrowhead turned to `heading` (a
    horizontal direction, any length), or the octagon without one."""
    if heading is None or float(np.hypot(*heading)) <= 1e-6:
        return OCTAGON.copy()
    c, s = np.asarray(heading, dtype=np.float64) / float(np.hypot(*heading))
    rot: NDArray[np.float64] = ARROWHEAD @ np.array([[c, s], [-s, c]])
    return rot


def column_tops(points: NDArray[np.float32], cell: float, sample: int) -> dict[tuple[int, int], float]:
    """The highest point of a cloud in each cell of `cell` metres (x, y), from at most `sample` of its points; the
    top 0.5 % of heights is left out, so that a stray point does not lift the robot's pin."""
    p = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(p) > sample:
        p = p[:: int(np.ceil(len(p) / sample))]
    if not len(p):
        return {}
    p = p[p[:, 2] <= np.percentile(p[:, 2], 99.5)]
    ij = np.floor(p[:, :2] / cell).astype(np.int64)
    keys, inverse = np.unique(ij, axis=0, return_inverse=True)
    tops = np.full(len(keys), -np.inf)
    np.maximum.at(tops, inverse.reshape(-1), p[:, 2])
    return {(int(i), int(j)): float(z) for (i, j), z in zip(keys, tops)}


def mark_triangles(n: int) -> list[tuple[int, int, int]]:
    """A fan from the first vertex: the arrowhead's two halves either side of the notch (4 vertices), or the octagon."""
    return [(0, i, i + 1) for i in range(1, n - 1)]


def floor_colour(floor: int) -> tuple[int, int, int]:
    if floor >= 0:
        return FLOOR_COLOURS[floor % len(FLOOR_COLOURS)]
    return LOST_COLOUR if floor == LOST else TRANSIT_COLOUR


def fused_building(map_dir: Path) -> tuple[NDArray[np.float32], NDArray[np.uint8], list[str]] | None:
    """The building `strataslam fuse` made of a saved map (`<map>/fused/`, also written at save time with
    `output.fuse_on_save`): every floor's cloud placed by the fusion, each point in its floor's colour, and the fusion's
    warnings (a rejected transition, an ambiguous stacking: where the building may be wrong). None when the map was
    not fused."""
    import yaml

    from strataslam_tools import mapio

    placed = mapio.read_fused(map_dir)
    if not placed:
        return None
    points: list[NDArray[np.float32]] = []
    colours: list[NDArray[np.uint8]] = []
    for f in mapio.read_manifest(map_dir)["floors"]:
        floor, cloud = int(f["id"]), Path(map_dir) / f["dir"] / "floor_cloud.pcd"
        if floor not in placed or not cloud.exists():
            continue
        theta, t = placed[floor]
        p, _ = mapio.read_pcd(cloud)
        points.append(mapio.apply_pose4(theta, t, p).astype(np.float32))
        colours.append(np.tile(np.array(floor_colour(floor), dtype=np.uint8), (len(p), 1)))
    report = Path(map_dir) / "fused" / "fusion_report.yaml"
    doc = yaml.safe_load(report.read_text()) if report.exists() else None
    warnings = [str(w) for w in ((doc or {}).get("warnings") or [])]
    if not points:
        return np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.uint8), warnings
    return np.concatenate(points), np.concatenate(colours), warnings


def _floor_name(floor: int) -> str:
    return f"floor_{floor}" if floor >= 0 else ("lost" if floor == LOST else "transition")


def _rerun() -> Any:
    try:
        import rerun as rr
    except ImportError as e:
        raise SystemExit(f"the live view needs Rerun ({e}): pip install \"rerun-sdk[numpy1]==0.45.0\"") from e
    return rr


class LiveView:
    """One Rerun recording. Times are the stamps of the data in seconds, shown from the first one."""

    def __init__(self, app_id: str = "StrataSLAM", spawn: bool = True, save: Path | None = None) -> None:
        self.rr = rr = _rerun()
        rr.init(app_id)
        if save is not None:
            rr.save(str(save))
        elif spawn:
            rr.spawn()
        self._camera = False
        self._imu = False  # the IMU plots appear with its first sample
        self._imu_window: tuple[float, NDArray[np.float64], int] | None = None  # start, sum of (gyro, accel), count
        # The fused building of the saved map (points, colours), in a 3D tab of its own once the map is saved.
        self._fused: tuple[NDArray[np.float32], NDArray[np.uint8]] | None = None
        self._floor_clouds: dict[int, NDArray[np.float32]] = {}  # latest cloud of each floor (sent again on reopen)
        self._columns: dict[int, dict[tuple[int, int], float]] = {}  # each floor's highest point per cell (the pin)
        # What the top view draws of each floor: its box (top-view coordinates, every point), what the view frames.
        self._topdown_boxes: dict[int, tuple[NDArray[np.float32], NDArray[np.float32]]] = {}
        self._floor_colours: dict[int, NDArray[np.uint8]] = {}  # the camera's colours of those clouds, when they have
        self._colour = False  # some cloud came with colours: the tab "3D: colour" is in the layout
        self._send_static()
        self._baro_styled = False
        self._strips: dict[int, list[list[tuple[float, float, float]]]] = {}  # floor -> path pieces
        self._transit_t: list[list[float]] = []  # the stamps of the points of the transitions' pieces (floor -1)
        # The trail as drawn (_drawn_transit), worked out again only once the paths have changed since (_version).
        self._version = 0
        self._trail: tuple[list[list[tuple[float, float, float]]], list[list[float]]] = ([], [])
        self._trail_version = -1
        # Every pose drawn, by stamp: what a floor's path corrected at a keyframe is the keyframe less the pose then.
        self._pose_t: list[float] = []
        self._pose_xyz: list[tuple[float, float, float]] = []
        # The floors' paths by stamp (_floor_point_near), sorted again once a floor's path came (_paths_version).
        self._paths_version = 0
        self._index: tuple[list[float], list[tuple[float, float, float]]] = ([], [])
        self._index_version = -1
        self._last_floor: int | None = None
        # Where the floor changed (time, floor left, floor reached, last pose before, first pose after), drawn as a
        # transition from the path left to the path reached. An elevator ride the odometry did not see (the cabin does
        # not move against the LiDAR) is all here: its height comes at once.
        self._joins: list[tuple[float, int, int, tuple[float, float, float], tuple[float, float, float]]] = []
        self._last_xyz: tuple[float, float, float] | None = None
        self._heading: tuple[float, float] | None = None  # the last direction the robot faced (kept while unknown)
        # The stamps of each floor's optimized path, piece by piece as in _strips: where a join meets it.
        self._path_times: dict[int, list[list[float]]] = {}
        # The transitions that changed floor, as the node closed them: (time, type, from, to, height).
        self._transitions: list[tuple[float, str, int, int, float | None]] = []
        self._t0: float | None = None
        self._series: set[int] = set()
        self._last_path_wall = 0.0
        self._dirty = False
        self._z_top: float | None = None  # highest and lowest points mapped so far (ends of the robot's pole)
        self._z_bottom: float | None = None
        self._map_lo: NDArray[np.float32] | None = None  # extent of the map drawn so far (live scan is cut to it)
        self._map_hi: NDArray[np.float32] | None = None
        self._height_range: tuple[float, float] | None = None  # range of the height colours sent so far

    def _send_static(self) -> None:
        rr = self.rr
        self._send_blueprint(camera=self._camera)
        rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        self._height_range = None  # a new window: the height colours are sent again with the clouds
        rr.log("camera", rr.AnnotationContext(KEYPOINT_CLASSES), static=True)  # colour and name of each `use`

    def reopen(self) -> None:
        """A new window after the user closed the previous one: the layout, the floor clouds and the paths are sent
        again (they are static, latest only); the history of the timeline (the level line, the log) is not."""
        self.rr.spawn()
        self._send_static()
        self._series.clear()  # styles of the level line, sent again with the next value
        self._baro_styled = False
        for floor, p in self._floor_clouds.items():
            self._log_floor_cloud(floor, p)
        self._log_fused()
        self._log_height_layer()
        self._log_colour_layer()
        self._dirty = True
        self.flush_paths()

    def _send_blueprint(self, camera: bool) -> None:
        """The layout. With a camera, its views share the bottom row with the log (sent again on its first frame)."""
        import rerun.blueprint as rrb

        log = rrb.TextLogView(origin="/events", name="Log")
        bottom: Any = log
        if camera:
            bottom = rrb.Horizontal(
                log,
                rrb.Spatial2DView(origin="/camera", name="Camera: green used, orange rejected, red unmatched, cyan for loops"),
                rrb.Spatial2DView(origin="/depth", name="Depth used"),
                column_shares=[2, 1, 1],
            )
        # One 3D view, so that one camera looks at every layer of the map: each floor in its colour (`floors`, shown),
        # coloured by height (`height`) and with the camera's colours (`colour`, when the map has them), the last two
        # hidden; the eye of each in the panel shows or hides it.
        live: Any = rrb.Spatial3DView(origin="/world", name="3D (layers in the panel: floors, height, colour)",
                                      overrides={"world/height": rrb.EntityBehavior(visible=False),
                                                 "world/colour": rrb.EntityBehavior(visible=False)})
        if self._fused is not None:
            # Once the map is saved and fused: its building in a tab of its own, in front; the live map, as the
            # odometry left it, one tab behind to compare (Rerun 0.22 cannot hide the floors under `world` for it).
            live = rrb.Tabs(rrb.Spatial3DView(origin="/fused", name="Fused building (strataslam fuse)"), live,
                            active_tab=0)
        # The plots from the start of the run up to the time shown, fitted to the data as it comes (by default a
        # plot followed the time panel's range, a few seconds around the cursor).
        whole_run = rrb.TimeAxis(link=rrb.components.LinkAxis.Independent,
                                 view_range=self.rr.TimeRange(start=rrb.TimeRangeBoundary.infinite(),
                                                              end=rrb.TimeRangeBoundary.cursor_relative()))
        side: list[Any] = [rrb.Spatial2DView(origin="/topdown", name="Top view"),
                           rrb.TimeSeriesView(origin="/levels", name="Level line (z over time)", axis_x=whole_run,
                                              plot_legend=rrb.PlotLegend(corner=rrb.Corner2D.LeftBottom))]
        if self._imu:
            side += [rrb.TimeSeriesView(origin="/imu/gyro", name="IMU angular velocity (rad/s)", axis_x=whole_run,
                                        plot_legend=rrb.PlotLegend(corner=rrb.Corner2D.LeftBottom)),
                     rrb.TimeSeriesView(origin="/imu/accel", name="IMU acceleration (m/s²)", axis_x=whole_run,
                                        plot_legend=rrb.PlotLegend(corner=rrb.Corner2D.LeftBottom))]
        self.rr.send_blueprint(rrb.Blueprint(
            rrb.Vertical(
                rrb.Horizontal(
                    live,
                    rrb.Vertical(*side, row_shares=[3, 2, 2, 2] if self._imu else [3, 2]),
                    column_shares=[3, 2],
                ),
                bottom,
                # The log and the camera's images in a short row: the room goes to the 3D view.
                row_shares=[5, 2] if camera else [6, 1],
            ),
            # Left panel open: its entity tree has an eye per item to show or hide it (all floor clouds at
            # once with `floors`, or one floor, the path, the robot); the selection panel stays closed.
            rrb.BlueprintPanel(state="expanded"),
            rrb.SelectionPanel(state="collapsed"),
            # The time panel folded to its play bar: its streams (when each floor, transition and log line happened)
            # unfold from it.
            rrb.TimePanel(state="collapsed"),
        ))

    # ---- time and plots ----

    def _time(self, t: float) -> None:
        if self._t0 is None:
            self._t0 = t
        t -= self._t0  # seconds since the start of the run, not a date
        self.rr.set_time("time", duration=t)

    def _scalar(self, path: str, value: float) -> None:
        self.rr.log(path, self.rr.Scalars(value))

    def _series_style(self, path: str, colour: tuple[int, int, int], name: str) -> None:
        self.rr.log(path, self.rr.SeriesLines(colors=[colour], names=[name]), static=True)

    @staticmethod
    def _series_path(floor: int) -> str:
        return f"levels/{_floor_name(floor)}"

    def _radius(self, ui_points: float) -> Any:
        return self.rr.Radius.ui_points(ui_points)

    # ---- data ----

    def pose(self, t: float, xyz: tuple[float, float, float], floor: int,
             heading: tuple[float, float] | None = None) -> None:
        """A robot position in the map frame; `floor` -1 while in a transition or lost. `heading`: where it faces, a
        horizontal direction in the map frame (x, y), drawn as an arrow from the ball; none, no arrow."""
        rr = self.rr
        self._time(t)
        colour = floor_colour(floor)
        x, y, z = xyz
        over = self._column_top(x, y)
        top = max(z, over if over is not None else z) + POLE_ABOVE_M
        rr.log("world/robot/pole", rr.LineStrips3D([[(x, y, z), (x, y, top)]], colors=[ROBOT_COLOUR],
                                                   radii=self._radius(POLE_RADIUS)))
        rr.log("world/robot/base", rr.Points3D([xyz], colors=[ROBOT_COLOUR], radii=[ROBOT_BASE_M]))  # metres
        if heading is not None and float(np.hypot(*heading)) > 1e-6:
            self._heading = heading
        shape = robot_mark(self._heading)
        m3 = shape * ROBOT_MARK_M + (x, y)
        rr.log("world/robot/mark", rr.Mesh3D(vertex_positions=[(u, v, top) for u, v in m3],
                                             triangle_indices=mark_triangles(len(shape)),
                                             vertex_colors=[ROBOT_COLOUR] * len(shape)))
        rr.log("world/robot/outline", rr.LineStrips3D([[(u, v, top) for u, v in np.vstack([m3, m3[:1]])]],
                                                      colors=[OUTLINE_COLOUR], radii=self._radius(OUTLINE_RADIUS)))
        m2 = shape * self._topdown_mark_m() + (x, y)
        outline = [[(u, -v) for u, v in np.vstack([m2, m2[:1]])]]
        rr.log("topdown/robot/border", rr.LineStrips2D(outline, colors=[OUTLINE_COLOUR],
                                                       radii=self._radius(TOPDOWN_BORDER_RADIUS),
                                                       draw_order=DRAW_ROBOT - 1.0))
        rr.log("topdown/robot/mark", rr.LineStrips2D(outline, colors=[ROBOT_COLOUR],
                                                     radii=self._radius(TOPDOWN_MARK_RADIUS), draw_order=DRAW_ROBOT))
        if floor != self._last_floor:  # a new piece of path, joined to the last one as a transition
            if self._last_floor is not None:
                # The level line goes on without a gap: the line of the series just left reaches this pose (a
                # transition's line climbs to the floor it ends on) and stops right after it, so that it is not drawn
                # across the time until that floor is reached again.
                left = self._series_path(self._last_floor)
                self._scalar(left, z)
                self._time(t + LEVEL_JOIN_S)
                rr.log(left, rr.Clear(recursive=False))
                self._time(t)
                if self._last_xyz is not None:
                    self._joins.append((t, self._last_floor, floor, self._last_xyz, (x, y, z)))
            self._strips.setdefault(floor, []).append([])
            if floor == -1:
                self._transit_t.append([])
            self._last_floor = floor
        self._strips[floor][-1].append(xyz)
        i = bisect.bisect_right(self._pose_t, t)  # two sources can come a little out of order
        self._pose_t.insert(i, t)
        self._pose_xyz.insert(i, xyz)
        self._version += 1
        self._last_xyz = (x, y, z)
        if floor == -1:
            self._transit_t[-1].append(t)
        self._dirty = True
        series = self._series_path(floor)
        if floor not in self._series:
            self._series.add(floor)
            label = f"floor {floor}" if floor >= 0 else ("tracking lost" if floor == LOST else "transition")
            self._series_style(series, colour, label)
        self._scalar(series, z)
        if time.monotonic() - self._last_path_wall >= PATH_PERIOD_S:
            self.flush_paths()

    def flush_paths(self) -> None:
        """Sends the paths travelled so far (they are sent at most every PATH_PERIOD_S while posing)."""
        if not self._dirty:
            return
        rr = self.rr
        # Static (latest only): the whole path is re-sent as it grows, and keeping every version for the
        # timeline would take gigabytes on a long run. The robot, the level line and the log keep their history.
        floors = set(self._strips) | ({-1} if self._joins else set())  # the joins are drawn with the transitions
        for floor in floors:
            name = _floor_name(floor)
            pieces = [s for s in self._strips.get(floor, []) if len(s) >= 2]
            colour = PATH_COLOUR if floor >= 0 else floor_colour(floor)
            if floor == -1:
                pieces = [s for s in self._drawn()[0] if len(s) >= 2]
                pieces = pieces + [[self._path_point(a, t, p), self._path_point(b, t, q)] for t, a, b, p, q in self._joins]
                pieces = pieces + self._cut_joins()
            rr.log(f"world/path/{name}", rr.LineStrips3D(pieces, colors=[colour], radii=self._radius(2.0)),
                   static=True)
            rr.log(f"topdown/path/{name}", rr.LineStrips2D([[(x, -y) for x, y, _ in s] for s in pieces],
                                                           colors=[colour], radii=self._radius(2.0),
                                                           draw_order=DRAW_PATH), static=True)
        arrivals, labels, departures = self._transition_marks()
        if arrivals:
            rr.log("world/transitions/arrival", rr.Points3D(arrivals, colors=[TRANSIT_COLOUR], labels=labels,
                                                            radii=self._radius(ARRIVAL_RADIUS)), static=True)
            rr.log("world/transitions/departure", rr.Points3D(departures, colors=[TRANSIT_COLOUR],
                                                              radii=self._radius(DEPARTURE_RADIUS)), static=True)
            rr.log("topdown/transitions/arrival", rr.Points2D([(x, -y) for x, y, _ in arrivals], colors=[TRANSIT_COLOUR],
                                                              labels=labels, radii=self._radius(ARRIVAL_RADIUS),
                                                              draw_order=DRAW_TRANSITION), static=True)
            rr.log("topdown/transitions/departure", rr.Points2D([(x, -y) for x, y, _ in departures],
                                                                colors=[TRANSIT_COLOUR],
                                                                radii=self._radius(DEPARTURE_RADIUS),
                                                                draw_order=DRAW_TRANSITION), static=True)
        self._last_path_wall = time.monotonic()
        self._dirty = False

    def transition(self, t: float, kind: str, from_floor: int, to_floor: int, dz: float | None) -> None:
        """A transition the map recorded from one floor to another (/strataslam/transitions), `dz` its height when
        it was measured: its departure and arrival are marked, the arrival labelled, where the path joins the two
        floors."""
        if from_floor != to_floor:
            self._transitions.append((t, kind, from_floor, to_floor, dz))
            self._dirty = True

    def _transition_marks(self) -> tuple[list[tuple[float, float, float]], list[str], list[tuple[float, float, float]]]:
        """Arrivals with their labels, and departures. The arrival is where the join into the floor reached ends (the
        join nearest in time to the node's message); the departure is the foot of that join when it climbs most of the
        transition's height (a ride the odometry did not see), or else where the robot left the floor it came from
        (the top or the foot of the stairs or the ramp)."""
        arrivals: list[tuple[float, float, float]] = []
        labels: list[str] = []
        departures: list[tuple[float, float, float]] = []
        for t, kind, a, b, dz in self._transitions:
            cands = [j for j in self._joins if j[2] == b and j[1] < 0 and abs(j[0] - t) <= 60.0]
            if not cands:
                continue
            tj, ja, jb, p0, q0 = min(cands, key=lambda j: abs(j[0] - t))
            p, q = self._path_point(ja, tj, p0), self._path_point(jb, tj, q0)
            arrivals.append(q)
            labels.append(f"{kind} {a}\u2192{b}" + ("" if dz is None else f" {dz:+.2f} m"))
            # A ride the odometry did not see climbs in the join (most of the height the node measured): it left from
            # the join's foot, in the cabin. Stairs or a ramp climb along the trail: they left where the robot left
            # the floor it came from, the latest join from that floor into the transition.
            left = [j for j in self._joins if j[1] == a and j[2] < 0 and j[0] <= tj]
            if dz is None or abs(q[2] - p[2]) >= RIDE_SHARE * abs(dz) or not left:
                departures.append(p)
            else:
                lt, _, lb, _, lq = max(left, key=lambda j: j[0])
                departures.append(self._path_point(lb, lt, lq))
        return arrivals, labels, departures

    def _floor_point_between(self, t0: float, t1: float, nearest: float) -> tuple[float, float, float] | None:
        """The point of any floor's optimized path stamped within [t0, t1], the nearest in time to `nearest`."""
        found = self._floor_point_near(t0, t1, nearest)
        return None if found is None else found[1]

    def _floor_point_near(self, t0: float, t1: float,
                          nearest: float) -> tuple[float, tuple[float, float, float]] | None:
        """The stamp and the point of any floor's optimized path within [t0, t1], the nearest in time to `nearest`."""
        if self._index_version != self._paths_version:  # every point of the floors' paths, by stamp
            pairs = sorted((s, point) for floor, stamps in self._path_times.items()
                           for piece, times in zip(self._strips.get(floor, []), stamps)
                           for point, s in zip(piece, times))
            self._index = ([s for s, _ in pairs], [point for _, point in pairs])
            self._index_version = self._paths_version
        stamps, points = self._index
        lo, hi = bisect.bisect_left(stamps, t0), bisect.bisect_right(stamps, t1)
        if lo >= hi:
            return None
        i = bisect.bisect_left(stamps, nearest, lo, hi)
        k = min((j for j in (i - 1, i) if lo <= j < hi), key=lambda j: abs(stamps[j] - nearest))
        return stamps[k], points[k]

    def _drawn(self) -> tuple[list[list[tuple[float, float, float]]], list[list[float]]]:
        """The trail as drawn (_drawn_transit), worked out once for every change of the paths."""
        if self._trail_version != self._version:
            self._trail = self._drawn_transit()
            self._trail_version = self._version
        return self._trail

    def _drawn_transit(self) -> tuple[list[list[tuple[float, float, float]]], list[list[float]]]:
        """The transitions' trail as drawn, with its stamps: each piece moved by the correction the floors' optimized
        paths made next to it. The trail is the poses as they came; a floor's path, next to it in time (within
        CUT_WINDOW_S), is where the floor's loop closures put the robot, and how far that is from the pose drawn at the
        same time is what the graph corrected there. Each end of a piece takes the correction next to it, shared out
        along the piece by time, so a trail that drifted (a ramp up 3.7 m too high on a recorded round trip, the
        floor reached put right by its loop closures) leaves the one path and reaches the other instead of hanging
        off them. What the robot moved is not corrected: an elevator ride the odometry did not see stays the join it
        is. An end with no path near keeps its pose (the live piece, where the robot is)."""
        pieces: list[list[tuple[float, float, float]]] = []
        stamps: list[list[float]] = []
        for piece, times in zip(self._strips.get(-1, []), self._transit_t):
            if not piece:  # the live piece, before its first pose
                pieces.append(list(piece))
                stamps.append(list(times))
                continue
            t0, t1 = times[0], times[-1]
            d0 = self._correction(t0 - CUT_WINDOW_S, t0, t0)
            d1 = self._correction(t1, t1 + CUT_WINDOW_S, t1)
            span = t1 - t0
            bent = []
            for point, s in zip(piece, times):
                w = (s - t0) / span if span > 0.0 else 0.0
                q = np.asarray(point, dtype=float) + (1.0 - w) * d0 + w * d1
                bent.append((float(q[0]), float(q[1]), float(q[2])))
            pieces.append(bent)
            stamps.append(list(times))
        return pieces, stamps

    def _correction(self, t0: float, t1: float, nearest: float) -> NDArray[np.float64]:
        """What the floors' optimized paths corrected at their point within [t0, t1] nearest in time to `nearest`: that
        point less the pose drawn at its stamp. Zero with no such point, or no pose drawn then."""
        found = self._floor_point_near(t0, t1, nearest)
        if found is None or not self._pose_t:
            return np.zeros(3)
        s, point = found
        i = bisect.bisect_right(self._pose_t, s)  # the pose drawn at the keyframe's stamp (a tie: the later)
        j = min((k for k in (i - 1, i) if 0 <= k < len(self._pose_t)), key=lambda k: (abs(self._pose_t[k] - s), -k))
        if abs(self._pose_t[j] - s) > TRANSIT_MARGIN_S:
            return np.zeros(3)
        return np.subtract(point, self._pose_xyz[j])

    def _cut_joins(self) -> list[list[tuple[float, float, float]]]:
        """Where a floor's path took over part of a transition's trail (stairs whose lower half joined the floor
        reached), the trail as drawn and the path meet at the cut, a step apart: what the robot moved between the last
        pose of the one and the first keyframe of the other. They are joined there, so that the path goes on."""
        joins: list[list[tuple[float, float, float]]] = []
        for piece, times in zip(*self._drawn()):
            if not piece or not times:
                continue
            before = self._floor_point_between(times[0] - CUT_WINDOW_S, times[0], times[0])
            if before is not None and before != piece[0]:
                joins.append([before, piece[0]])
            after = self._floor_point_between(times[-1], times[-1] + CUT_WINDOW_S, times[-1])
            if after is not None and after != piece[-1]:
                joins.append([piece[-1], after])
        return joins

    def _path_point(self, floor: int, t: float, pose: tuple[float, float, float]) -> tuple[float, float, float]:
        """Where a join at time `t` meets `floor`: the point nearest in time of the floor's optimized path, or of the
        transitions' trail as drawn, within JOIN_WINDOW_S, or else the pose drawn then (a floor with no path yet, lost
        tracking, a trail a floor's path took). The floor
        state and the odometry's jump at the end of a ride do not arrive together: the first pose on the new floor can
        still be at the old height, or the last of the transition already at the new one (and then taken by the
        floor's path)."""
        best: tuple[float, tuple[float, float, float]] | None = None
        # A floor's optimized path, or the transitions' trail as drawn (what a floor's path took is no longer in it).
        if floor >= 0:
            strips, stamps = self._strips.get(floor, []), self._path_times.get(floor, [])
        else:
            strips, stamps = self._drawn() if floor == -1 else ([], [])
        for piece, times in zip(strips, stamps):
            for point, s in zip(piece, times):
                if abs(s - t) <= JOIN_WINDOW_S and (best is None or abs(s - t) < best[0]):
                    best = (abs(s - t), point)
        return pose if best is None else best[1]

    def floor_path(self, floor: int, pieces: list[list[tuple[float, float, float]]],
                   spans: list[tuple[float, float]] | None = None, times: list[list[float]] | None = None) -> None:
        """The optimized path of a floor (its keyframes, in pieces: one per visit), in the common frame. It replaces
        what the poses drew there, which a loop closure leaves with the drift it corrected; the poses that follow
        continue it from its last keyframe. `spans`, the first and last stamp of each piece: what the poses drew
        as a transition over that time is the floor's now (a transition that ended on a floor, or the part of a
        climb that joined it), and is no longer drawn twice. `times`, the stamp of every point: where the floor
        changes are joined to it."""
        if times is not None:
            times = [list(ts) for q, ts in zip(pieces, times) if q]
        pieces = [list(q) for q in pieces if q]
        if not pieces:
            return
        if times is not None:
            self._path_times[floor] = times
        self._paths_version += 1
        if spans:
            self._drop_transit(spans)
        if floor == self._last_floor:
            pieces.append([pieces[-1][-1]])  # the live tail, from the last keyframe
        self._strips[floor] = pieces
        self._version += 1
        self._dirty = True

    def _drop_transit(self, spans: list[tuple[float, float]]) -> None:
        """Removes from the transitions' pieces the points stamped within `spans`, splitting a piece where they go."""
        old = self._strips.get(-1)
        if not old:
            return
        strips: list[list[tuple[float, float, float]]] = []
        times: list[list[float]] = []
        for xyz, ts in zip(old, self._transit_t):
            keep_xyz: list[tuple[float, float, float]] = []
            keep_t: list[float] = []
            for p, t in zip(xyz, ts):
                if any(t0 - TRANSIT_MARGIN_S <= t <= t1 + TRANSIT_MARGIN_S for t0, t1 in spans):
                    if keep_xyz:
                        strips.append(keep_xyz)
                        times.append(keep_t)
                    keep_xyz, keep_t = [], []
                else:
                    keep_xyz.append(p)
                    keep_t.append(t)
            if keep_xyz or (xyz is old[-1] and self._last_floor == -1):  # the live piece goes on being drawn
                strips.append(keep_xyz)
                times.append(keep_t)
        self._strips[-1] = strips
        self._transit_t = times
        self._version += 1
        self._dirty = True

    def floor_cloud(self, t: float, floor: int, points: Points, colours: NDArray[np.uint8] | None = None) -> None:
        """The cloud of one floor in the common frame (N x 3), with the camera's colours (N x 3 RGB) when the map has
        them; replaces the previous one of that floor (static, latest only: every refresh carries the whole floor)."""
        self._time(t)
        p = np.asarray(points, dtype=np.float32).reshape(-1, 3)
        if colours is not None and len(colours) == len(p):
            self._colour = True
            self._floor_colours[floor] = np.asarray(colours, dtype=np.uint8).reshape(-1, 3)
        if len(p):
            bottom, top = (float(v) for v in np.percentile(p[:, 2], [1, 99]))  # stray points do not stretch the pole
            self._z_top = top if self._z_top is None else max(self._z_top, top)
            self._z_bottom = bottom if self._z_bottom is None else min(self._z_bottom, bottom)
            lo, hi = np.percentile(p, [1, 99], axis=0).astype(np.float32)
            self._map_lo = lo if self._map_lo is None else np.minimum(self._map_lo, lo)
            self._map_hi = hi if self._map_hi is None else np.maximum(self._map_hi, hi)
        self._floor_clouds[floor] = p
        self._columns[floor] = column_tops(p, PIN_CELL_M, PIN_SAMPLE)
        self._recolour_heights()
        self._log_floor_cloud(floor, p)
        self._log_height_layer()
        if floor in self._floor_colours:
            self._log_colour_layer()

    def _column_top(self, x: float, y: float) -> float | None:
        """The highest point mapped over (x, y), within PIN_RADIUS_M, on any floor; None where nothing is."""
        r = int(np.ceil(PIN_RADIUS_M / PIN_CELL_M))
        ix, iy = int(np.floor(x / PIN_CELL_M)), int(np.floor(y / PIN_CELL_M))
        tops = [c[(i, j)] for c in self._columns.values()
                for i in range(ix - r, ix + r + 1) for j in range(iy - r, iy + r + 1) if (i, j) in c]
        return max(tops) if tops else None

    def _topdown_box(self) -> tuple[NDArray[np.float32], NDArray[np.float32]] | None:
        """The box of every floor the top view draws (its coordinates), stray points included: what it frames."""
        if not self._topdown_boxes:
            return None
        los, his = zip(*self._topdown_boxes.values())
        return np.min(los, axis=0), np.max(his, axis=0)

    def _topdown_mark_m(self) -> float:
        box = self._topdown_box()
        return max(ROBOT_MARK_M, TOPDOWN_MARK_SHARE * float(np.max(box[1] - box[0]))) if box else ROBOT_MARK_M

    def _log_topdown_frame(self) -> None:
        """The top view's invisible frame: what it draws of the map and the robot mark's reach round it (see
        ROBOT_MARK_M). Its two corners as lines of no length: Rerun frames lines as they are, where round two points
        it left as much room again, and these draw nothing (a transparent box still showed its outline)."""
        box = self._topdown_box()
        if box is None:
            return
        m = self._topdown_mark_m()
        lo, hi = box[0] - m, box[1] + m
        self.rr.log("topdown/frame", self.rr.LineStrips2D([[lo, lo], [hi, hi]], colors=[(0, 0, 0, 0)], radii=0.0),
                    static=True)

    def _recolour_heights(self) -> bool:
        """Whether the range of the map's heights moved enough to colour every floor again (and takes it)."""
        if self._z_bottom is None or self._z_top is None:
            return False
        lo, hi = self._z_bottom, self._z_top
        if self._height_range is not None and abs(lo - self._height_range[0]) < HEIGHT_RECOLOUR_M \
                and abs(hi - self._height_range[1]) < HEIGHT_RECOLOUR_M:
            return False
        self._height_range = (lo, hi)
        return True

    def _log_floor_cloud(self, floor: int, p: NDArray[np.float32]) -> None:
        rr = self.rr
        colour = floor_colour(floor)
        p = p[::max(1, len(p) // WORLD_MAX_POINTS)]
        rr.log(f"world/floors/floor_{floor}", rr.Points3D(p, colors=[colour], radii=self._radius(1.0)), static=True)
        step = max(1, len(p) // TOPDOWN_MAX_POINTS)
        q = p[::step, :2] * np.array([1.0, -1.0], dtype=np.float32)
        rr.log(f"topdown/floors/floor_{floor}", rr.Points2D(q, colors=[colour], radii=self._radius(1.0)), static=True)
        if len(q):
            self._topdown_boxes[floor] = (q.min(axis=0), q.max(axis=0))
            self._log_topdown_frame()

    # The layers `height` and `colour` are one entity each, every floor in it: Rerun 0.22 hides an entity from the
    # layout (they start hidden) but not the floors under a parent, and a layout sent again would reset the camera.

    def _log_colour_layer(self) -> None:
        """Every floor with the camera's colours (grey where no image saw it): the layer `colour`."""
        floors = [f for f in self._floor_clouds if f in self._floor_colours and len(self._floor_colours[f]) ==
                  len(self._floor_clouds[f])]
        if not floors:
            return
        p = np.concatenate([self._floor_clouds[f] for f in floors])
        c = np.concatenate([self._floor_colours[f] for f in floors])
        step = max(1, len(p) // WORLD_MAX_POINTS)
        self.rr.log("world/colour", self.rr.Points3D(p[::step], colors=c[::step], radii=self._radius(1.0)), static=True)

    def _log_height_layer(self) -> None:
        """Every floor coloured by height, one colour per height across the map: the layer `height`."""
        if not self._floor_clouds or (self._height_range is None and not self._recolour_heights()):
            return
        assert self._height_range is not None
        lo, hi = self._height_range
        p = np.concatenate(list(self._floor_clouds.values()))
        p = p[::max(1, len(p) // WORLD_MAX_POINTS)]
        self.rr.log("world/height", self.rr.Points3D(p, colors=height_colours(p[:, 2], lo, hi), radii=self._radius(1.0)),
                    static=True)

    def saved_map(self, t: float, map_dir: Path) -> None:
        """The node saved its map in `map_dir`. If its floors were fused (`output.fuse_on_save`, or `strataslam fuse`
        before), the fused building opens in a 3D tab of its own, each floor in its colour, and the fusion's warnings
        go to the log; the live map stays in the other tab."""
        building = fused_building(Path(map_dir))
        if building is None:
            self.event(t, f"map saved to {map_dir}")
            return
        points, colours, warnings = building
        self._fused = (points, colours)
        self._log_fused()
        self._send_blueprint(camera=self._camera)
        self.event(t, f"map saved to {map_dir}, its floors fused: tab \"Fused building\"")
        for w in warnings:
            self.event(t, f"fusion: {w}", "WARN")

    def _log_fused(self) -> None:
        if self._fused is None:
            return
        p, c = self._fused
        step = max(1, len(p) // WORLD_MAX_POINTS)
        self.rr.log("fused", self.rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        self.rr.log("fused/building", self.rr.Points3D(p[::step], colors=c[::step], radii=self._radius(1.0)),
                    static=True)

    def sensor_cloud(self, t: float, sensor: str, points: Points) -> None:
        """What a sensor (`lidar`, `camera`) sees right now, in the common frame (N x 3), within the map's
        extent (nothing before the first floor cloud). Static, latest only: under `sensor` in the entity tree,
        whose eye shows or hides it."""
        rr = self.rr
        if self._map_lo is None or self._map_hi is None:
            return
        self._time(t)
        p = np.asarray(points, dtype=np.float32).reshape(-1, 3)
        inside = np.all((p >= self._map_lo - SENSOR_MARGIN_M) & (p <= self._map_hi + SENSOR_MARGIN_M), axis=1)
        p = p[inside]
        rr.log(f"world/sensor/{sensor}", rr.Points3D(p, colors=[SENSOR_COLOUR], radii=self._radius(1.5)), static=True)
        q = p[:, :2] * np.array([1.0, -1.0], dtype=np.float32)
        rr.log(f"topdown/sensor/{sensor}", rr.Points2D(q, colors=[SENSOR_COLOUR], radii=self._radius(1.5),
                                                       draw_order=DRAW_SENSOR), static=True)

    def camera(self, t: float, image: NDArray[np.uint8] | None, depth: NDArray[np.float32] | None, uv: Points,
               use: NDArray[np.uint8]) -> None:
        """A camera frame: the image (H x W x 3 or H x W; None with feature-frame input), the depth used in metres
        (0 where invalid) and the keypoints (N x 2 pixels) with what the tracking did with each (`use`, the
        classes of KEYPOINT_CLASSES). Static, latest only: a long run would otherwise keep gigabytes of images."""
        rr = self.rr
        if not self._camera:  # the camera views appear with the first frame
            self._camera = True
            self._send_blueprint(camera=True)
        self._time(t)
        if image is not None:
            rr.log("camera/image", rr.Image(image), static=True)
        rr.log("camera/keypoints", rr.Points2D(np.asarray(uv, dtype=np.float32).reshape(-1, 2), class_ids=use,
                                               radii=self._radius(KEYPOINT_RADIUS), draw_order=DRAW_ROBOT), static=True)
        if depth is not None:
            rr.log("depth/image", rr.DepthImage(depth, meter=1.0, colormap="turbo"), static=True)

    def imu(self, t: float, gyro: tuple[float, float, float], accel: tuple[float, float, float]) -> None:
        """An IMU sample: angular velocity (rad/s) and acceleration (m/s²), x y z in the IMU's frame. Plotted as
        their means over each 1 / IMU_PLOT_HZ."""
        if not self._imu:  # the plots appear with the first sample
            self._imu = True
            for kind in ("gyro", "accel"):
                for axis, colour in zip("xyz", IMU_AXIS_COLOURS):
                    self._series_style(f"imu/{kind}/{axis}", colour, axis)
            self._send_blueprint(camera=self._camera)
        sample = np.array([*gyro, *accel], dtype=np.float64)
        if self._imu_window is None or t < self._imu_window[0]:
            self._imu_window = (t, sample, 1)
            return
        start, total, n = self._imu_window
        if t - start < 1.0 / IMU_PLOT_HZ - 1e-6:  # a microsecond short: a stamp on the boundary closes the window
            self._imu_window = (start, total + sample, n + 1)
            return
        self._time(start)
        mean = total / n
        for i, (kind, axis) in enumerate((k, a) for k in ("gyro", "accel") for a in "xyz"):
            self._scalar(f"imu/{kind}/{axis}", float(mean[i]))
        self._imu_window = (t, sample, 1)

    def baro(self, t: float, z: float) -> None:
        """Barometric height at `t`, already in the robot's height reference: a line of its own in the level line."""
        self._time(t)
        if not self._baro_styled:
            self._baro_styled = True
            self._series_style("levels/barometer", SENSOR_COLOUR, "barometer")
        self._scalar("levels/barometer", z)

    def event(self, t: float, text: str, level: str = "INFO") -> None:
        """A line of the log panel at time `t`: the node's log, a transition, a new or a known floor.
        `level` is INFO, WARN or ERROR (the panel colours and filters by it)."""
        rr = self.rr
        self._time(t)
        rr.log("events", rr.TextLog(text, level=level))
