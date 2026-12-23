"""strataslam_tools.live_view writes a Rerun recording (skipped without the optional extra `viewer`)."""

from collections.abc import Iterator
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from conftest import require_module

from strataslam_tools import live_view


@pytest.fixture(autouse=True)
def _close_the_recording() -> Iterator[None]:
    """Each test closes the recording it opened (its file is flushed and its threads end) before the next one
    opens another: a recording left open hung the next `rr.init` on CI."""
    yield
    try:
        import rerun as rr
    except ImportError:
        return
    if hasattr(rr, "disconnect"):
        rr.disconnect()


def test_floor_colours_are_distinct_and_transitions_apart() -> None:
    assert len({live_view.floor_colour(f) for f in range(10)}) == 10
    assert live_view.floor_colour(-1) == live_view.TRANSIT_COLOUR
    assert live_view.TRANSIT_COLOUR not in live_view.FLOOR_COLOURS
    assert live_view.TRANSIT_COLOUR not in (live_view.PATH_COLOUR, live_view.ROBOT_COLOUR, live_view.SENSOR_COLOUR)
    assert live_view.floor_colour(live_view.LOST) == live_view.LOST_COLOUR != live_view.TRANSIT_COLOUR
    assert live_view.LOST_COLOUR not in live_view.FLOOR_COLOURS
    assert live_view.floor_colour(10) == live_view.floor_colour(0)


def test_height_colours_are_strataslams_from_blue_low_through_cyan_to_magenta_high() -> None:
    c = live_view.height_colours(np.array([-1.0, 0.0, 10 / 3, 20 / 3, 10.0, 11.0], dtype=np.float32), 0.0, 10.0)
    assert c.shape == (6, 3) and c.dtype == np.uint8
    # The colours of StrataSLAM's videos and logo: blue, cyan, aqua green, magenta.
    assert [tuple(v) for v in c[1:5]] == [(0, 90, 200), (0, 220, 255), (0, 255, 170), (235, 70, 255)]
    assert (c[0] == c[1]).all() and (c[5] == c[4]).all()  # outside the range: the colour of its end
    assert min(int(v.max()) for v in c) > 150  # no near-black end: they would vanish on the dark background


def test_the_height_colours_follow_the_map_as_it_grows(tmp_path: Path) -> None:
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    sent: list[tuple[str, int]] = []
    real = view.rr.log
    view.rr.log = lambda path, *a, **kw: (sent.append((path, len(a[0].positions.as_arrow_array()) if path == "world/height"  # type: ignore[method-assign]
                                                       else 0)), real(path, *a, **kw))[1]
    view.floor_cloud(1.0, 0, np.random.default_rng(1).random((300, 3)))
    assert ("world/height", 300) in sent and view._height_range is not None
    first = view._height_range
    view.floor_cloud(2.0, 0, np.random.default_rng(2).random((300, 3)))  # same heights: the same range
    assert view._height_range == first
    sent.clear()
    view.floor_cloud(3.0, 1, np.random.default_rng(3).random((300, 3)) + [0.0, 0.0, 3.0])  # the map grows 3 m up
    assert ("world/height", 600) in sent  # one layer, both floors, coloured on the new range
    assert view._height_range[1] > 3.0


def test_a_run_across_two_floors_is_recorded(tmp_path: Path) -> None:
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    out = tmp_path / "run.rrd"
    view = live_view.LiveView(save=out)
    for i in range(30):
        floor = 0 if i < 10 else (-1 if i < 20 else 1)
        view.pose(100.0 + i, (float(i), 0.0, 0.0 if i < 10 else 0.2 * (i - 10)), floor)
    view.floor_cloud(110.0, 0, np.random.default_rng(1).random((500, 3)))
    view.floor_cloud(130.0, 1, np.random.default_rng(2).random((500, 3)) + [0.0, 0.0, 3.0])
    view.event(115.0, "going up (+0.4 m so far)")
    view.sensor_cloud(116.0, "lidar", np.random.default_rng(3).random((200, 3)))
    view.baro(117.0, 0.5)
    assert not view._camera
    view.camera(118.0, np.zeros((24, 32, 3), dtype=np.uint8), np.full((24, 32), 2.0, dtype=np.float32),
                np.array([[3.0, 4.0], [10.0, 12.0]]), np.array([2, 0], dtype=np.uint8))
    view.camera(119.0, None, None, np.zeros((0, 2)), np.zeros(0, dtype=np.uint8))  # feature frames: no image
    assert view._camera  # the camera views were added to the layout
    assert view._map_lo is not None and view._map_hi is not None  # the live scan is cut to the map's extent
    assert view._map_hi[2] > 3.0
    view.flush_paths()
    # The pole spans every floor mapped so far: from below the lowest point to above the highest.
    assert view._z_bottom is not None and view._z_bottom < 0.1
    assert view._z_top is not None and view._z_top > 3.0
    assert set(view._strips) == {0, -1, 1}
    assert view._height_range is not None and view._height_range[1] > 3.0  # the layer `height` spans both floors
    import rerun as rr

    if hasattr(rr, "disconnect"):
        rr.disconnect()  # flushes the file before it is read
    assert out.stat().st_size > 0


def test_the_robot_mark_points_where_it_faces_and_scales_as_one_shape(tmp_path: Path) -> None:
    """The robot is one arrowhead, centred on it and pointing where it faces, all of it in the scene's units: in 3D
    ROBOT_MARK_M long whatever the map, the head of a pin whose pole rises from the robot above the map; in the top
    view a share of what the view draws. Without a direction yet it is an octagon; a direction lost keeps the last
    one."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    sent: list[tuple[str, Any]] = []
    real = view.rr.log
    view.rr.log = lambda path, *a, **kw: (sent.append((path, a[0])), real(path, *a, **kw))[1]  # type: ignore[method-assign]

    def last(path: str) -> Any:
        return next(a for p, a in reversed(sent) if p == path)

    def mesh() -> np.ndarray:
        return np.array(last("world/robot/mark").vertex_positions.as_arrow_array().to_pylist())

    def outline_2d() -> np.ndarray:
        return np.array(last("topdown/robot/mark").strips.as_arrow_array().to_pylist()[0])

    view.pose(0.0, (1.0, 2.0, 0.5), 0)  # no orientation yet: no direction, the octagon round the robot
    m = mesh()
    assert len(m) == 8
    np.testing.assert_allclose(np.hypot(m[:, 0] - 1.0, m[:, 1] - 2.0), 0.4 * live_view.ROBOT_MARK_M, atol=1e-6)
    np.testing.assert_allclose(m[:, 2], 0.5 + live_view.POLE_ABOVE_M)  # flat, the head of the robot's pin
    pole = np.array(last("world/robot/pole").strips.as_arrow_array().to_pylist()[0])
    np.testing.assert_allclose(pole, [(1.0, 2.0, 0.5), (1.0, 2.0, 0.5 + live_view.POLE_ABOVE_M)])  # from the robot up
    base = last("world/robot/base")  # a ball at its foot, in metres (positive radii: scene units)
    np.testing.assert_allclose(base.positions.as_arrow_array().to_pylist(), [(1.0, 2.0, 0.5)])
    assert base.radii.as_arrow_array().to_pylist() == pytest.approx([live_view.ROBOT_BASE_M])

    view.pose(1.0, (1.0, 2.0, 0.5), 0, (0.0, 2.0))  # facing +y (any length)
    m = mesh()
    assert len(m) == 4
    tip = m[np.argmax(m[:, 1])]
    np.testing.assert_allclose(tip, (1.0, 2.0 + 0.55 * live_view.ROBOT_MARK_M, 0.5 + live_view.POLE_ABOVE_M), atol=1e-6)
    np.testing.assert_allclose(np.ptp(m[:, 0]), 0.75 * live_view.ROBOT_MARK_M, atol=1e-6)  # its width across
    assert last("world/robot/mark").triangle_indices is not None
    o = np.array(last("world/robot/outline").strips.as_arrow_array().to_pylist()[0])
    np.testing.assert_allclose(o[0], o[-1])  # the outline is closed
    q = outline_2d()  # the top view draws y downwards
    np.testing.assert_allclose(q[np.argmin(q[:, 1])], (1.0, -(2.0 + 0.55 * live_view.ROBOT_MARK_M)), atol=1e-6)
    border = last("topdown/robot/border")  # the same outline, wider and dark, under the yellow one
    np.testing.assert_allclose(np.array(border.strips.as_arrow_array().to_pylist()[0]), q)
    assert border.colors.as_arrow_array().to_pylist() != last("topdown/robot/mark").colors.as_arrow_array().to_pylist()

    view.pose(2.0, (1.0, 2.0, 0.5), 0)  # the direction lost: the last one stays
    np.testing.assert_allclose(mesh()[np.argmax(mesh()[:, 1])][1], 2.0 + 0.55 * live_view.ROBOT_MARK_M, atol=1e-6)

    # A building's map, 100 m across: in 3D the mark keeps its size in the scene; in the top view it is a share of what
    # the view draws, and the view's invisible frame reaches as far as it does.
    view.floor_cloud(3.0, 0, np.array([[0.0, 0.0, 0.0], [100.0, 40.0, 0.0]]))
    view.pose(4.0, (1.0, 2.0, 0.5), 0, (1.0, 0.0))
    m = mesh()
    np.testing.assert_allclose(m[np.argmax(m[:, 0])][:2], (1.0 + 0.55 * live_view.ROBOT_MARK_M, 2.0), atol=1e-6)
    reach = live_view.TOPDOWN_MARK_SHARE * 100.0
    q = outline_2d()
    np.testing.assert_allclose(np.ptp(q[:, 0]), reach, atol=1e-6)  # 0.55 + 0.45 of its length, tip to back
    view.floor_cloud(5.0, 0, np.array([[0.0, 0.0, 0.0], [100.0, 40.0, 0.0]]))
    # Its corners as lines, not points: Rerun leaves as much room again round two points, and the map looked far off.
    corners = np.array(last("topdown/frame").strips.as_arrow_array().to_pylist())
    np.testing.assert_allclose(corners.min(axis=(0, 1)), (-reach, -40.0 - reach), atol=1e-3)
    np.testing.assert_allclose(corners.max(axis=(0, 1)), (100.0 + reach, reach), atol=1e-3)
    assert not [p for p, _ in sent if p.endswith("/heading")]  # no arrow any more


def test_the_pin_rises_just_above_the_cloud_over_the_robot(tmp_path: Path) -> None:
    """The pin's head is POLE_ABOVE_M above the highest point mapped within PIN_RADIUS_M of the robot, on any floor:
    a tower elsewhere on the map does not lift it, a floor above the robot does, and with nothing over it the head is
    just above the robot. A stray point high up is left out."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    sent: list[tuple[str, Any]] = []
    real = view.rr.log
    view.rr.log = lambda path, *a, **kw: (sent.append((path, a[0])), real(path, *a, **kw))[1]  # type: ignore[method-assign]

    def head() -> float:
        pole = next(a for p, a in reversed(sent) if p == "world/robot/pole")
        return float(pole.strips.as_arrow_array().to_pylist()[0][1][2])

    rng = np.random.default_rng(0)
    gx, gy = np.meshgrid(np.arange(0.0, 40.0, 0.5), np.arange(0.0, 40.0, 0.5))
    ceiling = np.c_[gx.ravel(), gy.ravel(), np.full(gx.size, 2.6)]
    ground = np.vstack([ceiling, np.c_[rng.uniform(0, 40, (4000, 2)), rng.uniform(0.0, 2.6, 4000)]])  # 2.6 m high
    tower = np.c_[rng.uniform(30, 32, (400, 2)), rng.uniform(0.0, 20.0, 400)]  # 20 m high, far from the robot
    view.floor_cloud(1.0, 0, np.vstack([ground, tower]))
    view.pose(2.0, (5.0, 5.0, 0.5), 0, (1.0, 0.0))
    assert head() == pytest.approx(2.6 + live_view.POLE_ABOVE_M, abs=0.05)
    above = np.c_[rng.uniform(0, 10, (2000, 2)), rng.uniform(3.9, 6.5, 2000)]  # a floor over the robot's corner
    view.floor_cloud(3.0, 1, above)
    view.pose(4.0, (5.0, 5.0, 0.5), 0, (1.0, 0.0))
    assert head() == pytest.approx(6.5 + live_view.POLE_ABOVE_M, abs=0.05)
    view.pose(5.0, (20.0, 20.0, 0.5), 0, (1.0, 0.0))  # out from under it
    assert head() == pytest.approx(2.6 + live_view.POLE_ABOVE_M, abs=0.05)
    view.pose(6.0, (60.0, 60.0, 0.5), 0, (1.0, 0.0))  # nothing mapped over it: just above the robot
    assert head() == pytest.approx(0.5 + live_view.POLE_ABOVE_M)
    # The columns' heights leave a stray point out.
    cols = live_view.column_tops(np.vstack([ground, [[5.0, 5.0, 50.0]]]), 1.0, 10_000)
    assert cols[(5, 5)] < 2.7


def test_the_optimized_path_replaces_the_drifted_one_and_the_live_tail_continues_it(tmp_path: Path) -> None:
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    for i in range(5):
        view.pose(float(i), (float(i), 0.5 * i, 0.0), 0)  # drifted odometry
    view.floor_path(0, [[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)], [(3.0, 0.0, 0.0), (4.0, 0.0, 0.0)]])  # two visits
    assert view._strips[0] == [[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)], [(3.0, 0.0, 0.0), (4.0, 0.0, 0.0)], [(4.0, 0.0, 0.0)]]
    view.pose(5.0, (5.0, 0.0, 0.0), 0)
    assert view._strips[0][-1] == [(4.0, 0.0, 0.0), (5.0, 0.0, 0.0)]  # the live tail starts at the last keyframe
    view.floor_path(1, [])  # nothing to draw: nothing changes
    assert 1 not in view._strips


def test_a_transition_that_joined_a_floor_is_not_drawn_twice(tmp_path: Path) -> None:
    """The poses of an open transition are drawn in the transition colour; once its keyframes are a floor's, the floor's path covers
    that time and the grey trail goes, except what no floor took (a cabin) and the transition still open."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    for i in range(10):
        view.pose(float(i), (float(i), 0.0, 0.0), 0 if i < 2 else -1)  # a transition from t=2 s
    view.floor_path(0, [[(0.0, 0.0, 0.0), (5.0, 0.0, 0.0)]], [(0.0, 5.0)])  # it ended on floor 0 up to t=5 s
    assert view._strips[-1] == [[(6.0, 0.0, 0.0), (7.0, 0.0, 0.0), (8.0, 0.0, 0.0), (9.0, 0.0, 0.0)]]
    view.pose(10.0, (10.0, 0.0, 0.0), -1)  # still in a transition: its piece goes on
    assert view._strips[-1][-1][-1] == (10.0, 0.0, 0.0)
    view.floor_path(1, [[(7.0, 0.0, 3.0), (10.0, 0.0, 3.0)]], [(7.0, 10.0)])  # the rest joined floor 1
    assert view._strips[-1] == [[(6.0, 0.0, 0.0)], []]  # 6 s, between the two floors' keyframes; the live piece
    view.pose(11.0, (11.0, 0.0, 3.0), 1)
    view.flush_paths()


def test_an_elevator_ride_the_odometry_did_not_see_is_drawn_between_its_floors(tmp_path: Path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    """In the cabin the odometry stays at the floor it left; its height comes at once with the next floor. The two
    pieces are joined, in the transition colour, where the floor changed: the ride is that join."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    drawn: dict[str, tuple[list, object]] = {}
    real = view.rr.LineStrips3D

    def strips(pieces, **kw):  # type: ignore[no-untyped-def]
        drawn["last"] = (pieces, kw.get("colors"))
        return real(pieces, **kw)

    monkeypatch.setattr(view.rr, "LineStrips3D", strips)
    logged: dict[str, tuple[list, object]] = {}
    real_log = view.rr.log
    monkeypatch.setattr(view.rr, "log", lambda path, *a, **kw: (logged.__setitem__(path, drawn.get("last")),
                                                                real_log(path, *a, **kw))[1])
    for i in range(4):
        view.pose(float(i), (float(i), 0.0, 0.0), 0)
    for i in range(4, 8):
        view.pose(float(i), (4.0, 0.0, 0.0), -1)  # the ride: the odometry does not climb
    for i in range(8, 11):
        view.pose(float(i), (4.0 + i - 8, 0.0, 3.0), 1)  # on floor 1, 3 m up
    view.flush_paths()
    pieces, colours = logged["world/path/transition"]
    assert [(4.0, 0.0, 0.0), (4.0, 0.0, 3.0)] in pieces  # the ride, vertical, from the cabin to floor 1
    assert [(3.0, 0.0, 0.0), (4.0, 0.0, 0.0)] in pieces  # floor 0 to the cabin
    assert colours == [live_view.TRANSIT_COLOUR]
    assert logged["world/path/floor_1"][1] == [live_view.PATH_COLOUR]
    # Down again: the floor state comes before the odometry's jump, so the first pose on floor 0 is still 3 m up. The
    # join meets floor 0's optimized path instead, at its keyframe nearest in time.
    for i in range(11, 14):
        view.pose(float(i), (6.0, 0.0, 3.0), -1)
    view.pose(14.0, (6.0, 0.0, 3.0), 0)
    view.pose(15.0, (6.0, 0.0, 0.0), 0)
    view.floor_path(0, [[(0.0, 0.0, 0.0), (3.0, 0.0, 0.0)], [(6.0, 0.0, 0.0), (6.5, 0.0, 0.0)]], [(0.0, 3.0), (14.5, 15.0)],
                    [[0.0, 3.0], [14.5, 15.0]])
    view.flush_paths()
    pieces, _ = logged["world/path/transition"]
    assert [(6.0, 0.0, 3.0), (6.0, 0.0, 0.0)] in pieces  # the ride down reaches floor 0
    assert [(0.0, 0.0, 0.0), (3.0, 0.0, 0.0)] in logged["world/path/floor_0"][0]


def test_a_ride_whose_height_came_within_the_transition_is_joined_from_where_its_trail_ends(tmp_path: Path) -> None:
    """A recorded ride: the odometry took the ride's 14.7 m while the transition was still open, so its last poses
    are already up, and floor 1's path takes them over. The join goes from the trail as drawn (in the cabin) to floor 1:
    from the last pose (up there) it was a join of zero length and the ride was not drawn."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    view.pose(0.0, (0.0, 0.0, 0.0), 0)
    for i in range(1, 5):
        view.pose(float(i), (1.0, 0.0, 0.0), -1)  # in the cabin
    view.pose(5.0, (1.0, 0.0, 14.7), -1)  # the ride's height, still in the transition
    view.pose(6.0, (1.5, 0.0, 14.7), 1)
    view.floor_path(1, [[(1.0, 0.0, 14.7), (1.5, 0.0, 14.7)]], [(5.0, 6.0)], [[5.0, 6.0]])
    joins = [[view._path_point(a, t, p), view._path_point(b, t, q)] for t, a, b, p, q in view._joins]
    assert [(1.0, 0.0, 0.0), (1.5, 0.0, 14.7)] in joins  # the cabin to floor 1 where the floor changed
    # A trail a floor's path took is not met far from its time: the join keeps the pose drawn then.
    view.pose(30.0, (1.5, 0.0, 14.7), -1)
    assert view._path_point(-1, 17.0, (9.0, 9.0, 9.0)) == (9.0, 9.0, 9.0)  # 13 s from both


def test_lost_tracking_is_drawn_apart_from_the_transitions(tmp_path: Path) -> None:
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    view.pose(0.0, (0.0, 0.0, 0.0), 0)
    view.pose(1.0, (1.0, 0.0, 0.0), live_view.LOST)
    view.pose(2.0, (2.0, 0.0, 0.0), live_view.LOST)
    view.pose(3.0, (3.0, 0.0, 0.0), -1)
    assert view._strips[live_view.LOST] == [[(1.0, 0.0, 0.0), (2.0, 0.0, 0.0)]]
    assert view._strips[-1] == [[(3.0, 0.0, 0.0)]] and view._transit_t == [[3.0]]
    view.flush_paths()


def test_where_floors_join_is_marked_and_labelled(tmp_path: Path) -> None:
    """An elevator the odometry did not see: departure at the foot of the ride, arrival on the floor reached, labelled
    with what the node said. Stairs: departure where the robot left floor 1, even with a piece of trail at the
    bottom."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    view.pose(0.0, (0.0, 0.0, 0.0), 0)
    for i in range(1, 4):
        view.pose(float(i), (1.0, 0.0, 0.0), -1)  # the cabin
    view.pose(4.0, (1.0, 0.0, 3.0), 1)
    view.transition(4.0, "elevator", 0, 1, 3.0)
    view.pose(5.0, (2.0, 0.0, 3.0), 1)
    for i in range(6, 10):
        view.pose(float(i), (2.0 + i - 6, 0.0, 3.0 - 0.75 * (i - 6)), -1)  # stairs down
    view.pose(10.0, (6.0, 0.0, 0.1), -1)  # still a transition a moment on floor 0
    view.pose(11.0, (6.0, 0.0, 0.1), -1)
    view.pose(12.0, (6.0, 0.0, 0.0), 0)
    view.transition(12.0, "stairs", 1, 0, -3.0)
    view.transition(13.0, "unknown", 0, 0, 0.0)  # not a floor change: nothing marked
    arrivals, labels, departures = view._transition_marks()
    assert arrivals == [(1.0, 0.0, 3.0), (6.0, 0.0, 0.0)]
    assert departures == [(1.0, 0.0, 0.0), (2.0, 0.0, 3.0)]
    assert labels == ["elevator 0\u21921 +3.00 m", "stairs 1\u21920 -3.00 m"]
    view.flush_paths()


def test_the_level_line_is_joined_where_the_floor_changes(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """An elevator the odometry did not see: the height stays at the floor left while the transition lasts and jumps
    when it ends. Each series' line reaches the first pose of the next one (the transition's climbs to the floor
    reached) and stops right after it; before, the level line had a gap at every change of floor."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    now: list[float] = [0.0]
    series: dict[str, list[tuple[float, float]]] = {}
    cleared: list[tuple[str, float]] = []
    real_time, real_log = view._time, view.rr.log

    def log(path: str, *a: Any, **kw: Any) -> None:
        if path.startswith("levels/") and a and type(a[0]).__name__ == "Clear":
            cleared.append((path, now[0]))
        real_log(path, *a, **kw)

    monkeypatch.setattr(view, "_time", lambda t: (now.__setitem__(0, t), real_time(t))[1])
    monkeypatch.setattr(view, "_scalar", lambda path, z: series.setdefault(path, []).append((now[0], z)))
    monkeypatch.setattr(view.rr, "log", log)
    view.pose(0.0, (0.0, 0.0, 0.0), 0)
    view.pose(1.0, (1.0, 0.0, 0.1), -1)  # the cabin
    view.pose(2.0, (1.0, 0.0, 0.1), -1)
    view.pose(3.0, (1.0, 0.0, 3.0), 1)  # the ride's height, with the floor reached
    view.pose(4.0, (2.0, 0.0, 3.0), 1)
    assert series["levels/floor_0"] == [(0.0, 0.0), (1.0, 0.1)]
    assert series["levels/transition"] == [(1.0, 0.1), (2.0, 0.1), (3.0, 3.0)]  # up to the floor reached
    assert series["levels/floor_1"] == [(3.0, 3.0), (4.0, 3.0)]
    join = live_view.LEVEL_JOIN_S
    assert cleared == [("levels/floor_0", 1.0 + join), ("levels/transition", 3.0 + join)]
    assert now[0] == 4.0  # the time of the pose again, for what is logged after


def test_a_transition_without_a_measured_height_is_labelled_without_it(tmp_path: Path) -> None:
    """A floor opened with no height measured (a session that never relocalized, no height sensor, no prior): it is
    marked at the join into the floor reached, as a ride is, and its label gives the type and the floors alone."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    view.pose(0.0, (0.0, 0.0, 0.0), 0)
    view.pose(1.0, (1.0, 0.0, 0.0), -1)
    view.pose(2.0, (1.0, 0.0, 3.0), 1)
    view.transition(2.0, "unknown", 0, 1, None)
    arrivals, labels, departures = view._transition_marks()
    assert labels == ["unknown 0\u21921"]
    assert arrivals == [(1.0, 0.0, 3.0)] and departures == [(1.0, 0.0, 0.0)]
    view.flush_paths()


def test_a_trail_cut_by_a_floors_path_takes_its_correction(tmp_path: Path) -> None:
    """Stairs down on a recorded walk: the lower half joined floor 0, whose loop closures moved it 2 m aside; the upper
    half stays the trail the odometry left. The trail takes the 2 m at the cut, shared out along it, and is joined to
    the path there by the step the robot took; its top, with no floor's path near, stays where it was drawn."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    view.pose(0.0, (0.0, 0.0, 3.0), 1)
    for i in range(1, 11):
        view.pose(float(i), (float(i), 0.0, 3.0 - 0.3 * i), -1)  # stairs down
    view.pose(11.0, (11.0, 0.0, 0.0), 0)
    # Floor 0's path took the lower half (t 6-11 s), placed 2 m aside by its loop closures.
    view.floor_path(0, [[(6.0, 2.0, 1.2), (8.0, 2.0, 0.6), (11.0, 2.0, 0.0)]], [(6.0, 11.0)], [[6.0, 8.0, 11.0]])
    assert view._transit_t[0][-1] == 5.0  # the trail ends where the floor's path begins (with its margin)
    pieces, stamps = view._drawn()
    assert stamps == view._transit_t
    trail = np.asarray(pieces[0])
    assert trail[0] == pytest.approx((1.0, 0.0, 2.7))  # the top: no floor's path near, the pose
    assert trail[2] == pytest.approx((3.0, 1.0, 2.1))  # half way: half the correction
    assert trail[-1] == pytest.approx((5.0, 2.0, 1.5))  # the cut: the whole correction
    assert [tuple(trail[-1]), (6.0, 2.0, 1.2)] in view._cut_joins()  # and the step down to floor 0's path
    view.flush_paths()


def test_a_trail_between_two_floors_paths_takes_their_corrections(tmp_path: Path) -> None:
    """A ramp up whose odometry drifted 0.7 m up: floor 0, reached, put the robot back on its level (its place). The
    trail leaves floor 1's path and reaches floor 0's, each end moved by what the floor's path corrected there; the
    arrival marked is on floor 0's path, the departure where the trail now leaves floor 1."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    view.pose(0.0, (0.0, 0.0, -3.0), 1)
    view.pose(1.0, (1.0, 0.0, -3.0), 1)
    for i in range(2, 12):
        view.pose(float(i), (float(i), 0.0, -3.0 + 0.37 * (i - 1)), -1)  # the ramp up, 3.7 m for 3
    view.pose(12.0, (12.0, 0.0, 0.7), 0)
    view.pose(13.0, (13.0, 0.0, 0.7), 0)
    view.transition(12.0, "ramp", 1, 0, 3.7)
    view.floor_path(1, [[(0.0, 0.0, -3.1), (1.0, 0.0, -3.1)]], [(0.0, 1.0)], [[0.0, 1.0]])
    view.floor_path(0, [[(12.0, 0.0, 0.0), (13.0, 0.0, 0.0)]], [(12.0, 13.0)], [[12.0, 13.0]])
    pieces, _ = view._drawn()
    trail = np.asarray(pieces[0])
    assert trail[0] == pytest.approx((2.0, 0.0, -3.0 + 0.37 - 0.1))  # floor 1's path is 0.1 m under its poses
    assert trail[-1] == pytest.approx((11.0, 0.0, 0.0))  # 0.7 m too high, brought down with floor 0
    assert np.all(np.diff(trail[:, 2]) > 0.0)  # still a ramp up
    arrivals, _, departures = view._transition_marks()
    assert arrivals == [(12.0, 0.0, 0.0)]
    assert departures[0] == pytest.approx(tuple(trail[0]))
    view.flush_paths()


def test_a_ride_the_odometry_did_not_see_is_not_taken_for_a_correction(tmp_path: Path) -> None:
    """In the cabin the odometry stays 3 m up; floor 0's first keyframe, 3 m below, is where the poses then are too:
    nothing was corrected, the trail stays in the cabin and the ride is the join. A keyframe with no pose drawn near
    its stamp corrects nothing either."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    view.pose(0.0, (6.0, 0.0, 3.0), 1)
    for i in range(1, 4):
        view.pose(float(i), (6.0, 0.0, 3.0), -1)
    view.pose(4.0, (6.0, 0.0, 0.0), 0)
    view.floor_path(0, [[(6.0, 0.0, 0.0)]], [(4.0, 4.0)], [[4.0]])
    assert view._drawn()[0] == [[(6.0, 0.0, 3.0), (6.0, 0.0, 3.0), (6.0, 0.0, 3.0)]]
    view.floor_path(1, [[(6.0, 0.0, 2.0)]], [(-5.0, -5.0)], [[-5.0]])
    assert view._correction(-6.0, 0.0, 0.0) == pytest.approx((0.0, 0.0, 0.0))  # 5 s from every pose


def test_a_large_floor_is_thinned_for_the_3d_views(tmp_path: Path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    monkeypatch.setattr(live_view, "WORLD_MAX_POINTS", 1000)
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    sizes: list[int] = []
    real = view.rr.Points3D
    monkeypatch.setattr(view.rr, "Points3D", lambda p, **kw: sizes.append(len(p)) or real(p, **kw))
    view.floor_cloud(1.0, 0, np.random.default_rng(1).random((10_000, 3)))
    assert sizes and max(sizes) <= 1000  # both layers


def test_the_camera_colours_are_a_layer_of_the_same_view(tmp_path: Path) -> None:
    """One 3D view, one camera: the camera's colours are its layer `colour` (every floor in one entity, hidden at
    the start), not another tab with a camera of its own."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    sent: list[int] = []
    view._send_blueprint = lambda camera: sent.append(-1)  # type: ignore[method-assign]
    real = view._log_colour_layer
    view._log_colour_layer = lambda: (sent.append(len(view._floor_colours)), real())[1]  # type: ignore[method-assign]
    rng = np.random.default_rng(1)
    view.floor_cloud(1.0, 0, rng.random((300, 3)))  # no colours: no layer
    assert not view._colour and sent == []
    view.floor_cloud(2.0, 0, rng.random((300, 3)), rng.integers(0, 255, (300, 3), dtype=np.uint8))
    view.floor_cloud(3.0, 1, rng.random((200, 3)), rng.integers(0, 255, (200, 3), dtype=np.uint8))
    assert view._colour and sent == [1, 2]  # the layout is not sent again (it would reset the camera)
    view.floor_cloud(4.0, 1, rng.random((300, 3)), rng.integers(0, 255, (299, 3), dtype=np.uint8))  # mismatched
    # The colours are not taken; floor 1's old ones no longer fit its points, so the layer goes without it.
    assert len(view._floor_colours[1]) == 200 and sent == [1, 2, 2]


def _fused_map(tmp_path: Path, fused: bool) -> Path:
    """A saved map of two floors, each a two-point cloud in its own frame; `fused`: with what `strataslam fuse` writes
    (floor 1 turned 90 degrees and 4 m up, and a warning in the report)."""
    from strataslam_tools import mapio

    m = tmp_path / "map"
    (m / "manifest.yaml").parent.mkdir(parents=True)
    (m / "manifest.yaml").write_text("format_version: 1\nfloors:\n  - {id: 0, dir: floor_000, keyframes: 1}\n"
                                     "  - {id: 1, dir: floor_001, keyframes: 1}\n")
    for f in ("floor_000", "floor_001"):
        (m / f).mkdir()
        mapio.write_pcd(m / f / "floor_cloud.pcd", np.array([[1.0, 0.0, 0.0], [2.0, 0.0, 0.5]]))
    if fused:
        (m / "fused").mkdir()
        (m / "fused" / "floor_transforms.yaml").write_text(
            "floors:\n  - {floor: 0, theta: 0, t: [0, 0, 0]}\n  - {floor: 1, theta: 1.5707963267948966, t: [0, 0, 4]}\n")
        (m / "fused" / "fusion_report.yaml").write_text(
            'converged: true\nwarnings:\n  - "constraint rejected as an outlier: transition elevator 0->1"\n')
    return m


def test_the_fused_building_is_every_floor_placed_by_the_fusion_in_its_colour(tmp_path: Path) -> None:
    """What `strataslam fuse` wrote of a saved map: the floor clouds placed by its transforms, each in its floor's colour,
    and its warnings; nothing for a map that was not fused."""
    assert live_view.fused_building(_fused_map(tmp_path / "a", fused=False)) is None
    building = live_view.fused_building(_fused_map(tmp_path / "b", fused=True))
    assert building is not None
    points, colours, warnings = building
    np.testing.assert_allclose(points, [[1, 0, 0], [2, 0, 0.5], [0, 1, 4], [0, 2, 4.5]], atol=1e-6)
    assert [tuple(c) for c in colours] == [live_view.floor_colour(0)] * 2 + [live_view.floor_colour(1)] * 2
    assert warnings == ["constraint rejected as an outlier: transition elevator 0->1"]


def test_a_saved_map_shows_its_fused_building_in_a_tab_of_its_own(tmp_path: Path) -> None:
    """When the node saves a fused map, the building opens in a 3D tab of its own (the layout is sent again with it)
    and the fusion's warnings go to the log; a map that was not fused only says where it is."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    sent: list[bool] = []
    view._send_blueprint = lambda camera: sent.append(view._fused is not None)  # type: ignore[method-assign]
    events: list[tuple[str, str]] = []
    view.event = lambda t, text, level="INFO": events.append((text, level))  # type: ignore[method-assign]
    plain = _fused_map(tmp_path / "a", fused=False)
    view.saved_map(5.0, plain)
    assert sent == [] and view._fused is None and events == [(f"map saved to {plain}", "INFO")]
    fused = _fused_map(tmp_path / "b", fused=True)
    view.saved_map(6.0, fused)
    assert sent == [True] and view._fused is not None and len(view._fused[0]) == 4
    assert ("fusion: constraint rejected as an outlier: transition elevator 0->1", "WARN") in events
    assert any("Fused building" in text for text, _ in events)
    # The real layout takes the tab (Rerun builds it without complaint).
    live_view.LiveView._send_blueprint(view, camera=False)


def test_the_imu_is_plotted_as_means_over_each_window(tmp_path: Path) -> None:
    """An IMU sample by sample (here 200 Hz) is drawn as its means over 1 / IMU_PLOT_HZ: each axis of the angular
    velocity and of the acceleration a line. Its plots join the layout with the first sample."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    sent: list[bool] = []
    view._send_blueprint = lambda camera: sent.append(view._imu)  # type: ignore[method-assign]
    logged: list[tuple[str, float]] = []
    view._scalar = lambda path, value: logged.append((path, value))  # type: ignore[method-assign]
    for i in range(21):  # 0.1 s: two windows of 0.05 s closed, the last sample opens a third
        t = 100.0 + i / 200.0
        view.imu(t, (float(i), 0.0, -1.0), (0.0, 2.0 * i, 9.8))
    assert sent == [True]  # once, with the first sample
    gyro_x = [v for path, v in logged if path == "imu/gyro/x"]
    accel_y = [v for path, v in logged if path == "imu/accel/y"]
    assert gyro_x == pytest.approx([4.5, 14.5])  # means of samples 0-9 and 10-19
    assert accel_y == pytest.approx([9.0, 29.0])
    assert {path for path, _ in logged} == {f"imu/{k}/{a}" for k in ("gyro", "accel") for a in "xyz"}


def test_the_layout_with_the_imu_and_the_camera_is_accepted(tmp_path: Path) -> None:
    """The real layout with every view (Rerun builds it without complaint): the plots over the whole run, the time
    panel folded."""
    require_module("rerun", "pip install rerun-sdk, the optional extra `viewer`")
    view = live_view.LiveView(save=tmp_path / "run.rrd")
    view._imu = True
    live_view.LiveView._send_blueprint(view, camera=True)
