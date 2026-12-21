"""What the node publishes for any ROS viewer (RViz2, Foxglove, PlotJuggler), on a simulated bag of two identical
floors joined by an elevator: the transition as a message and as markers, the whole building as one cloud with the
floor of every point, the camera view as plain images, the floor's cloud stamped with the data's time, the robot, the
paths lifted for a top view, and, at the end of the bag, the building as the fusion places it."""

import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from ros_helpers import export_bag, profile_with_map_dir
from sensor_msgs.msg import Image, Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from visualization_msgs.msg import Marker, MarkerArray

from strataslam_msgs.msg import FloorState, LevelLine, Transition

FLOOR_HEIGHT_M = 3.0  # the simulator's building
# How far from it the live placement of a floor may be (map -> floor_<k>, from the odometry across the ride: ADR-0075);
# the height the barometer measured is in the transition, and `strataslam fuse` refines the placement.
PLACEMENT_TOL_M = 0.6
BAG_START_S, BAG_END_S = 1000.0, 1300.0  # the simulator's clock: nowhere near the wall clock


def stamp_s(stamp) -> float:  # type: ignore[no-untyped-def]
    return stamp.sec + stamp.nanosec * 1e-9


class Probe(Node):
    def __init__(self) -> None:
        super().__init__("strataslam_views_probe")
        self.transitions: list[Transition] = []
        self.markers: list[MarkerArray] = []
        self.map_clouds: list[PointCloud2] = []
        self.floor_clouds: list[PointCloud2] = []
        self.keypoint_images: list[Image] = []
        self.depths: list[Image] = []
        self.robots: list[MarkerArray] = []
        self.top_views: list[MarkerArray] = []
        self.levels: list[LevelLine] = []
        self.imus: list[Imu] = []
        self.odometry: list[Odometry] = []
        self.floor_states: list[FloorState] = []
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        history = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "/strataslam/odometry", self.odometry.append, 1000)
        self.create_subscription(MarkerArray, "/strataslam/robot", self.robots.append, latched)
        self.create_subscription(MarkerArray, "/strataslam/top_view", self.top_views.append, latched)
        self.create_subscription(LevelLine, "/strataslam/level", self.levels.append, 100)
        self.create_subscription(FloorState, "/strataslam/floor_state", self.floor_states.append, 100)
        self.create_subscription(Imu, "/strataslam/imu", self.imus.append, qos_profile_sensor_data)
        self.create_subscription(Transition, "/strataslam/transitions", self.transitions.append, history)
        self.create_subscription(MarkerArray, "/strataslam/markers", self.markers.append, latched)
        self.create_subscription(PointCloud2, "/strataslam/map_cloud", self.map_clouds.append, latched)
        self.create_subscription(PointCloud2, "/strataslam/floor_cloud", self.floor_clouds.append, latched)
        self.create_subscription(Image, "/strataslam/camera/keypoints_image", self.keypoint_images.append, 1)
        self.create_subscription(Image, "/strataslam/camera/depth_used", self.depths.append, 1)


@pytest.fixture(scope="module")
def run(tmp_path_factory):  # type: ignore[no-untyped-def]
    """The node on the whole of S05 (offline, from its bag) with a probe listening; the probe after the node ended."""
    tmp = tmp_path_factory.mktemp("views")
    os.environ["ROS_DOMAIN_ID"] = str(10 + (os.getpid() + 37) % 80)
    bag = export_bag(tmp / "sim", scenario="S05", seconds=1e9)
    # The profile the exporter wrote beside the bag (with the vocabulary of its descriptors, by a relative path).
    profile = profile_with_map_dir(tmp / "sim" / "profile.yaml", tmp / "map", tmp / "sim" / "profile_here.yaml")
    rclpy.init()
    node = Probe()
    exe = Path(get_package_prefix("strataslam_ros")) / "lib" / "strataslam_ros" / "strataslam_node_exe"
    with open(tmp / "node.log", "w") as log:
        proc = subprocess.Popen(
            [str(exe), "--ros-args", "-p", f"profile:={profile}", "-p", f"bag:={bag}", "-p", "features_topic:=/strataslam/features",
             "-p", "wait_for_viewer_s:=30.0", "-p", "cloud_period_s:=1.0"],
            stdout=log, stderr=subprocess.STDOUT, env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT="0"))
    try:
        end = time.monotonic() + 600.0
        while proc.poll() is None and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert proc.poll() is not None, "the node did not finish the bag"
        stop = time.monotonic() + 1.0
        while time.monotonic() < stop:  # what was still on its way
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                proc.kill()
    yield node, (tmp / "node.log").read_text()
    node.destroy_node()
    rclpy.shutdown()


def test_the_transition_is_published_as_the_map_records_it(run) -> None:  # type: ignore[no-untyped-def]
    node, log = run
    assert "floor transition ended: elevator 0->1" in log, log[-3000:]
    assert len(node.transitions) == 1, node.transitions
    t = node.transitions[0]
    assert (t.index, t.type, t.from_floor, t.to_floor) == (0, "elevator", 0, 1)
    assert t.has_delta_z and abs(t.delta_z - FLOOR_HEIGHT_M) < 0.3, t.delta_z
    assert t.header.frame_id == "map"
    # Its ends, each in its floor's frame, at the data's time: the keyframes before and after the ride.
    assert (t.departure.header.frame_id, t.arrival.header.frame_id) == ("floor_0", "floor_1")
    assert BAG_START_S < stamp_s(t.departure.header.stamp) < stamp_s(t.arrival.header.stamp) < BAG_END_S
    assert stamp_s(t.header.stamp) == stamp_s(t.arrival.header.stamp)


def test_the_markers_draw_both_floors_paths_and_the_transition(run) -> None:  # type: ignore[no-untyped-def]
    node, _ = run
    assert node.markers, "no markers"
    markers = node.markers[-1].markers
    assert markers[0].action == Marker.DELETEALL  # the array replaces the one before
    assert all(m.header.frame_id == "map" for m in markers)
    paths = {m.id: m for m in markers if m.ns == "path"}
    assert sorted(paths) == [0, 1]
    assert all(m.type == Marker.LINE_LIST and len(m.points) >= 20 and len(m.points) % 2 == 0 for m in paths.values())
    assert all(not m.colors and min(m.color.r, m.color.g, m.color.b) > 0.9 for m in paths.values())  # white lines
    # And as bands in the paths' planes, white between black borders, for a viewer with a light background or thin lines.
    bands = {m.id: m for m in markers if m.ns == "path_band"}
    assert sorted(bands) == [0, 1]
    for k, m in bands.items():
        assert m.type == Marker.TRIANGLE_LIST and len(m.points) >= 18 and len(m.points) % 18 == 0
        assert len(m.colors) == len(m.points)
        assert {round(c.r, 2) for c in m.colors} == {round(245 / 255, 2), round(20 / 255, 2)}
        assert all(c.r == c.g == c.b and c.a == 1.0 for c in m.colors)
        line_z = [p.z for p in paths[k].points]
        assert min(line_z) - 1e-6 <= min(p.z for p in m.points) and max(p.z for p in m.points) <= max(line_z) + 1e-6
    z = {k: float(np.mean([p.z for p in m.points])) for k, m in paths.items()}
    assert abs(z[1] - z[0] - FLOOR_HEIGHT_M) < PLACEMENT_TOL_M, z  # placed in the building, one over the other
    # The ride: an arrow straight up from where it left to the height it reached, a ball at each end.
    (arrow,) = [m for m in markers if m.ns == "transition"]
    assert arrow.type == Marker.ARROW and len(arrow.points) == 2
    a, b = arrow.points
    assert (a.x, a.y) == (b.x, b.y) and abs(b.z - a.z - FLOOR_HEIGHT_M) < PLACEMENT_TOL_M
    (ends,) = [m for m in markers if m.ns == "transition_ends"]
    assert ends.type == Marker.SPHERE_LIST and len(ends.points) == 2
    assert (ends.points[0].z, ends.points[1].z) == (a.z, b.z)
    (label,) = [m for m in markers if m.ns == "transition_label"]
    assert label.type == Marker.TEXT_VIEW_FACING and label.text.startswith("elevator 0->1 +"), label.text
    assert label.text.endswith(" m")


def test_the_map_cloud_carries_every_floor_with_its_number(run) -> None:  # type: ignore[no-untyped-def]
    node, _ = run
    assert node.map_clouds, "no map cloud"
    cloud = node.map_clouds[-1]
    assert cloud.header.frame_id == "map"
    assert [f.name for f in cloud.fields] == ["x", "y", "z", "floor", "rgb"]
    assert BAG_START_S < stamp_s(cloud.header.stamp) < BAG_END_S
    p = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z", "floor"))
    assert len(p) == cloud.width > 1000
    floors = p[:, 3]
    assert set(np.unique(floors).tolist()) == {0.0, 1.0}
    z0, z1 = np.median(p[floors == 0, 2]), np.median(p[floors == 1, 2])
    assert abs(z1 - z0 - FLOOR_HEIGHT_M) < PLACEMENT_TOL_M, (z0, z1)
    # No colours from the camera in this profile: every point has its floor's colour, the live view's.
    rgb = point_cloud2.read_points_numpy(cloud, field_names=("rgb",)).reshape(-1).view(np.uint32)
    assert set(np.unique(rgb[floors == 0]).tolist()) == {(31 << 16) | (119 << 8) | 180}
    assert set(np.unique(rgb[floors == 1]).tolist()) == {(255 << 16) | (127 << 8) | 14}
    # The first clouds, before the ride, held floor 0 alone.
    first = point_cloud2.read_points_numpy(node.map_clouds[0], field_names=("floor",))
    assert set(np.unique(first).tolist()) == {0.0}


def test_the_floor_cloud_carries_the_time_of_the_data(run) -> None:  # type: ignore[no-untyped-def]
    node, _ = run
    assert node.floor_clouds, "no floor cloud"
    stamps = [stamp_s(c.header.stamp) for c in node.floor_clouds]
    assert all(BAG_START_S < s < BAG_END_S for s in stamps), stamps  # not the wall clock
    assert stamps == sorted(stamps)
    assert {c.header.frame_id for c in node.floor_clouds} == {"floor_0", "floor_1"}


def test_the_view_of_the_saved_map_does_not_go_back_in_time(run) -> None:  # type: ignore[no-untyped-def]
    # The last view, after the saved map's optimization, keeps the time of the last data: stamped with the last keyframe,
    # earlier than the frames after it, it went back in time (the odometry, the transforms and the clouds).
    node, _ = run
    stamps = [stamp_s(o.header.stamp) for o in node.odometry]
    assert len(stamps) > 100, len(stamps)
    assert stamps[-1] >= max(stamps), (stamps[-1], max(stamps))


def test_the_floor_state_says_the_floors_height_was_measured(run) -> None:  # type: ignore[no-untyped-def]
    # Both floors' heights measured (the elevator ride's): none is a guess (ADR-0174).
    node, _ = run
    floors = {s.floor for s in node.floor_states if s.state == "on_floor"}
    assert floors == {0, 1}, floors
    assert all(s.height_known for s in node.floor_states if s.state == "on_floor")


def test_the_floor_state_says_the_floor_is_placed(run) -> None:  # type: ignore[no-untyped-def]
    # Both floors placed (the ride measured): `placed` is true on each (ADR-0178).
    node, _ = run
    assert all(s.placed for s in node.floor_states if s.state == "on_floor")


def test_the_camera_view_is_published_as_plain_images(run) -> None:  # type: ignore[no-untyped-def]
    node, _ = run
    assert node.keypoint_images and node.depths
    image, depth = node.keypoint_images[-1], node.depths[-1]
    assert image.encoding == "rgb8" and depth.encoding == "16UC1"
    assert (image.width, image.height) == (depth.width, depth.height) and 0 < image.width <= 320
    assert BAG_START_S < stamp_s(image.header.stamp) < BAG_END_S
    assert BAG_START_S < stamp_s(depth.header.stamp) < BAG_END_S
    # The bag carries features, not images: the keypoints are painted on black, in the colours of their use.
    rgb = np.frombuffer(bytes(image.data), dtype=np.uint8).reshape(image.height, image.step)[:, :image.width * 3]
    colours = {tuple(c) for c in rgb.reshape(-1, 3).tolist()} - {(0, 0, 0)}
    assert colours and colours <= {(230, 40, 40), (255, 140, 0), (40, 220, 40), (0, 200, 255)}, colours
    assert (40, 220, 40) in colours  # keypoints the tracking used
    mm = np.frombuffer(bytes(depth.data), dtype="<u2")
    assert mm.max() > 300  # millimetres


def test_at_the_end_of_the_bag_the_building_is_shown_as_the_fusion_places_it(run) -> None:  # type: ignore[no-untyped-def]
    node, log = run
    # A viewer listened: the floors were fused for it (the profile does not write the fusion), and the last cloud and
    # markers place them so; the TF tree is left as it was.
    assert "the building is shown with its 2 floors placed by the fusion" in log, log[-3000:]
    assert log.index("save_map:") < log.index("the building is shown with")  # fused once the map was saved
    cloud = node.map_clouds[-1]
    p = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z", "floor"))
    z0, z1 = np.median(p[p[:, 3] == 0, 2]), np.median(p[p[:, 3] == 1, 2])
    assert abs(z1 - z0 - FLOOR_HEIGHT_M) < PLACEMENT_TOL_M, (z0, z1)


def test_the_robot_is_drawn_where_it_is_with_its_pole_above_the_building(run) -> None:  # type: ignore[no-untyped-def]
    node, _ = run
    assert node.robots, "no robot"
    markers = {m.ns: m for m in node.robots[-1].markers}
    assert set(markers) == {"robot_base", "robot_pole", "robot_mark", "robot_outline"}
    assert all(m.header.frame_id == "map" for m in markers.values())
    assert BAG_START_S < stamp_s(markers["robot_base"].header.stamp) < BAG_END_S
    # It ended on the floor it rode to: the ball about a floor up, the pole from it to above every point of the
    # building, the arrowhead on top.
    base = markers["robot_base"].pose.position
    assert abs(base.z - FLOOR_HEIGHT_M) < PLACEMENT_TOL_M + 0.5, base
    top = markers["robot_pole"].points[1].z
    z = point_cloud2.read_points_numpy(node.map_clouds[-1], field_names=("z",)).reshape(-1)
    assert top > np.quantile(z, 0.99), (top, np.quantile(z, 0.99))
    assert all(abs(p.z - top) < 1e-9 for p in markers["robot_mark"].points)


def test_the_top_view_has_every_path_and_transition_above_the_building(run) -> None:  # type: ignore[no-untyped-def]
    node, _ = run
    assert node.top_views, "no top view"
    markers = node.top_views[-1].markers
    assert markers[0].action == Marker.DELETEALL
    drawn = [m for m in markers if m.points]
    assert {m.ns for m in drawn} >= {"path", "path_band", "transition", "transition_ends"}
    heights = {round(p.z, 6) for m in drawn for p in m.points}
    assert len(heights) == 1, heights  # all at one height
    z = point_cloud2.read_points_numpy(node.map_clouds[-1], field_names=("z",)).reshape(-1)
    assert heights.pop() >= np.quantile(z, 0.99)  # above (nearly) every point of the building
    assert sorted(m.id for m in markers if m.ns == "path") == [0, 1]


def test_the_level_line_draws_each_floor_in_its_series_and_the_ride_in_the_transitions(run) -> None:  # type: ignore[no-untyped-def]
    node, _ = run
    assert node.levels, "no level line"

    def drawn(m: LevelLine) -> set[int]:
        return {k for k, v in enumerate(m.floors) if not np.isnan(v)} | ({-1} if not np.isnan(m.transition) else set())

    # Every sample in the series of its floor (and the one it just left), at its height; nothing else drawn.
    for m in node.levels:
        own = max(m.floor, -1)
        assert own in drawn(m) and len(drawn(m)) <= 2, (m.floor, drawn(m))
        assert (m.transition if own < 0 else m.floors[own]) == m.height
        assert m.header.frame_id == "map" and BAG_START_S <= stamp_s(m.header.stamp) < BAG_END_S
    # One series per floor found: one before the ride, two after it.
    assert len(node.levels[0].floors) == 1 and len(node.levels[-1].floors) == 2
    on = {k: [m.height for m in node.levels if m.floor == k] for k in (0, 1)}
    assert on[0] and on[1] and any(m.floor < 0 for m in node.levels)  # both floors and the ride
    assert abs(np.median(on[1]) - np.median(on[0]) - FLOOR_HEIGHT_M) < PLACEMENT_TOL_M
    # The floor reached joins the ride: the sample where it leaves the transition is in both.
    assert any(drawn(m) == {-1, 1} for m in node.levels)


def test_no_imu_is_published_when_the_profile_uses_none(run) -> None:  # type: ignore[no-untyped-def]
    node, _ = run
    assert not node.imus  # this profile has no IMU (test_node_with_profiles checks one that has)
