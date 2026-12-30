"""strataslam profile: the sensors picked from what is heard, and the YAML, the same that the web form writes."""

import types
from pathlib import Path

import numpy as np
import pytest
import yaml
from test_doctor import camera_info, hdr, image, imu, ns, tf

from strataslam_tools import cli, doctor, profile_maker

SAMPLES = Path(__file__).resolve().parents[2] / "strataslam_core" / "test" / "profile_builder"


def heard(kind: str, hz: float, make) -> doctor.TopicData:  # type: ignore[no-untyped-def]
    stamps = [1000.0 + i / hz for i in range(max(3, int(3 * hz)))]
    package = "nav_msgs" if kind == "Odometry" else "sensor_msgs"
    return doctor.TopicData(f"{package}/msg/{kind}", stamps, stamps, [make(t) for t in stamps[:10]])


def cloud(frame: str, points: int, hz: float = 10) -> doctor.TopicData:
    return heard("PointCloud2", hz, lambda t: ns(header=hdr(frame, t), width=points, height=1))


def scan(frame: str, far: float = 25.0) -> doctor.TopicData:
    return heard("LaserScan", 10, lambda t: ns(header=hdr(frame, t), range_max=far))


def pictures(frame: str, enc: str, w: int = 32, h: int = 24) -> doctor.TopicData:
    return heard("Image", 30, lambda t: image(frame, t, enc, w=w, h=h))


def info(frame: str, w: int = 32, h: int = 24) -> doctor.TopicData:
    def make(t: float) -> types.SimpleNamespace:
        m = camera_info(t, w, h)
        m.header.frame_id = frame
        return m
    return heard("CameraInfo", 30, make)


def inertial(frame: str, hz: float = 200, up: float = 9.81) -> doctor.TopicData:
    def make(t: float) -> types.SimpleNamespace:
        m = imu(t, (0.0, 0.0, up))
        m.header.frame_id = frame
        return m
    return heard("Imu", hz, make)


def odometry(child: str = "base_footprint") -> doctor.TopicData:
    return heard("Odometry", 50, lambda t: ns(header=hdr("odom", t), child_frame_id=child))


def gps(status: int) -> doctor.TopicData:
    return heard("NavSatFix", 1, lambda t: ns(header=hdr("gps", t), status=ns(status=status), latitude=40.0))


def pressure(value: float) -> doctor.TopicData:
    return heard("FluidPressure", 10, lambda t: ns(header=hdr("baro", t), fluid_pressure=value))


def data(topics: dict[str, doctor.TopicData], *static: tuple[str, str]) -> doctor.DoctorData:
    return doctor.DoctorData(topics=topics, tf_static=[tf(p, c) for p, c in static])


def camera(name: str, frame: str) -> dict[str, doctor.TopicData]:
    return {f"{name}/color/image_raw": pictures(frame, "rgb8"), f"{name}/color/camera_info": info(frame),
            f"{name}/aligned_depth_to_color/image_raw": pictures(frame, "16UC1")}


ROBOT = {"/points": cloud("lidar", 5000), "/imu/data": inertial("imu"), "/odom": odometry()}
ON_ROBOT = (("base_footprint", "base_link"), ("base_link", "lidar"), ("base_link", "imu"))


def test_a_robot_on_wheels() -> None:
    s = profile_maker.suggest(data(dict(ROBOT), *ON_ROBOT))
    prof = yaml.safe_load(profile_maker.write(s.choices))
    assert s.platform_known and prof["robot"] == {"platform": "ground", "base_frame": "base_footprint"}
    assert prof["sensors"] == {"lidar": {"topic": "/points", "min_range": 0.5, "max_range": 50}, "imu": {"topic": "/imu/data"},
                               "external_odometry": {"topic": "/odom", "prior": True}}
    assert prof["multifloor"] == {"mode": "floors", "floor_height_prior": None} and not s.left_out


def test_what_is_no_use_is_left_out_and_said() -> None:
    d = data({**ROBOT, "/slow/imu": inertial("imu", hz=10), "/g/imu": inertial("imu", up=1.0), "/far/imu": inertial("nowhere"),
              "/imu/data_raw": inertial("imu"), "/points_filtered": cloud("lidar", 900), "/other/imu": inertial("imu2"),
              "/gps/fix": gps(-1), "/room": pressure(20.0), "/laser_odom": odometry(), "/scan": scan("lidar")},
             *ON_ROBOT, ("base_link", "imu2"))
    s = profile_maker.suggest(d, {"/cam/compressed": "sensor_msgs/msg/CompressedImage", "/livox/lidar": "livox_ros_driver2/msg/CustomMsg"})
    c = s.choices
    assert (c["scan"], c["scans"], c["imuTopic"], c["odomTopic"], c["gnss"], c["baro"]) == ("/points", "", "/imu/data", "/odom", False, False)
    why = "\n".join(s.left_out)
    for text in ("/slow/imu: 10 Hz", "/g/imu: its acceleration is 1.0", "/far/imu: no transform from base_footprint to nowhere",
                 "/imu/data_raw: /imu/data is used\n", "/points_filtered: the same LiDAR as /points", "/other/imu: /imu/data is used; this one can be its backup",
                 "/gps/fix: no position yet", "/room: mean 20", "/laser_odom: /odom is used", "/scan: the 3D LiDAR is used",
                 "/cam/compressed: compressed", "/livox/lidar: livox_ros_driver2/msg/CustomMsg"):
        assert text in why + "\n", text
    assert len(s.left_out) == 12


def test_a_barometer_and_a_gps_that_work() -> None:
    s = profile_maker.suggest(data({**ROBOT, "/pressure": pressure(94900.0), "/gps/fix": gps(0), "/gps2/fix": gps(0)}, *ON_ROBOT))
    prof = yaml.safe_load(profile_maker.write(s.choices))
    assert prof["sensors"]["barometer"] == {"topic": "/pressure"} and prof["sensors"]["gnss"] == {"topic": "/gps/fix"}
    assert s.left_out == ["GPS /gps2/fix: /gps/fix is used"]


def test_a_camera_is_its_colour_with_the_depth_aligned_to_it() -> None:
    # As a RealSense: its infrared images are in the frame of the depth that is not aligned, and its cloud is no LiDAR.
    d = data({**camera("/cam", "colour"), "/cam/infra1/image": pictures("depth", "mono8"), "/cam/depth/image_raw": pictures("depth", "16UC1"),
              "/cam/infra1/camera_info": info("depth"), "/cam/color/small/camera_info": info("colour", 16, 12),
              "/cam/points": cloud("colour", 700)}, ("cam_link", "colour"), ("cam_link", "depth"))
    s = profile_maker.suggest(d)
    c = s.choices
    assert (c["platform"], s.platform_known, c["base"], c["lidar"], c["cameras"]) == ("handheld", False, "cam_link", "", "1")
    assert (c["rgb"], c["depth"], c["info"]) == ("/cam/color/image_raw", "/cam/aligned_depth_to_color/image_raw", "/cam/color/camera_info")
    assert s.left_out == ["cloud /cam/points: it is the depth camera's"]


def test_a_depth_that_is_not_aligned_is_left_to_the_doctor() -> None:
    d = data({"/cam/rgb/image": pictures("colour", "bgr8"), "/cam/rgb/camera_info": info("colour"), "/cam/depth/image": pictures("depth", "16UC1")},
             ("cam_link", "colour"), ("cam_link", "depth"))
    s = profile_maker.suggest(d)
    prof = yaml.safe_load(profile_maker.write(s.choices))
    assert prof["sensors"]["camera"]["depth_topic"] == "/cam/depth/image"
    assert doctor.check_depth_registered(prof, d).status == doctor.FAIL


def test_cameras_that_cannot_be_used() -> None:
    colour = {"/cam/rgb/image": pictures("colour", "bgr8")}
    depth = {"/cam/depth/image": pictures("colour", "32FC1")}
    for topics, why in ((colour, "a camera needs its depth too"), (depth, "no colour image goes with it"), ({**colour, **depth}, "no camera_info of its size, 32x24")):
        s = profile_maker.suggest(data({**ROBOT, **topics}, *ON_ROBOT, ("base_link", "colour")))
        assert s.choices["camera"] == "" and why in s.left_out[0], s.left_out


def test_several_cameras_and_lidars() -> None:
    d = data({**ROBOT, **camera("/left", "left"), **camera("/right", "right"), **camera("/loose", "loose"), "/rear/points": cloud("rear", 4000)},
             *ON_ROBOT, ("base_link", "left"), ("base_link", "right"), ("base_link", "rear"))
    s = profile_maker.suggest(d)
    prof = yaml.safe_load(profile_maker.write(s.choices))
    assert prof["sensors"]["lidar"]["extra_topics"] == ["/rear/points"]
    assert prof["sensors"]["camera"]["rgb_topic"] == "/left/color/image_raw"
    assert [k["rgb_topic"] for k in prof["sensors"]["camera"]["extra_cameras"]] == ["/right/color/image_raw"]
    assert s.left_out == ["camera /loose/aligned_depth_to_color/image_raw: no transform from base_footprint to loose: publish it to use it"]


def test_a_2d_laser_is_for_a_robot_on_wheels() -> None:
    d = data({"/scan": scan("laser")}, ("base_link", "laser"))
    d.tf_dynamic = [tf("odom", "base_link"), tf("base_link", "left_wheel")]
    s = profile_maker.suggest(d)
    prof = yaml.safe_load(profile_maker.write(s.choices))
    assert prof["sensors"] == {"lidar": {"topic": "/scan", "type": "2d", "min_range": 0.1, "max_range": 25},
                               "external_odometry": {"frame": "odom", "prior": True}}
    assert prof["robot"]["base_frame"] == "base_link" and prof["multifloor"] == {"mode": "planar"}
    carried = profile_maker.suggest(d, platform="handheld")
    assert not carried.found and "only for a robot on wheels" in carried.left_out[0]


def test_what_carries_the_sensors() -> None:
    d = data({"/points": cloud("lidar", 5000), "/vio/odom": odometry("lidar")})
    assert profile_maker.suggest(d, {"/mavros/state": "mavros_msgs/msg/State"}).choices["platform"] == "aerial"
    s = profile_maker.suggest(d, platform="aerial")
    assert not s.choices["odom"] and s.choices["base"] == "lidar" and "only on a robot on wheels" in s.left_out[0]


# What docs/javascripts/profile_builder.mjs writes for the same choices (scripts/check_profile_builder.mjs has them).
LIDAR = {"platform": "ground", "base": "base_link", "place": "floors", "lidar": "3d", "scan": "/points", "near": "0.5", "far": "50",
         "imu": True, "imuTopic": "/imu", "odom": True, "odomTopic": "/odom"}
OAK = {"camera": "oak", "rgb": "/oak/color/image", "depth": "/oak/stereo/depth", "info": "/oak/color/camera_info", "cameras": "1", "depth_min": 0.4, "depth_max": 6}
MORE = {k + str(n): f"/oak{n}{v[4:]}" for n in (2, 3, 4) for k, v in OAK.items() if k in ("rgb", "depth", "info")}


@pytest.mark.parametrize(("sample", "choices"), [
    ("start", LIDAR),
    ("handheld_lidar", {**LIDAR, "platform": "handheld", "baro": True, "baroTopic": "/pressure", "odom": False}),
    ("aerial_lidar", {**LIDAR, "platform": "aerial", "odom": False, "place": "single", "gnss": True, "gnssTopic": "/gps/fix"}),
    ("ground_scan", {**LIDAR, "lidar": "2d", "scan": "/scan", "near": "0.1", "far": "10", "place": "planar", "imu": False, "odom": False}),
    ("handheld_oak", {**LIDAR, **OAK, "platform": "handheld", "base": "oak_base_frame", "lidar": "", "imuTopic": "/oak/imu", "odom": False,
                      "height": "3,2", "noise": profile_maker.OAK_NOISE}),
    ("several_cameras", {**LIDAR, **OAK, **MORE, "lidar": "", "cameras": "4"}),
    ("names_to_quote", {**LIDAR, "base": "yes", "scan": "null", "imuTopic": "on"}),
])
def test_it_writes_what_the_web_form_writes(sample: str, choices: profile_maker.Choices) -> None:
    assert profile_maker.write(choices) == (SAMPLES / f"{sample}.yaml").read_text()


@pytest.fixture
def robot(monkeypatch: pytest.MonkeyPatch) -> doctor.DoctorData:
    d = data({k: v for k, v in ROBOT.items() if k != "/odom"}, *ON_ROBOT)
    kinds = {**{k: v.type for k, v in d.topics.items()}, "/chatter": "std_msgs/msg/String"}
    monkeypatch.setattr(doctor, "bag_topics", lambda bag: kinds)
    monkeypatch.setattr(doctor, "live_topics", lambda: kinds)
    monkeypatch.setattr(doctor, "collect_from_bag", lambda bag, topics, seconds: d)
    monkeypatch.setattr(doctor, "collect_live", lambda topics, seconds: d)
    return d


def test_it_asks_what_the_bag_does_not_say(robot: doctor.DoctorData, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    answers = iter(["7", "1", "planar"])
    out = tmp_path / "new" / "robot.yaml"
    assert profile_maker.run("bag", str(out), interactive=True, read=lambda _: next(answers)) == 0
    prof = yaml.safe_load(out.read_text())
    assert prof["robot"]["platform"] == "ground" and prof["multifloor"]["mode"] == "planar"
    said = capsys.readouterr().out
    assert "a number from 1 to 3" in said and "lidar_rate" in said and "LiDAR /points: 3D, 10 Hz" in said


def test_it_asks_nothing_when_told(robot: doctor.DoctorData, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    out = tmp_path / "robot.yaml"
    assert profile_maker.run(None, str(out), interactive=False) == 0
    assert yaml.safe_load(out.read_text())["robot"]["platform"] == "handheld"
    assert "Nothing says what carries the sensors" in capsys.readouterr().out
    assert profile_maker.run("bag", str(out), interactive=False) == 1 and "exists" in capsys.readouterr().err
    assert profile_maker.run("bag", str(out), "aerial", "planar", force=True, interactive=False) == 1
    assert "only for a robot on wheels" in capsys.readouterr().err
    assert profile_maker.run("bag", str(out), "ground", force=True, interactive=True, read=lambda _: "") == 0
    robot.topics.clear()
    assert profile_maker.run("bag", str(tmp_path / "none.yaml"), interactive=False) == 1 and not (tmp_path / "none.yaml").exists()


def test_the_command(tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]) -> None:
    assert cli.main(["profile", str(tmp_path / "no_bag")]) == 3
    seen: list[object] = []
    monkeypatch.setattr(profile_maker, "run", lambda *a: seen.append(a) or 0)
    assert cli.main(["profile", str(tmp_path), "--platform", "ground", "--no-ask"]) == 0
    assert seen == [(str(tmp_path), "my_robot.yaml", "ground", "", 10.0, False, False)]
    for error in (ImportError("rclpy"), RuntimeError("no storage")):
        def broken(*a: object, error: Exception = error) -> int:
            raise error
        monkeypatch.setattr(profile_maker, "run", broken)
        assert cli.main(["profile"]) == 3
    assert "needs ROS 2" in capsys.readouterr().err


def test_a_cut_does_not_read_as_an_offset_of_a_frame() -> None:
    colour, depth = pictures("c", "rgb8"), pictures("c", "16UC1")
    colour.header_stamps, depth.header_stamps = [i / 10 for i in range(1, 51)], [i / 10 for i in range(50)]  # one began later
    d = doctor.DoctorData(topics={"/c": colour, "/d": depth})
    assert doctor.mean_offset(colour.header_stamps, depth.header_stamps) > 0.09
    doctor._end_together(d)
    assert doctor.mean_offset(colour.header_stamps, depth.header_stamps) < 1e-9


def test_tf_takes_a_frame_with_and_without_a_slash_for_the_same() -> None:
    g = doctor.TfGraph([tf("base_link", "camera"), tf("/camera", "/optical")], [])
    found = g.path("base_link", "optical")
    assert found is not None and np.allclose(found[0], np.eye(4))
