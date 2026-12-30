"""`strataslam profile`: writes a robot's profile from what a rosbag, or the live robot, publishes.

`suggest` picks the sensors from the messages heard (a DoctorData, as the doctor's checks) and says why; `write` is the
YAML of the choices, the same that the web form writes (docs/javascripts/profile_builder.mjs). Both are pure functions,
tested without ROS.
"""

from __future__ import annotations

import math
import re
import sys
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from strataslam_tools import doctor
from strataslam_tools.profile import load_profile

Choices = dict[str, Any]

PLATFORMS = {"ground": "a robot on wheels or legs", "handheld": "a person", "aerial": "a drone"}
PLACES = {"floors": "several floors", "planar": "one flat floor", "single": "one level with slopes, or outdoors"}

SENSOR_TYPES = {f"sensor_msgs/msg/{t}" for t in ("PointCloud2", "LaserScan", "Image", "CameraInfo", "Imu", "FluidPressure",
                                                 "NavSatFix")} | {"nav_msgs/msg/Odometry"}
DEPTH = ("16UC1", "32FC1")
COLOUR = ("rgb8", "bgr8", "rgba8", "bgra8")
GREY = ("mono8", "8UC1")
OAK_NOISE = {"accel_noise_density": "1.57e-3", "gyro_noise_density": "1.22e-4"}


@dataclass
class Suggestion:
    choices: Choices
    found: list[str] = field(default_factory=list)     # what the profile uses, and its measured rate
    left_out: list[str] = field(default_factory=list)  # what it does not, and why
    platform_known: bool = False


def _rate(data: doctor.DoctorData, name: str) -> float:
    t = data.topics[name]
    return doctor.rate_hz(sorted(t.header_stamps or t.recv_times))


def _frame(data: doctor.DoctorData, name: str) -> str:
    return str(data.topics[name].samples[0].header.frame_id).lstrip("/")


def _shared(a: str, b: str) -> int:
    """How many leading parts two topic names share."""
    n = 0
    for x, y in zip(a.strip("/").split("/")[:-1], b.strip("/").split("/")[:-1]):
        if x != y:
            break
        n += 1
    return n


def _cameras(data: doctor.DoctorData, images: list[str], infos: list[str]) -> tuple[list[dict[str, str]], list[str]]:
    """The RGB-D cameras: a colour image, the depth that goes with it (in its frame, if any is) and its camera_info."""
    enc = {t: str(data.topics[t].samples[0].encoding) for t in images}
    depths = [t for t in images if enc[t] in DEPTH]
    colours = [t for t in images if enc[t] in COLOUR] or [t for t in images if enc[t] in GREY]
    size = {t: (data.topics[t].samples[0].width, data.topics[t].samples[0].height) for t in images + infos}
    out: list[dict[str, str]] = []
    problems: list[str] = []
    taken: set[str] = set()
    # The depth aligned to the colour is in its frame; one that is not is only paired with a colour of its own driver.
    pairs = [(c, d) for c in colours for d in depths if _frame(data, c) == _frame(data, d) or _shared(c, d) > 0]
    pairs.sort(key=lambda p: (_frame(data, p[0]) != _frame(data, p[1]), size[p[0]] != size[p[1]], -_shared(*p), len(p[0]), p))
    for c, d in pairs:
        if _frame(data, c) in taken or _frame(data, d) in taken:
            continue
        same = [i for i in infos if size[i] == size[c] and _frame(data, i) in ("", _frame(data, c), _frame(data, d)) and _shared(i, c) > 0]
        if not same:
            problems.append(f"camera {c}: no camera_info of its size, {size[c][0]}x{size[c][1]}")
            continue
        info = max(same, key=lambda i: (_shared(i, c), -len(i)))
        taken |= {_frame(data, c), _frame(data, d)}
        out.append({"rgb": c, "depth": d, "info": info})
    if depths and not out and not problems:
        problems.append(f"depth {depths[0]}: no colour image goes with it")
    if colours and not depths:
        problems.append(f"image {colours[0]}: a camera needs its depth too, and there is none")
    return sorted(out, key=lambda k: k["rgb"]), problems


def _base_frame(data: doctor.DoctorData, graph: doctor.TfGraph, odometry: str, sensor: str) -> str:
    """The frame the odometry moves; without one, the top of the tree the sensor hangs from."""
    moved = str(data.topics[odometry].samples[0].child_frame_id).lstrip("/") if odometry else ""
    if moved and graph.path(moved, sensor) is not None:
        return moved
    parents = {c: p for p, c in graph.edges}
    top = sensor
    seen = {top}
    while top in parents and parents[top] not in seen and not re.search(r"(^|[_/])(odom|map|world)$", parents[top]):
        top = parents[top]
        seen.add(top)
    return top


def suggest(data: doctor.DoctorData, others: dict[str, str] | None = None, platform: str = "") -> Suggestion:
    """The choices for what was heard. `others`: the topics that were not read (name -> type), for the hints they give."""
    others = others or {}
    s = Suggestion({"platform": platform, "base": "base_link", "place": "floors", "height": ""})
    c = s.choices
    graph = doctor.TfGraph(data.tf_static, data.tf_dynamic)
    of: dict[str, list[str]] = {}
    for name, heard in sorted(data.topics.items()):
        if heard.samples:
            of.setdefault(heard.type.split("/")[-1], []).append(name)

    # ---- What sees: LiDARs and cameras
    cameras, problems = _cameras(data, of.get("Image", []), of.get("CameraInfo", []))
    s.left_out += problems
    depth_frames = {_frame(data, t) for t in of.get("Image", []) if data.topics[t].samples[0].encoding in DEPTH
                    and any(t == k["depth"] for k in cameras)}
    size = {t: max(int(m.width) * int(m.height) for m in data.topics[t].samples) for t in of.get("PointCloud2", [])}
    lidars: dict[str, str] = {}  # frame -> topic, the fullest cloud of each
    for t in sorted(size, key=lambda t: (-size[t], len(t))):
        if _frame(data, t) in depth_frames:
            s.left_out.append(f"cloud {t}: it is the depth camera's")
        elif _frame(data, t) in lidars:
            s.left_out.append(f"cloud {t}: the same LiDAR as {lidars[_frame(data, t)]}, that has more points or a shorter name")
        elif size[t] == 0:
            s.left_out.append(f"cloud {t}: empty")
        else:
            lidars[_frame(data, t)] = t

    # ---- What carries it
    wheels = any("wheel" in child for _, child in graph.edges) or any(re.search(r"(^|/)(cmd_vel|joy)$", t) for t in others)
    flies = any(re.search(r"(^|/)(mavros|fmu|px4)(/|$)", t) for t in others)
    odometry = sorted(of.get("Odometry", []), key=lambda t: (bool(re.search("laser|lidar|visual|slam|icp|vio|lio", t)), "filtered" in t, len(t), t))
    s.platform_known = bool(platform or wheels or flies or odometry)
    c["platform"] = platform or ("aerial" if flies else "ground" if wheels or odometry else "handheld")
    ground = c["platform"] == "ground"

    scans = of.get("LaserScan", [])
    c["lidar"] = "3d" if lidars else "2d" if scans and ground else ""
    main = next(iter(lidars.values()), "") if c["lidar"] == "3d" else scans[0] if c["lidar"] else ""
    first = main or (cameras[0]["depth"] if cameras else "")
    if scans and not lidars and not ground:
        s.left_out.append(f"laser {scans[0]}: a 2D laser is only for a robot on wheels")
    if not first:
        s.left_out.append("nothing to map with: it needs a PointCloud2, a LaserScan, or a depth image with its colour")
        c["lidar"] = c["camera"] = ""
        return s
    c["base"] = _base_frame(data, graph, odometry[0] if odometry and ground else "", _frame(data, first))

    def mounted(t: str, what: str) -> bool:
        if graph.path(c["base"], _frame(data, t)) is not None:
            return True
        s.left_out.append(f"{what} {t}: no transform from {c['base']} to {_frame(data, t)}: publish it to use it")
        return False

    if main:
        c["scan"] = main
        if c["lidar"] == "2d":
            far = float(data.topics[main].samples[0].range_max)
            c["near"], c["far"] = "0.1", f"{min(far, 30.0):g}" if math.isfinite(far) and far > 0.1 else "10"
        else:
            c["near"], c["far"] = "0.5", "50"
        extra = [t for t in list(lidars.values())[1:] if mounted(t, "LiDAR")] if c["lidar"] == "3d" else []
        c["scans"] = ", ".join(extra)
        for t in [main, *extra]:
            s.found.append(f"LiDAR {t}: {c['lidar'].upper()}, {_rate(data, t):.0f} Hz")
        s.left_out += [f"laser {t}: the {'3D LiDAR' if c['lidar'] == '3d' else 'profile takes one, and it'} is used" for t in scans if t != main]

    cameras = [k for k in cameras if mounted(k["depth"], "camera")]
    c["camera"], c["cameras"] = "", str(len(cameras))
    for n, k in enumerate(cameras, start=1):
        for key, t in k.items():
            c[key + ("" if n == 1 else str(n))] = t
        s.found.append(f"camera {k['rgb']}: with {k['depth']}, {_rate(data, k['rgb']):.0f} Hz")
    oak = bool(cameras) and "oak" in cameras[0]["rgb"].lower() + _frame(data, cameras[0]["rgb"]).lower()
    if cameras:
        c["camera"] = "oak" if oak else "other"
        c["depth_min"], c["depth_max"] = (0.4 if oak else 0.3), 6

    # ---- The others
    imus: list[str] = []
    for t in of.get("Imu", []):
        a = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for m in data.topics[t].samples])
        hz, g = _rate(data, t), float(np.linalg.norm(a.mean(0)))
        if hz < 50:
            s.left_out.append(f"IMU {t}: {hz:.0f} Hz, it needs 50 at least, and better 100")
        elif not abs(g - 9.81) < 1.5:
            s.left_out.append(f"IMU {t}: its acceleration is {g:.1f}, not the 9.8 m/s^2 of gravity")
        elif mounted(t, "IMU"):
            imus.append(t)
    imus.sort(key=lambda t: (-round(_rate(data, t) / 20), len(t), t))
    c["imu"], c["imuTopic"] = bool(imus), imus[0] if imus else "/imu"
    if imus:
        s.found.append(f"IMU {imus[0]}: {_rate(data, imus[0]):.0f} Hz")
        c["noise"] = OAK_NOISE if re.search(r"(^|/|_)oak", imus[0]) else {}
        s.left_out += [f"IMU {t}: {imus[0]} is used" + ("" if _frame(data, t) == _frame(data, imus[0]) else "; this one can be its backup_topic")
                       for t in imus[1:]]

    pressure = []
    for t in of.get("FluidPressure", []):
        one = doctor.check_barometer({"sensors": {"barometer": {"topic": t}}}, data)
        if one.status == doctor.FAIL:
            s.left_out.append(f"barometer {t}: {one.detail}, {one.hint}")
        else:
            pressure.append(t)
    c["baro"], c["baroTopic"] = bool(pressure), pressure[0] if pressure else "/pressure"
    if pressure:
        s.found.append(f"barometer {pressure[0]}: {_rate(data, pressure[0]):.0f} Hz")
        s.left_out += [f"barometer {t}: {pressure[0]} is used" for t in pressure[1:]]

    c["odom"], c["odomTopic"], c["odomFrame"] = False, "", ""
    if ground:
        in_tf = next((p for (p, _), (_, fixed) in graph.edges.items() if not fixed and re.search(r"(^|_)odom$", p)
                      and graph.path(p, c["base"]) is not None), "")
        if odometry:
            c["odom"], c["odomTopic"] = True, odometry[0]
            s.found.append(f"odometry {odometry[0]}: {_rate(data, odometry[0]):.0f} Hz")
            s.left_out += [f"odometry {t}: {odometry[0]} is used" for t in odometry[1:]]
        elif in_tf:
            c["odom"], c["odomFrame"] = True, in_tf
            s.found.append(f"odometry in TF: {in_tf} -> {c['base']}")
    else:
        s.left_out += [f"odometry {t}: used only on a robot on wheels" for t in odometry]

    fixes = of.get("NavSatFix", [])
    good = [t for t in fixes if any(m.status.status >= 0 and math.isfinite(m.latitude) for m in data.topics[t].samples)]
    c["gnss"], c["gnssTopic"] = bool(good), good[0] if good else "/gps/fix"
    if good:
        s.found.append(f"GPS {good[0]}: {_rate(data, good[0]):.0f} Hz")
    s.left_out += [f"GPS {t}: no position yet" if t not in good else f"GPS {t}: {good[0]} is used" for t in fixes if t != c["gnssTopic"] or not good]

    for t, kind in sorted(others.items()):
        if kind.endswith("/CompressedImage"):
            s.left_out.append(f"image {t}: compressed; republish it as sensor_msgs/Image")
        elif kind.startswith("livox"):
            s.left_out.append(f"LiDAR {t}: {kind}; set the driver to publish PointCloud2")
    if c["lidar"] == "2d" and not c["baro"]:
        c["place"] = "planar"
    return s


# ---------------------------------------------------------------- the YAML

_RESERVED = re.compile(r"^(true|false|yes|no|on|off|null|y|n|~|[\d.].*)$", re.IGNORECASE)


def _text(name: str) -> str:
    return f'"{name.strip()}"' if _RESERVED.match(name.strip()) else name.strip()


def write(c: Choices) -> str:
    """The profile of some choices, as the web form writes it."""
    out = ["strataslam:", "  version: 1", "", "robot:", f"  platform: {c['platform']}", f"  base_frame: {_text(c['base'])}", "", "sensors:"]
    lidar = c.get("lidar", "")
    if lidar:
        out += ["  lidar:", f"    topic: {_text(c['scan'])}", *(["    type: 2d"] if lidar == "2d" else []),
                "    # m: far enough to leave the robot's body out",
                f"    min_range: {float(c['near']):g}", f"    max_range: {float(c['far']):g}"]
        scans = re.split(r"[\s,]+", c.get("scans", "").strip()) if c.get("scans", "").strip() else []
        if lidar == "3d" and scans:
            out += ["    # more LiDARs, joined to the first", "    extra_topics:", *(f"      - {_text(t)}" for t in scans)]
    if c.get("camera"):
        out += ["  camera:", f"    rgb_topic: {_text(c['rgb'])}", "    # aligned to the colour image", f"    depth_topic: {_text(c['depth'])}",
                f"    info_topic: {_text(c['info'])}", "    # m: where the camera is accurate",
                f"    depth_min: {c['depth_min']}", f"    depth_max: {c['depth_max']}"]
        more = range(2, int(c["cameras"]) + 1)
        if more:
            out += ["    # they work with the first one", "    extra_cameras:"]
        for n in more:
            out += [f"      - rgb_topic: {_text(c[f'rgb{n}'])}", f"        depth_topic: {_text(c[f'depth{n}'])}",
                    f"        info_topic: {_text(c[f'info{n}'])}"]
    if c.get("imu"):
        out += ["  imu:", f"    topic: {_text(c['imuTopic'])}"]
        if c.get("noise"):
            out += ["    # from its datasheet", "    noise:", *(f"      {k}: {v}" for k, v in c["noise"].items())]
    if c.get("baro"):
        out += ["  barometer:", f"    topic: {_text(c['baroTopic'])}"]
    if c.get("odom"):
        out += ["  external_odometry:"]
        out += [f"    topic: {_text(c['odomTopic'])}"] if c.get("odomTopic") else ["    # read from TF", f"    frame: {_text(c['odomFrame'])}"]
        if lidar:
            out += ["    # the LiDAR uses it too", "    prior: true"]
    if c.get("gnss"):
        out += ["  gnss:", f"    topic: {_text(c['gnssTopic'])}"]
    if c.get("camera"):
        out += ["", "fusion:", "  # without it the camera does not recognise places", "  vocabulary: default", "  colorize_cloud: true"]
    out += ["", "multifloor:", f"  mode: {c['place']}"]
    if c["place"] == "floors":
        height = str(c.get("height", "")).strip().replace(",", ".")
        out += ["  # m between floors; null: not known", f"  floor_height_prior: {f'{float(height):g}' if height else 'null'}"]
    out += ["", "output:", '  map_dir: "~/strataslam_maps/{date}_{time}"']
    if c["place"] == "floors":
        out += ["  # puts the floors together at the end", "  fuse_on_save: true"]
    return "\n".join(out) + "\n"


# ---------------------------------------------------------------- the command

def ask(question: str, options: dict[str, str], default: str, read: Callable[[str], str] = input) -> str:
    """One of `options`, by its number or its name; Enter takes the default."""
    print(question)
    names = list(options)
    for i, name in enumerate(names, start=1):
        print(f"  {i}. {options[name]}{'  [Enter]' if name == default else ''}")
    while True:
        answer = read("> ").strip().lower()
        if not answer:
            return default
        if answer in options:
            return answer
        if answer.isdigit() and 1 <= int(answer) <= len(names):
            return names[int(answer) - 1]
        print(f"a number from 1 to {len(names)}")


def places(c: Choices) -> dict[str, str]:
    """What the place can be: a flat floor is only for a robot on wheels."""
    return {k: v for k, v in PLACES.items() if k != "planar" or c["platform"] == "ground"}


def run(bag: str | None, out: str, platform: str = "", place: str = "", seconds: float = 10.0, force: bool = False,
        interactive: bool | None = None, read: Callable[[str], str] = input) -> int:
    """0: written. 1: not written (the file exists, or there is nothing to map with)."""
    path = Path(out).expanduser()
    if path.exists() and not force:
        print(f"{path} exists: give another name with --out, or --force to write over it", file=sys.stderr)
        return 1
    if interactive is None:
        interactive = sys.stdin.isatty()
    topics = doctor.bag_topics(bag) if bag else doctor.live_topics()
    wanted = {n: t for n, t in topics.items() if t in SENSOR_TYPES}
    others = {n: t for n, t in topics.items() if t not in SENSOR_TYPES}
    data = doctor.collect_from_bag(bag, set(wanted), seconds=seconds) if bag else doctor.collect_live(wanted, seconds)
    s = suggest(data, others, platform)
    if not platform and interactive:
        platform = ask("What carries the sensors?", PLATFORMS, s.choices["platform"], read)
        s = suggest(data, others, platform)
    if s.found:
        s.choices["place"] = place or (ask("What is the place like?", places(s.choices), s.choices["place"], read) if interactive else s.choices["place"])
    for title, lines in (("In the profile:", s.found), ("Left out:", s.left_out)):
        if lines:
            print("\n".join([title, *(f"  {line}" for line in lines), ""]))
    if not s.found:
        return 1
    if s.choices["place"] not in places(s.choices):
        print("a flat floor (planar) is only for a robot on wheels", file=sys.stderr)
        return 1
    if not platform and not s.platform_known:
        print(f"Nothing says what carries the sensors: taken as {PLATFORMS[s.choices['platform']]} (--platform to change it)\n")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(write(s.choices))
    checks = doctor.run_checks(load_profile(path), data, profile_path=str(path))
    print(doctor.format_table(checks))
    print(f"\nWritten: {path}. Read it, then: strataslam map {path}")
    return 0
