"""The viewer configurations the package ships (config/): every topic RViz2 and PlotJuggler draw is one the node
publishes, and the PlotJuggler layout is the one its generator writes, subscribed to every topic it draws (opening it
starts the stream: a topic it draws but does not subscribe to stays empty)."""

import json
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
ROS_TOPICS = {"/tf", "/tf_static", "/rosout"}


def published() -> set[str]:
    """The node's topics, from its source: every create_publisher of a `strataslam/...` topic."""
    source = (PKG / "src" / "strataslam_node.cpp").read_text()
    topics = {"/" + t for t in re.findall(r'create_publisher<[^;]*?>\(\s*"(strataslam/[^"]+)"', source)}
    assert {"/strataslam/map_cloud", "/strataslam/markers", "/strataslam/robot", "/strataslam/top_view"} <= topics
    return topics


def test_the_plotjuggler_layout_is_its_generators() -> None:
    out = subprocess.run([sys.executable, str(PKG / "scripts" / "make_pj4_layout.py"), "/dev/stdout"],
                         capture_output=True, text=True, check=True).stdout
    assert out == (PKG / "config" / "strataslam.pj4.xml").read_text()


def test_the_plotjuggler_layout_subscribes_to_what_it_draws_and_the_node_publishes_it() -> None:
    root = ET.parse(PKG / "config" / "strataslam.pj4.xml").getroot()
    drawn = {e.get("topic_name") for e in root.iter() if e.tag in ("layer", "config_topic")}
    drawn |= {e.get("topic") for e in root.iter() if e.tag in ("curve", "topic")}
    assert drawn >= {"/strataslam/map_cloud", "/strataslam/markers", "/strataslam/top_view", "/strataslam/robot",
                     "/strataslam/scan", "/strataslam/level", "/strataslam/imu", "/rosout", "/tf"}
    (plugin,) = list(root.iter("plugin"))
    assert plugin.get("ID") == "ROS 2 Topic Subscriber"
    subscribed = set(json.loads(plugin.text or "")["selected_topics"])
    assert drawn <= subscribed, drawn - subscribed
    assert subscribed <= published() | ROS_TOPICS, subscribed - published() - ROS_TOPICS
    # Bound to that stream, which the layout starts: every layer and curve names it.
    sources = {e.get("dataset_source") for e in root.iter() if e.tag in ("layer", "config_topic", "curve")}
    assert sources == {"[stream] ROS 2 Topic Subscriber"}
    assert root.get("binding") == "source"
    # The level line: a series per floor (the first ten, in their colours), the transition and the barometer
    # (strataslam_msgs/LevelLine); the IMU: sensor_msgs/Imu's two vectors.
    msg = (PKG.parent / "strataslam_msgs" / "msg" / "LevelLine.msg").read_text()
    assert "float64[] floors" in msg and "float64 transition" in msg and "float64 barometer" in msg
    level = {e.get("field") for e in root.iter("curve") if e.get("topic") == "/strataslam/level"}
    assert level == {f"floors[{k}]" for k in range(10)} | {"transition", "barometer"}, level
    imu = {e.get("field") for e in root.iter("curve") if e.get("topic") == "/strataslam/imu"}
    assert imu == {f"{v}/{a}" for v in ("linear_acceleration", "angular_velocity") for a in "xyz"}
    # The building in its floors' colours (the cloud's rgb).
    clouds = [e for e in root.iter("pointcloud") if e.get("color_type") == "rgb"]
    assert clouds and {c.get("color_field") for c in clouds} == {"rgb"}


def test_the_rviz_configuration_draws_only_topics_the_node_publishes() -> None:
    config = yaml.safe_load((PKG / "config" / "strataslam.rviz").read_text())
    topics = set()

    def walk(displays: list) -> None:  # type: ignore[type-arg]
        for d in displays:
            if "Topic" in d:
                topics.add(d["Topic"]["Value"])
            walk(d.get("Displays", []))

    walk(config["Visualization Manager"]["Displays"])
    assert topics >= {"/strataslam/map_cloud", "/strataslam/map_cloud_camera", "/strataslam/markers", "/strataslam/robot",
                      "/strataslam/top_view"}
    assert topics <= published(), topics - published()
    views = {v["Name"]: v["Class"] for v in config["Visualization Manager"]["Views"]["Saved"]}
    assert views == {"3D": "rviz_default_plugins/Orbit", "Top": "rviz_default_plugins/TopDownOrtho"}
