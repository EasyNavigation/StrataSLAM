"""Writes the PlotJuggler 4 layout of a StrataSLAM run, strataslam_ros/config/strataslam.pj4.xml (or the path given):
one tab as the live view's, the 3D building with its paths, transitions and the robot, a top view, the level line, the
log and the camera's two images, bound to the ROS 2 Topic Subscriber so that opening it starts the stream.

    python3 strataslam_ros/scripts/make_pj4_layout.py [out.xml]
"""

import json
import sys
import uuid
from pathlib import Path

FLOOR_COLOURS = [(31, 119, 180), (255, 127, 14), (44, 160, 44), (214, 39, 40), (148, 103, 189), (140, 86, 75),
                 (227, 119, 194), (188, 189, 34), (23, 190, 207), (127, 127, 127)]
TRANSIT, SENSOR = (0, 220, 255), (255, 64, 255)  # the live view's colours: transitions, sensors and the barometer
AXES = [(214, 39, 40), (44, 160, 44), (31, 119, 180)]  # x y z
TOPICS = ["/tf", "/tf_static", "/strataslam/map_cloud", "/strataslam/markers", "/strataslam/top_view",
          "/strataslam/robot", "/strataslam/scan", "/strataslam/depth_cloud", "/strataslam/level",
          "/strataslam/imu", "/strataslam/transitions", "/rosout",
          "/strataslam/camera/keypoints_image", "/strataslam/camera/depth_used"]
SRC = 'dataset_id="1" dataset_path="pj-stream://stream" dataset_source="[stream] ROS 2 Topic Subscriber"'


def uid(name: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_URL, "strataslam/pj4/" + name))


def hexc(c) -> str:
    return "#{:02x}{:02x}{:02x}".format(*c)


def cam(state: dict) -> str:
    return json.dumps(state).replace('"', "&quot;")


def cloud(topic: str, order: int) -> str:
    return (f'<layer {SRC} display_name="{topic}" object_type="kPointCloud" order="{order}" topic_name="{topic}" '
            'visible="true"><pointcloud auto_range="true" color_choice_explicit="true" color_field="rgb" '
            'color_type="rgb" colormap="turbo" invert_lut="false" outside_range_opacity="1" '
            'outside_range_visible="true" range_max="1" range_min="0" shape="point" size_meters="0.05" '
            'size_pixels="2" solid_color="#808080"/></layer>')


def sensor(topic: str, order: int) -> str:
    """What a sensor sees right now, in the live view's colour for it (solid): drawn on the building."""
    return (f'<layer {SRC} display_name="{topic}" object_type="kPointCloud" order="{order}" topic_name="{topic}" '
            'visible="true"><pointcloud auto_range="true" color_choice_explicit="true" color_field="z" '
            'color_type="solid" colormap="turbo" invert_lut="false" outside_range_opacity="1" '
            'outside_range_visible="true" range_max="1" range_min="0" shape="point" size_meters="0.05" '
            f'size_pixels="3" solid_color="{hexc(SENSOR)}"/></layer>')


def markers(topic: str, order: int) -> str:
    return (f'<layer {SRC} display_name="{topic}" object_type="kSceneEntities" order="{order}" topic_name="{topic}" '
            'visible="true"><markers color_override="false" opacity="1" override_color="#ff0000" '
            'wireframe="false"/></layer>')


def scene(name: str, model: str, state: dict, layers: list[str]) -> str:
    body = "".join(layers)
    return (f'<DockArea id="{uid(name)}" name="{name}"><scene3d camera_model="{model}" camera_state="{cam(state)}" '
            'fixed_frame="map" fixed_frame_mode="explicit" follow_frame="" version="1">' + body +
            f'<config_topic {SRC} object_type="kFrameTransforms" topic_name="/tf"/>'
            '<scene_controls axes_visible="false" collision_opacity="0.40000001" collisions_visible="true" '
            'gizmo_opacity="1" gizmo_size_m="0.15000001" grid_divisions="10" grid_extent_m="10" grid_style="0" '
            'grid_visible="false" mesh_opacity="1" meshes_visible="true" tf_parent_lines="false"/></scene3d></DockArea>')


def image(name: str, topic: str, depth: bool) -> str:
    kind = ('layer_kind="depth"', '<scene2d_layer colormap="turbo" far_m="8" invert="false" near_m="0" opacity="1"/>') \
        if depth else ('layer_kind="image"', '<scene2d_layer rectify_enabled="false"/>')
    return (f'<DockArea id="{uid(name)}" name="{name}"><scene2d version="1"><layer {SRC} display_name="{topic}" '
            f'{kind[0]} object_type="kImage" order="0" topic_name="{topic}" visible="true">{kind[1]}</layer>'
            '<view pan_x="0" pan_y="0" rotation="0" zoom="1"/></scene2d></DockArea>')


# The level line, as the live view's: the robot's height in the series of the floor it is on, each in its floor's colour,
# in the transition's colour while it changes floor, and the barometer's (strataslam_msgs/LevelLine, from the node: a
# series a script derived would not be restored before the stream sends data).
LEVEL = [(f"floors[{k}]", f"floor {k}", c) for k, c in enumerate(FLOOR_COLOURS)] + \
    [("transition", "transition", TRANSIT), ("barometer", "barometer", SENSOR)]


def curves(topic: str, fields: list[tuple[str, str, tuple[int, int, int]]]) -> str:
    """Each field in its colour (PlotJuggler 4.2 keeps no name of its own for a curve: the legend shows its path). A
    floor not found yet has no series: its curve waits, out of the legend."""
    return "".join(f'<curve {SRC} color="{hexc(c)}" field="{f}" markers_visible="false" '
                   f'topic="{topic}" visible="true"/>' for f, n, c in fields)


def plot(name: str, title: str, topic: str, fields: list[tuple[str, str, tuple[int, int, int]]]) -> str:
    return (f'<DockArea id="{uid(name)}" name="{title}"><plot id="{uid(name + " plot")}" line_width="2.0" '
            f'mode="TimeSeries" style="Lines" title="" tracker_enabled="true">{curves(topic, fields)}</plot>'
            '</DockArea>')


level = plot("level", "Level line (z over time)", "/strataslam/level", LEVEL)
# The IMU the SLAM uses, as it came: small, one above the other (each the column's width, for its legend).
accel = plot("imu accel", "IMU acceleration (m/s2)", "/strataslam/imu",
             [(f"linear_acceleration/{a}", a.upper(), c) for a, c in zip("xyz", AXES)])
gyro = plot("imu gyro", "IMU angular velocity (rad/s)", "/strataslam/imu",
            [(f"angular_velocity/{a}", a.upper(), c) for a, c in zip("xyz", AXES)])

view3d = scene("3D: the building, its paths and transitions, the robot", "orbit",
               {"azimuth": -2.2, "elevation": 0.55, "focal": [0.0, 0.0, 0.0], "fov_y": 0.785, "ortho_scale": 5.0,
                "perspective": True, "radius": 60.0},
               [cloud("/strataslam/map_cloud", 0), sensor("/strataslam/scan", 1), sensor("/strataslam/depth_cloud", 2),
                markers("/strataslam/markers", 3), markers("/strataslam/robot", 4)])
top = scene("Top view", "top_down_ortho",
            {"azimuth": 0.0, "elevation": 0.5235987901687622, "focal": [0.0, 0.0, 0.0], "fov_y": 0.785, "ortho_scale": 5.0,
             "perspective": True, "radius": 80.0},
            [cloud("/strataslam/map_cloud", 0), sensor("/strataslam/scan", 1), sensor("/strataslam/depth_cloud", 2),
             markers("/strataslam/top_view", 3), markers("/strataslam/robot", 4)])
log = (f'<DockArea id="{uid("log")}" name="Log"><log future_rows="grey" source_filter="" category_filter="" '
       'text_filter=""><topic topic="/rosout"/></log></DockArea>')
keypoints = image("Camera: green used, orange rejected, red unmatched, cyan for loops",
                  "/strataslam/camera/keypoints_image", False)
depth = image("Depth used", "/strataslam/camera/depth_used", True)

config = json.dumps({"clamp_large_arrays": True, "max_array_size": 500, "selected_topics": TOPICS})
xml = f'''<?xml version='1.0' encoding='UTF-8'?>
<!-- PlotJuggler 4 layout of a StrataSLAM run (see docs/user/mapping.md, "Other viewers"): open it with
       plotjuggler4 -l $(ros2 pkg prefix strataslam_ros)/share/strataslam_ros/config/strataslam.pj4.xml
     in a shell with ROS 2 and StrataSLAM sourced, on the node's ROS_DOMAIN_ID. It starts the ROS 2 Topic Subscriber
     on the node's topics by itself. Written by strataslam_ros/scripts/make_pj4_layout.py: change that, not this. -->
<root binding="source" format="PlotJuggler" pj4_version="5">
  <tabbed_widget id="" name="main" parent="main_window">
    <Tab containers="1" id="{uid("tab")}" tab_name="StrataSLAM">
      <Container>
        <DockSplitter count="2" orientation="|" sizes="0.6;0.4">
          <DockSplitter count="2" orientation="-" sizes="0.72;0.28">
            {view3d}
            <DockSplitter count="3" orientation="|" sizes="0.5;0.25;0.25">
              {log}
              {keypoints}
              {depth}
            </DockSplitter>
          </DockSplitter>
          <DockSplitter count="4" orientation="-" sizes="0.28;0.36;0.18;0.18">
            {top}
            {level}
            {accel}
            {gyro}
          </DockSplitter>
        </DockSplitter>
      </Container>
    </Tab>
    <currentTabIndex index="0"/>
  </tabbed_widget>
  <data_processors/>
  <previouslyLoaded_StreamingSources>
    <streamInfo id="stream" source_name="ROS 2 Topic Subscriber">
      <plugin ID="ROS 2 Topic Subscriber" manifest_id="ros2-topic-subscriber"><![CDATA[{config}]]></plugin>
      <dataset display_offset_ns="0" timeline_order="0"/>
    </streamInfo>
  </previouslyLoaded_StreamingSources>
  <left_panel_state sources_tab="file" streaming_buffer="1800" streaming_source="ROS 2 Topic Subscriber"/>
  <curve_list_state custom_filter="" datasets_filter="" show_topics="true" show_values="false"/>
  <chrome_state left_panel_visible="false" main_splitter_sizes="300,1300"/>
  <pinned_toolboxes/>
</root>
'''
out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / "config" / "strataslam.pj4.xml"
out.write_text(xml)
