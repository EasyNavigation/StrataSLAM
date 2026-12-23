"""ros2 launch strataslam_ros strataslam.launch.py profile:=profile.yaml [mode:=map] [features_topic:=...] [vocabulary:=...]
                                                   [bag:=...] [viewer:=true] [rviz:=true] [wait_for_viewer:=true]
                                                   [namespace:=robot1] [use_sim_time:=true]

The profile is validated with the core's own code (pybind11) before any node starts: every error is
printed as `config error: <path>: <message>` and the launch is aborted.
"""

import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

from strataslam_ros import validate_profile

VIEWER_ONLY = 3  # exit code of the viewer when the user closed only the viewer (strataslam_ros.viewer.VIEWER_ONLY)


def ends_on_slam_exit(viewer_running: bool) -> bool:
    """When the SLAM ends (a bag processed, a node that could not start), the launch ends with it, unless the viewer is
    still open: then the window stays, to look at the result, until it is closed or Ctrl+C is pressed."""
    return not viewer_running


def ends_on_viewer_exit(returncode: int | None) -> bool:
    """When the viewer ends, the launch ends (the window was closed after the SLAM, or "stop the SLAM" was chosen),
    unless the user closed only the viewer and the SLAM goes on."""
    return returncode != VIEWER_ONLY


def ends_on_rviz_exit(slam_running: bool, viewer_running: bool) -> bool:
    """When RViz2 is closed, the launch ends only if the SLAM has ended and the live view is not open: closing RViz2
    while the SLAM runs leaves the SLAM running (Ctrl+C stops it and saves the map)."""
    return not slam_running and not viewer_running


def rviz_exit_handler(running: dict):
    """What the launch does when RViz2 exits (ends_on_rviz_exit); nothing when the launch is already ending."""

    def on_exit(event, context):  # type: ignore[no-untyped-def]
        running["rviz"] = False
        if context.is_shutdown:
            return None
        if ends_on_rviz_exit(running["slam"], running["value"]):
            return [EmitEvent(event=Shutdown(reason="RViz2 closed"))]
        return [LogInfo(msg="RViz2 was closed; the SLAM goes on (Ctrl+C stops it and saves the map)")]

    return on_exit


def container_exit_handler(viewer_running: dict):
    """What the launch does when the SLAM container exits: end with it, or wait for the viewer (ends_on_slam_exit).
    Nothing when the launch is already ending (Ctrl+C, or a parent launch that includes this one emitted Shutdown):
    a second Shutdown would make launch_ros shut its ROS adapter down twice, and `ros2 launch` would end with
    "Cannot shutdown a ROS adapter that is not running" and exit code 1."""

    def on_exit(event, context):  # type: ignore[no-untyped-def]
        viewer_running["slam"] = False
        if context.is_shutdown:
            return None
        if ends_on_slam_exit(viewer_running["value"] or viewer_running.get("rviz", False)):
            return [EmitEvent(event=Shutdown(reason="strataslam container exited"))]
        return [LogInfo(msg="the SLAM has ended: close the viewer window, or press Ctrl+C, to end")]

    return on_exit


def viewer_exit_handler(viewer_running: dict):
    """What the launch does when the viewer exits (ends_on_viewer_exit); nothing when the launch is already ending,
    whose signal ended the viewer (see container_exit_handler)."""

    def on_exit(event, context):  # type: ignore[no-untyped-def]
        viewer_running["value"] = False
        if context.is_shutdown:
            return None
        if ends_on_viewer_exit(event.returncode):
            return [EmitEvent(event=Shutdown(reason="viewer closed"))]
        return [LogInfo(msg="the viewer was closed; the SLAM goes on (Ctrl+C stops it and saves the map)")]

    return on_exit


def _launch_setup(context, *args, **kwargs):
    profile = os.path.expanduser(LaunchConfiguration("profile").perform(context))
    errors, warnings = validate_profile(profile)
    for w in warnings:
        print(w, file=sys.stderr)
    if errors:
        for e in errors:
            print(e, file=sys.stderr)
        # Abort before starting any node.
        # The errors are printed once, above; the exception only says that the launch stops (audit AUD-093).
        raise RuntimeError(f"invalid profile {profile}: {len(errors)} error(s), listed above; nothing was started")
    mode = LaunchConfiguration("mode").perform(context)
    if mode != "map":
        raise RuntimeError(f"unknown mode '{mode}' (only 'map' is available)")
    params = {
        "profile": profile,
        "vocabulary": LaunchConfiguration("vocabulary").perform(context),
        "features_topic": LaunchConfiguration("features_topic").perform(context),
        "bag": os.path.expanduser(LaunchConfiguration("bag").perform(context)),
    }
    # A bag played with `ros2 bag play --clock`: the node and the viewer run on its /clock, like every other node
    # playing along (a robot_localization filter). With bag:= the node reads the bag itself and no /clock comes.
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() in ("true", "1", "yes")
    if use_sim_time and params["bag"]:
        raise RuntimeError("use_sim_time:=true is for a bag played with `ros2 bag play --clock`; bag:= reads the bag "
                           "itself, in its own time: drop one of the two")
    params["use_sim_time"] = use_sim_time
    namespace = LaunchConfiguration("namespace").perform(context).strip("/")
    log_level = LaunchConfiguration("log_level").perform(context).lower()
    if log_level not in ("debug", "info", "warn", "error", "fatal"):
        raise RuntimeError(f"log_level:={log_level}: use debug, info, warn, error or fatal")
    # The level of the node, not of the container: its logger is named after the node, under its namespace.
    node_logger = ".".join(namespace.split("/") + ["strataslam_node"]) if namespace else "strataslam_node"
    actions = []
    if LaunchConfiguration("viewer").perform(context).lower() in ("true", "1", "yes"):
        try:
            import rerun  # noqa: F401  (checked here, so a missing Rerun stops the launch with its fix)
        except ImportError as e:  # not installed, or a dependency that does not load (pyarrow built for numpy 2)
            raise RuntimeError(f"viewer:=true needs Rerun ({e}): pip install \"rerun-sdk[numpy1]==0.45.0\" "
                               "(the extra brings a pyarrow that loads with the numpy 1.x of ROS 2 Jazzy)") from None
        # A bag starts once the viewer listens (so it sees every pose), and the floor cloud is sent every second.
        params.update({"wait_for_viewer_s": 30.0, "cloud_period_s": 1.0})
        viewer = Node(package="strataslam_ros", executable="strataslam_viewer", namespace=namespace, output="screen",
                      parameters=[{"use_sim_time": use_sim_time}])
        actions.append(viewer)
    else:
        viewer = None
    rviz = None
    if LaunchConfiguration("rviz").perform(context).lower() in ("true", "1", "yes"):
        # RViz2 with the package's configuration: the building, the paths and transitions, the robot. A bag starts
        # once it listens, as with the live view.
        config = Path(get_package_share_directory("strataslam_ros")) / "config" / "strataslam.rviz"
        params.update({"wait_for_viewer_s": 30.0, "cloud_period_s": 1.0})
        rviz = Node(package="rviz2", executable="rviz2", namespace=namespace, output="log",
                    arguments=["-d", str(config)], parameters=[{"use_sim_time": use_sim_time}])
        actions.append(rviz)
    if LaunchConfiguration("wait_for_viewer").perform(context).lower() in ("true", "1", "yes"):
        # A viewer started apart (PlotJuggler with the package's layout, Foxglove): a bag starts once it listens.
        params.update({"wait_for_viewer_s": 60.0, "cloud_period_s": 1.0})
    container = ComposableNodeContainer(
        # The node is loaded into the container through a service named after the container: a name of
        # its own per launch, so that two launches never load their nodes into each other's container.
        name=f"strataslam_container_{os.getpid()}",
        namespace=namespace,
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[
            ComposableNode(package="strataslam_ros", plugin="strataslam_ros::StrataslamNode", name="strataslam_node",
                           namespace=namespace, parameters=[params])
        ],
        output="screen",
        arguments=["--ros-args", "--log-level", f"{node_logger}:={log_level}"],
        # Ctrl+C saves the map, and then what goes beside it: three floors 100 m long take a minute for the grids and the
        # traversability on a desktop, several on a robot's computer. The 5 s that launch waits before a SIGTERM, which
        # ends the node at once, would leave them out without a word.
        sigterm_timeout="600",
        sigkill_timeout="60",
    )
    # The launch ends with its container, whatever ended it (a bag processed, a node that could not start or
    # refused to run as a duplicate). Without this, a container that exits before its answer to the node load
    # reaches the launch (a race in the ROS 2 service layer) leaves `ros2 launch` waiting for that answer.
    viewer_running = {"value": viewer is not None, "rviz": rviz is not None, "slam": True}
    handlers = [RegisterEventHandler(OnProcessExit(target_action=container,
                                                   on_exit=container_exit_handler(viewer_running)))]
    if viewer is not None:
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=viewer,
                                                           on_exit=viewer_exit_handler(viewer_running))))
    if rviz is not None:
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=rviz,
                                                           on_exit=rviz_exit_handler(viewer_running))))
    return actions + [container] + handlers


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("profile", description="Path to the robot profile YAML"),
            DeclareLaunchArgument("mode", default_value="map"),
            DeclareLaunchArgument("vocabulary", default_value=""),
            DeclareLaunchArgument("bag", default_value="", description="Process this rosbag2 offline (every message, in order, no drops), save the map and exit"),
            DeclareLaunchArgument("features_topic", default_value=""),
            DeclareLaunchArgument("viewer", default_value="false", description="Live view in Rerun: 3D, top view and level line"),
            DeclareLaunchArgument("rviz", default_value="false",
                                  description="RViz2 with the package's configuration: the building, paths, transitions "
                                              "and the robot; a bag starts once it listens"),
            DeclareLaunchArgument("wait_for_viewer", default_value="false",
                                  description="A bag starts once a viewer started apart listens (up to 60 s): "
                                              "PlotJuggler with the package's layout, Foxglove"),
            DeclareLaunchArgument("namespace", default_value="",
                                  description="Namespace of the node, its topics and services (to run several in one ROS domain)"),
            DeclareLaunchArgument("use_sim_time", default_value="false",
                                  description="Run on the /clock of a bag played with `ros2 bag play --clock`"),
            DeclareLaunchArgument("log_level", default_value="info",
                                  description="Log level of the node: debug shows the traces of the STRATASLAM_DEBUG_<CHANNEL> channels"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
