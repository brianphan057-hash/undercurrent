from sys import executable

from humanfriendly.terminal import output
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _build_nodes(context):
    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    is_untethered = mode in {"untethered", "detached"}

    include_tether = LaunchConfiguration("include_tether").perform(context).strip().lower()
    detachable_tether = LaunchConfiguration("detachable_tether").perform(context).strip().lower()
    tether_length_m = LaunchConfiguration("tether_length_m").perform(context)
    enable_autonomy = LaunchConfiguration("enable_autonomy").perform(context).strip().lower()
    enable_perception = LaunchConfiguration("enable_perception").perform(context).strip().lower()

    # Explicit overrides still win if provided; otherwise derive from mode.
    tether_attached_raw = LaunchConfiguration("tether_attached").perform(context).strip().lower()
    if tether_attached_raw == "auto":
        tether_attached = "false" if is_untethered else "true"
    else:
        tether_attached = tether_attached_raw

    initial_state_raw = LaunchConfiguration("initial_tether_state").perform(context).strip().upper()
    if initial_state_raw == "AUTO":
        initial_tether_state = "DETACHED" if is_untethered else "ATTACHED"
    else:
        initial_tether_state = initial_state_raw

    power_source_raw = LaunchConfiguration("power_source").perform(context).strip().upper()
    if power_source_raw == "AUTO":
        power_source = "BACKUP_BATTERY" if is_untethered else "TETHER"
    else:
        power_source = power_source_raw

    robot_description = Command([
        FindExecutable(name="xacro"),
        " ",
        PathJoinSubstitution([FindPackageShare("drone"), "urdf", "tether_surface.xacro"]),
        " include_tether:=",
        include_tether,
        " tether_attached:=",
        tether_attached,
        " tether_length_m:=",
        tether_length_m,
    ])

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="drone",
            executable="tether_latch",
            name="tether_latch",
            output="screen",
            parameters=[{
                "detachable_tether": detachable_tether == "true",
                "initial_tether_state": initial_tether_state,
            }],
            condition=IfCondition(LaunchConfiguration("include_tether")),
        ),
        Node(
            package="drone",
            executable="sensors",
            name="sensors",
            output="screen",
            parameters=[{"power_source": power_source}],
        ),
        Node(
            package="drone",
            executable="thermal_monitoring",
            name="thermal_monitoring",
            output="screen",
        ),
        Node(
            package="drone",
            executable="flight_controller",
            name="flight_controller_bridge",
            output="screen",
        ),
        Node(
            package="drone",
            executable="thrusters",
            name="thrusters",
            output="screen",
        ),
        Node(
            package="drone",
            executable="autonomy_node",
            name="autonomy_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("enable_autonomy")),
        ),
        Node(
            package="drone",
            executable="camera",
            name="camera",
            output="screen",
            condition=IfCondition(LaunchConfiguration("enable_perception")),
        ),
        Node(
            package="drone",
            executable="sonar",
            name="sonar",
            output="screen",
            condition=IfCondition(LaunchConfiguration("enable_perception")),
        ),
        Node(
            package="drone",
            executable="buoy_link_node",
            name="buoy_link_node",
            output="screen",
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="tethered"),
        DeclareLaunchArgument("include_tether", default_value="true"),
        DeclareLaunchArgument("detachable_tether", default_value="true"),
        DeclareLaunchArgument("tether_attached", default_value="auto"),
        DeclareLaunchArgument("tether_length_m", default_value="1.5"),
        DeclareLaunchArgument("initial_tether_state", default_value="AUTO"),
        DeclareLaunchArgument("power_source", default_value="AUTO"),
        DeclareLaunchArgument("enable_autonomy", default_value="true"),
        DeclareLaunchArgument("enable_perception", default_value="true"),
        OpaqueFunction(function=_build_nodes),
    ])