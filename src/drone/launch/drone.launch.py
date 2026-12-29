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
    use_sim_time_str = LaunchConfiguration("use_sim_time").perform(context).strip().lower()
    use_sim_time = use_sim_time_str == "true"

    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    is_untethered = mode in {"untethered", "detached"}

    include_tether = LaunchConfiguration("include_tether").perform(context).strip().lower()
    detachable_tether = LaunchConfiguration("detachable_tether").perform(context).strip().lower()
    tether_length_m = LaunchConfiguration("tether_length_m").perform(context)
    enable_autonomy = LaunchConfiguration("enable_autonomy").perform(context).strip().lower()
    enable_perception = LaunchConfiguration("enable_perception").perform(context).strip().lower()

    tether_attached_raw = LaunchConfiguration("tether_attached").perform(context).strip().lower()
    tether_attached = (
        "false" if is_untethered else "true"
    ) if tether_attached_raw == "auto" else tether_attached_raw

    initial_state_raw = LaunchConfiguration("initial_tether_state").perform(context).strip().upper()
    initial_tether_state = (
        "DETACHED" if is_untethered else "ATTACHED"
    ) if initial_state_raw == "AUTO" else initial_state_raw

    power_source_raw = LaunchConfiguration("power_source").perform(context).strip().upper()
    power_source = (
        "BACKUP_BATTERY" if is_untethered else "TETHER"
    ) if power_source_raw == "AUTO" else power_source_raw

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

    sim_param = {"use_sim_time": use_sim_time}

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description, **sim_param}],
        ),
        Node(
            package="drone",
            executable="tether_latch",
            name="tether_latch",
            output="screen",
            parameters=[{
                "detachable_tether": detachable_tether == "true",
                "initial_tether_state": initial_tether_state,
                **sim_param,
            }],
            condition=IfCondition(LaunchConfiguration("include_tether")),
        ),
        Node(
            package="drone",
            executable="sensors",
            name="sensors",
            output="screen",
            parameters=[{"power_source": power_source, **sim_param}],
        ),
        Node(
            package="drone",
            executable="thermal_monitoring",
            name="thermal_monitoring",
            output="screen",
            parameters=[sim_param],
        ),
        Node(
            package="drone",
            executable="flight_controller",
            name="flight_controller_bridge",
            output="screen",
            parameters=[sim_param],
            remappings=[
                ("cmd_wrench", "/flight_controller/cmd_wrench_stamped"),
            ],
        ),
        Node(
            package="drone",
            executable="thrusters",
            name="thrusters",
            output="screen",
            parameters=[sim_param],
        ),
        Node(
            package="drone",
            executable="autonomy_node",
            name="autonomy_node",
            output="screen",
            parameters=[sim_param],
            condition=IfCondition(LaunchConfiguration("enable_autonomy")),
        ),
        Node(
            package="drone",
            executable="camera",
            name="camera",
            output="screen",
            parameters=[sim_param],
            condition=IfCondition(LaunchConfiguration("enable_perception")),
        ),
        Node(
            package="drone",
            executable="sonar",
            name="sonar",
            output="screen",
            parameters=[sim_param],
            condition=IfCondition(LaunchConfiguration("enable_perception")),
        ),
        Node(
            package="drone",
            executable="buoy_link_node",
            name="buoy_link_node",
            output="screen",
            parameters=[sim_param],
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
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