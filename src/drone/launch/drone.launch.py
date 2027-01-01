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
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _build_nodes(context):
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).strip().lower() == "true"

    allow_synthetic_stub = (
        LaunchConfiguration("allow_synthetic_stub").perform(context).strip().lower() == "true"
    )
    use_stub = allow_synthetic_stub and (not use_sim_time)

    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    is_untethered = mode in {"untethered", "detached"}

    include_tether = LaunchConfiguration("include_tether").perform(context).strip().lower()
    detachable_tether = LaunchConfiguration("detachable_tether").perform(context).strip().lower()
    tether_length_m = LaunchConfiguration("tether_length_m").perform(context)
    dangling_length_m = LaunchConfiguration("dangling_length_m").perform(context)
    tether_radius = LaunchConfiguration("tether_radius").perform(context)
    enable_autonomy = LaunchConfiguration("enable_autonomy").perform(context).strip().lower()
    enable_perception = LaunchConfiguration("enable_perception").perform(context).strip().lower()
    spawn_buoy_entity = LaunchConfiguration("spawn_buoy_entity").perform(context).strip().lower() == "true"
    buoy_entity_name = LaunchConfiguration("buoy_entity_name").perform(context)
    buoy_link_name = LaunchConfiguration("buoy_link_name").perform(context)
    drone_link_name = LaunchConfiguration("drone_link_name").perform(context)
    world_name = LaunchConfiguration("world_name").perform(context)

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

    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"),
            " ",
            PathJoinSubstitution([FindPackageShare("drone"), "urdf", "drone.urdf.xacro"]),
        ]),
        value_type=str,
    )

    buoy_rviz_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"),
            " ",
            PathJoinSubstitution([FindPackageShare("drone"), "urdf", "buoy_tether.urdf.xacro"]),
            " include_tether:=",
            include_tether,
            " tether_attached:=",
            tether_attached,
            " tether_length_m:=",
            tether_length_m,
            " dangling_length_m:=",
            dangling_length_m,
            " tether_radius:=",
            tether_radius,
        ]),
        value_type=str,
    )

    rviz_config = PathJoinSubstitution([FindPackageShare("drone"), "rviz", "drone_sim.rviz"])

    sim_param = {"use_sim_time": use_sim_time}

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description, **sim_param}],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="buoy_state_publisher",
            output="screen",
            parameters=[{"robot_description": buoy_rviz_description, **sim_param}],
            remappings=[
                ("robot_description", "/buoy/robot_description"),
                ("joint_states", "/buoy/joint_states"),
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            parameters=[sim_param],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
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
            parameters=[{
                "allow_synthetic_stub": use_stub,
                **sim_param,
            }],
            condition=IfCondition(LaunchConfiguration("enable_perception")),
        ),
        Node(
            package="drone",
            executable="sonar",
            name="sonar",
            output="screen",
            parameters=[{
                "allow_synthetic_stub": use_stub,
                **sim_param,
            }],
            condition=IfCondition(LaunchConfiguration("enable_perception")),
        ),
        Node(
            package="drone",
            executable="sensor_viewer",
            name="sensor_viewer",
            output="screen",
            parameters=[sim_param],
            condition=IfCondition(LaunchConfiguration("view_sensors")),
        ),
        Node(
            package="drone",
            executable="buoy_link_node",
            name="buoy_link_node",
            output="screen",
            parameters=[{
                "world_name": world_name,
                "buoy_entity_name": buoy_entity_name,
                "buoy_link_name": buoy_link_name,
                "drone_link_name": drone_link_name,
                "rest_length_m": float(tether_length_m),
                "publish_tf": True,
                "update_cable_visual": False,
                "enable_software_tether_wrench": False,
                **sim_param,
            }],
        ),
    ]

    if spawn_buoy_entity:
        buoy_description = Command([
            FindExecutable(name="xacro"),
            " ",
            PathJoinSubstitution([FindPackageShare("drone"), "urdf", "buoy_tether.urdf.xacro"]),
            " include_tether:=",
            include_tether,
            " tether_attached:=",
            tether_attached,
            " tether_length_m:=",
            tether_length_m,
            " dangling_length_m:=",
            dangling_length_m,
        ])
        nodes.append(
            Node(
                package="ros_gz_sim",
                executable="create",
                name="create_buoy_tether",
                output="screen",
                arguments=[
                    "-world", world_name,
                    "-name", buoy_entity_name,
                    "-string", buoy_description,
                    "-x", "-0.12",
                    "-y", "0.0",
                    "-z", "0.0",
                ],
            )
        )

    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("mode", default_value="tethered"),
        DeclareLaunchArgument("include_tether", default_value="true"),
        DeclareLaunchArgument("detachable_tether", default_value="true"),
        DeclareLaunchArgument("tether_attached", default_value="auto"),
        DeclareLaunchArgument("tether_length_m", default_value="1.335"),
        DeclareLaunchArgument("dangling_length_m", default_value="1.0"),
        DeclareLaunchArgument("tether_radius", default_value="0.018"),
        DeclareLaunchArgument("initial_tether_state", default_value="AUTO"),
        DeclareLaunchArgument("power_source", default_value="AUTO"),
        DeclareLaunchArgument("enable_autonomy", default_value="true"),
        DeclareLaunchArgument("enable_perception", default_value="true"),
        DeclareLaunchArgument("allow_synthetic_stub", default_value="false"),
        DeclareLaunchArgument("view_sensors", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("spawn_buoy_entity", default_value="false"),
        DeclareLaunchArgument("buoy_entity_name", default_value="buoy_tether"),
        DeclareLaunchArgument("buoy_link_name", default_value="buoy_tether::buoy_link"),
        DeclareLaunchArgument("drone_link_name", default_value="drone::base_link"),
        DeclareLaunchArgument("world_name", default_value="default"),
        OpaqueFunction(function=_build_nodes),
    ])
