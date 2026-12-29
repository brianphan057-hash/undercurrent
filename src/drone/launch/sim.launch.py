import sys
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


_RELAY_SCRIPT = """
import os
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityWrench


class WrenchRelay(Node):
    def __init__(self) -> None:
        super().__init__("wrench_stamped_to_wrench")
        self.target_name = os.environ.get("GZ_WRENCH_TARGET_NAME", "base_link")
        self.target_type = int(
            os.environ.get("GZ_WRENCH_TARGET_TYPE", str(getattr(Entity, "LINK", 3)))
        )
        self.topic_name = os.environ.get("GZ_WRENCH_TOPIC", "/world/default/wrench")
        self.pub = self.create_publisher(EntityWrench, self.topic_name, 10)
        self.sub = self.create_subscription(
            WrenchStamped,
            "/flight_controller/cmd_wrench_stamped",
            self._cb,
            10,
        )

    def _cb(self, msg: WrenchStamped) -> None:
        out = EntityWrench()
        out.entity.name = self.target_name
        out.entity.type = self.target_type
        out.wrench = msg.wrench
        self.pub.publish(out)


def main() -> None:
    rclpy.init()
    node = WrenchRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
""".strip()


def _build_sim_actions(context):
    pkg_share = FindPackageShare("drone")

    mode = LaunchConfiguration("mode")
    world_name = LaunchConfiguration("world_name").perform(context)
    entity_name = LaunchConfiguration("entity_name")
    spawn_delay = LaunchConfiguration("spawn_delay")
    wrench_target_name = LaunchConfiguration("wrench_target_name").perform(context)
    wrench_target_type = LaunchConfiguration("wrench_target_type").perform(context)

    world_path = PathJoinSubstitution([pkg_share, "worlds", "tank_test.sdf"])
    bridge_config = PathJoinSubstitution([pkg_share, "config", "gz_bridge.yaml"])
    drone_launch = PathJoinSubstitution([pkg_share, "launch", "drone.launch.py"])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare("ros_gz_sim"),
            "/launch/gz_sim.launch.py",
        ]),
        launch_arguments={
            "gz_args": ["-r ", world_path],
        }.items(),
    )

    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(drone_launch),
        launch_arguments={
            "use_sim_time": "true",
            "mode": mode,
        }.items(),
    )

    spawn_rov_node = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-world", world_name,
            "-name", entity_name,
            "-topic", "robot_description",
            "-z", "0.5",
        ],
    )

    spawn_rov = TimerAction(
        period=spawn_delay,
        actions=[spawn_rov_node],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        arguments=[
            "--ros-args",
            "-p",
            ["config_file:=", bridge_config],
        ],
        parameters=[{"use_sim_time": True}],
    )

    wrench_relay = ExecuteProcess(
        cmd=[sys.executable, "-c", _RELAY_SCRIPT],
        name="wrench_stamped_to_wrench",
        output="screen",
        additional_env={
            "GZ_WRENCH_TARGET_NAME": wrench_target_name,
            "GZ_WRENCH_TARGET_TYPE": wrench_target_type,
            "GZ_WRENCH_TOPIC": f"/world/{world_name}/wrench",
        },
    )

    return [
        gz_sim,
        stack,
        spawn_rov,
        bridge,
        wrench_relay,
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="tethered"),
        DeclareLaunchArgument("world_name", default_value="default"),
        DeclareLaunchArgument("entity_name", default_value="drone"),
        DeclareLaunchArgument("spawn_delay", default_value="4.0"),
        DeclareLaunchArgument("wrench_target_name", default_value="base_link"),
        DeclareLaunchArgument("wrench_target_type", default_value="3"),
        OpaqueFunction(function=_build_sim_actions),
    ])