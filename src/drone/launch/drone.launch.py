
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import os
import shutil
import subprocess
import sys


def _render_xacro(xacro_path: str, allow_raw_fallback: bool = True) -> str:
    env_root = os.path.dirname(os.path.dirname(sys.executable))
    candidate_exes = [
        shutil.which("xacro"),
        os.path.join(env_root, "Scripts", "xacro.exe"),
        os.path.join(env_root, "Scripts", "xacro-script.py"),
        os.path.join(env_root, "Library", "bin", "xacro.bat"),
    ]
    for exe in candidate_exes:
        if exe and os.path.exists(exe):
            if exe.endswith(".py"):
                return subprocess.check_output([sys.executable, exe, xacro_path], text=True)
            return subprocess.check_output([exe, xacro_path], text=True)

    try:
        import xacro  # type: ignore

        doc = xacro.process_file(xacro_path)
        return doc.toxml()
    except Exception as exc:
        if allow_raw_fallback and os.path.exists(xacro_path):
            with open(xacro_path, "r", encoding="utf-8") as f:
                raw = f.read()
            if "<robot " in raw and "xacro:" not in raw:
                return raw
        raise RuntimeError(
            f"Unable to expand xacro '{xacro_path}' with '{sys.executable}' ({exc})"
        ) from exc


def _generate_nodes(context, *args, **kwargs):
    pkg_share = get_package_share_directory("drone")
    include_tether = LaunchConfiguration("include_tether").perform(context).lower() == "true"
    detachable_tether = LaunchConfiguration("detachable_tether").perform(context).lower() == "true"

    rov_xacro = os.path.join(pkg_share, "urdf", "drone.urdf.xacro")
    rov_xml = _render_xacro(rov_xacro)

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="rov_state_publisher",
            output="screen",
            parameters=[{"robot_description": ParameterValue(rov_xml, value_type=str)}],
        ),
        Node(
            package="drone",
            executable="sensors",
            name="sensors",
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
            executable="flight_controller",
            name="flight_controller",
            output="screen",
        ),
        Node(
            package="drone",
            executable="thermal_monitoring",
            name="thermal_monitoring",
            output="screen",
            parameters=[{"temp_throttle_c": 75.0}],
        ),
    ]

    if include_tether:
        tether_xacro = os.path.join(pkg_share, "urdf", "tether_surface.xacro")
        tether_xml = _render_xacro(tether_xacro)

        nodes.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                namespace="surface",
                name="tether_state_publisher",
                output="screen",
                parameters=[{
                    "robot_description": ParameterValue(tether_xml, value_type=str),
                    "frame_prefix": "surface/",
                }],
            )
        )

        if detachable_tether:
            nodes.append(
                Node(
                    package="drone",
                    executable="tether_latch",
                    name="tether_latch",
                    output="screen",
                    parameters=[{
                        "parent_frame": "tether_release_port",
                        "child_frame": "surface/tether_seg_7_link",
                        "release_duration_s": 1.0,
                        "min_battery_pct": 25.0,
                        "allow_dock_reattach": True,
                        "tf_rate_hz": 20.0,
                    }],
                )
            )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "include_tether",
            default_value="true",
            description="Publish tether and surface gateway float TF under /surface",
        ),
        DeclareLaunchArgument(
            "detachable_tether",
            default_value="true",
            description="Enable tether release/dock state machine and conditional TF coupling",
        ),
        OpaqueFunction(function=_generate_nodes),
    ])