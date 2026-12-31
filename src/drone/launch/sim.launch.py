import os
import subprocess
import sys
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


_RELAY_SCRIPT = """
import os
import re
import subprocess
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityWrench


class WrenchRelay(Node):
    def __init__(self) -> None:
        super().__init__("wrench_stamped_to_wrench")
        self.target_name = os.environ.get("GZ_WRENCH_TARGET_NAME", "drone::base_link")
        self.target_entity = os.environ.get("GZ_WRENCH_TARGET_ENTITY", "drone")
        self.target_type = int(
            os.environ.get("GZ_WRENCH_TARGET_TYPE", str(getattr(Entity, "LINK", 3)))
        )
        self.topic_name = os.environ.get("GZ_WRENCH_TOPIC", "/world/default/wrench")
        self.world_name = os.environ.get("GZ_WORLD_NAME", "default")
        self._resolved_id = None

        self.pub = self.create_publisher(EntityWrench, self.topic_name, 10)
        self.sub = self.create_subscription(
            WrenchStamped,
            "/flight_controller/cmd_wrench_stamped",
            self._cb,
            10,
        )
        self.create_timer(1.0, self._refresh_entity_id)

    def _refresh_entity_id(self) -> None:
        if self._resolved_id is not None:
            return
        try:
            out = subprocess.check_output(
                ["gz", "topic", "-e", "-t", f"/world/{self.world_name}/dynamic_pose/info", "-n", "1"],
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=1.5,
            )
        except Exception:
            return
        cur_name = None
        for line in out.splitlines():
            s = line.strip()
            m_name = re.match(r'^name:\\s*"([^"]+)"', s)
            if m_name:
                cur_name = m_name.group(1)
                continue
            m_id = re.match(r'^id:\\s*(\\d+)', s)
            if m_id and cur_name == self.target_entity:
                self._resolved_id = int(m_id.group(1))
                break

    def _cb(self, msg: WrenchStamped) -> None:
        out = EntityWrench()
        if self._resolved_id is not None:
            out.entity.id = self._resolved_id
            out.entity.type = Entity.MODEL
        else:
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


_POSE_RELAY_SCRIPT = """
import os
import re
import subprocess
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class GzPoseRelay(Node):
    def __init__(self) -> None:
        super().__init__("gz_pose_relay")
        world = os.environ.get("GZ_WORLD_NAME", "default")
        self.topic = f"/world/{world}/dynamic_pose/info"
        self.pub = self.create_publisher(TFMessage, "/tether/poses", 20)
        self.proc = subprocess.Popen(
            ["gz", "topic", "-e", "-t", self.topic],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
        )
        self._block_stack = []
        self._cur = None
        self.create_timer(0.04, self._read_stream)

    def _flush_cur(self, transforms, now) -> None:
        if not self._cur or not self._cur.get("name"):
            return
        tf = TransformStamped()
        tf.header.stamp = now
        gz_id = self._cur.get("id")
        tf.header.frame_id = f"gz_id:{gz_id}" if gz_id is not None else "world"
        tf.child_frame_id = self._cur["name"]
        tf.transform.translation.x = self._cur.get("x", 0.0)
        tf.transform.translation.y = self._cur.get("y", 0.0)
        tf.transform.translation.z = self._cur.get("z", 0.0)
        tf.transform.rotation.x = self._cur.get("qx", 0.0)
        tf.transform.rotation.y = self._cur.get("qy", 0.0)
        tf.transform.rotation.z = self._cur.get("qz", 0.0)
        tf.transform.rotation.w = self._cur.get("qw", 1.0)
        transforms.append(tf)
        self._cur = None

    def _read_stream(self) -> None:
        if not self.proc or not self.proc.stdout:
            return
        transforms = []
        now = self.get_clock().now().to_msg()
        for _ in range(800):
            line = self.proc.stdout.readline()
            if not line:
                break
            s = line.strip()
            if s.endswith("{"):
                block_name = s.split("{", 1)[0].strip()
                self._block_stack.append(block_name)
                if len(self._block_stack) == 1 and block_name == "pose":
                    self._flush_cur(transforms, now)
                    self._cur = {
                        "x": 0.0, "y": 0.0, "z": 0.0,
                        "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0,
                    }
                continue
            if s == "}":
                if self._block_stack:
                    popped = self._block_stack.pop()
                    if popped == "pose" and len(self._block_stack) == 0:
                        self._flush_cur(transforms, now)
                continue
            if self._cur is None:
                continue
            depth = len(self._block_stack)
            if depth == 1:
                m_name = re.match(r'^name:\\s*"([^"]+)"', s)
                if m_name:
                    self._cur["name"] = m_name.group(1)
                    continue
                m_id = re.match(r'^id:\\s*(\\d+)', s)
                if m_id:
                    self._cur["id"] = int(m_id.group(1))
                    continue
            elif depth == 2 and self._block_stack[-1] == "position":
                for axis in ("x", "y", "z"):
                    m_val = re.match(rf'^{axis}:\\s*([+-]?\\d+(?:\\.\\d+)?(?:[eE][+-]?\\d+)?)', s)
                    if m_val:
                        self._cur[axis] = float(m_val.group(1))
            elif depth == 2 and self._block_stack[-1] == "orientation":
                for axis, key in (("x", "qx"), ("y", "qy"), ("z", "qz"), ("w", "qw")):
                    m_val = re.match(rf'^{axis}:\\s*([+-]?\\d+(?:\\.\\d+)?(?:[eE][+-]?\\d+)?)', s)
                    if m_val:
                        self._cur[key] = float(m_val.group(1))
        if transforms:
            msg = TFMessage()
            msg.transforms = transforms
            self.pub.publish(msg)

    def destroy_node(self) -> bool:
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = GzPoseRelay()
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
    pkg_share_dir = get_package_share_directory("drone")

    mode_str = LaunchConfiguration("mode").perform(context).strip().lower()
    is_untethered = mode_str in {"untethered", "detached"}
    tether_attached = "false" if is_untethered else "true"
    include_tether = "true"

    mode = LaunchConfiguration("mode")
    world_name = LaunchConfiguration("world_name").perform(context)
    entity_name = LaunchConfiguration("entity_name")
    entity_name_str = entity_name.perform(context)
    buoy_name = LaunchConfiguration("buoy_entity_name")
    buoy_name_str = buoy_name.perform(context)
    buoy_link_name = LaunchConfiguration("buoy_link_name")
    drone_link_name = LaunchConfiguration("drone_link_name")
    spawn_delay = float(LaunchConfiguration("spawn_delay").perform(context))
    tether_length_m = LaunchConfiguration("tether_length_m").perform(context)
    dangling_length_m = LaunchConfiguration("dangling_length_m").perform(context)
    tether_radius = LaunchConfiguration("tether_radius").perform(context)
    wrench_target_name = LaunchConfiguration("wrench_target_name").perform(context)
    wrench_target_type = LaunchConfiguration("wrench_target_type").perform(context)

    world_path = os.path.join(pkg_share_dir, "worlds", "tank_test.sdf")
    bridge_config = PathJoinSubstitution([pkg_share, "config", "gz_bridge.yaml"])
    drone_launch = PathJoinSubstitution([pkg_share, "launch", "drone.launch.py"])
    buoy_xacro = os.path.join(pkg_share_dir, "urdf", "buoy_tether.urdf.xacro")

    if not os.path.isfile(world_path):
        raise FileNotFoundError(f"Missing installed world file: {world_path}")
    if not os.path.isfile(buoy_xacro):
        raise FileNotFoundError(f"Missing installed xacro file: {buoy_xacro}")

    headless = LaunchConfiguration("headless").perform(context).strip().lower() == "true"
    gz_verbosity = LaunchConfiguration("gz_verbosity").perform(context).strip()

    gz_server = ExecuteProcess(
        cmd=["gz", "sim", "-s", "-r", "-v", gz_verbosity, world_path],
        name="gz_server",
        output="screen",
    )

    gz_server_exit_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=gz_server,
            on_exit=[Shutdown(reason="Gazebo server exited")],
        )
    )

    gui_env = {"QT_QPA_PLATFORM": os.environ.get("QT_QPA_PLATFORM", "xcb")}
    gz_gui = ExecuteProcess(
        cmd=["gz", "sim", "-g", "-v", gz_verbosity],
        name="gz_gui",
        output="screen",
        additional_env=gui_env,
    )
    delayed_gz_gui = TimerAction(period=1.5, actions=[gz_gui])

    view_sensors_raw = LaunchConfiguration("view_sensors").perform(context).strip().lower()
    view_sensors = (
        ("false" if headless else "true")
        if view_sensors_raw == "auto"
        else view_sensors_raw
    )

    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(drone_launch),
        launch_arguments={
            "use_sim_time": "true",
            "mode": mode,
            "world_name": world_name,
            "buoy_entity_name": buoy_name,
            "buoy_link_name": buoy_link_name,
            "drone_link_name": drone_link_name,
            "tether_length_m": tether_length_m,
            "spawn_buoy_entity": "false",
            "view_sensors": view_sensors,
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
            "-x", "0.0",
            "-y", "0.0",
            "-z", "-1.5",
        ],
    )

    spawn_rov = TimerAction(period=spawn_delay, actions=[spawn_rov_node])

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
            "GZ_WRENCH_TARGET_ENTITY": entity_name_str,
            "GZ_WRENCH_TARGET_TYPE": wrench_target_type,
            "GZ_WRENCH_TOPIC": f"/world/{world_name}/wrench",
            "GZ_WORLD_NAME": world_name,
        },
    )

    pose_relay = ExecuteProcess(
        cmd=[sys.executable, "-c", _POSE_RELAY_SCRIPT],
        name="gz_pose_relay",
        output="screen",
        additional_env={"GZ_WORLD_NAME": world_name},
    )

    delayed_relays = TimerAction(
        period=spawn_delay + 4.0,
        actions=[wrench_relay, pose_relay],
    )

    actions = [
        gz_server,
        gz_server_exit_handler,
        stack,
        spawn_rov,
        bridge,
        delayed_relays,
    ]
    if not headless:
        actions.insert(2, delayed_gz_gui)

    buoy_urdf_path = os.path.join(tempfile.gettempdir(), f"{buoy_name_str}_{mode_str}.urdf")
    xacro_cmd = [
        "xacro",
        buoy_xacro,
        f"include_tether:={include_tether}",
        f"tether_attached:={tether_attached}",
        f"tether_length_m:={tether_length_m}",
        f"dangling_length_m:={dangling_length_m}",
        f"tether_radius:={tether_radius}",
        f"drone_model_name:={entity_name_str}",
    ]
    try:
        proc = subprocess.run(
            xacro_cmd,
            check=True,
            capture_output=True,
            text=True,
        )
    except subprocess.CalledProcessError as exc:
        raise RuntimeError(
            f"xacro failed for {buoy_name_str} ({exc.returncode}): {exc.stderr}"
        ) from exc

    with open(buoy_urdf_path, "w", encoding="utf-8") as handle:
        handle.write(proc.stdout)
    print(f"[sim.launch.py] Wrote buoy URDF to {buoy_urdf_path} ({len(proc.stdout)} bytes)")

    buoy_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="buoy_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": ParameterValue(proc.stdout, value_type=str),
            "use_sim_time": True,
        }],
        remappings=[
            ("robot_description", "/buoy/robot_description"),
            ("joint_states", "/buoy/joint_states"),
        ],
    )
    actions.append(buoy_state_publisher)

    spawn_buoy_node = Node(
        package="ros_gz_sim",
        executable="create",
        name="create_buoy_tether",
        output="screen",
        arguments=[
            "-world", world_name,
            "-name", buoy_name,
            "-file", buoy_urdf_path,
            "-x", "-0.12",
            "-y", "0.0",
            "-z", "0.0",
        ],
    )
    spawn_buoy = TimerAction(period=spawn_delay + 1.0, actions=[spawn_buoy_node])
    actions.append(spawn_buoy)

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="tethered"),
        DeclareLaunchArgument("world_name", default_value="default"),
        DeclareLaunchArgument("entity_name", default_value="drone"),
        DeclareLaunchArgument("buoy_entity_name", default_value="buoy_tether"),
        DeclareLaunchArgument("buoy_link_name", default_value="buoy_tether::buoy_link"),
        DeclareLaunchArgument("drone_link_name", default_value="drone::base_link"),
        DeclareLaunchArgument("tether_length_m", default_value="1.335"),
        DeclareLaunchArgument("dangling_length_m", default_value="1.0"),
        DeclareLaunchArgument("tether_radius", default_value="0.018"),
        DeclareLaunchArgument("spawn_delay", default_value="4.0"),
        DeclareLaunchArgument("wrench_target_name", default_value="drone::base_link"),
        DeclareLaunchArgument("wrench_target_type", default_value="3"),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("view_sensors", default_value="auto"),
        DeclareLaunchArgument("gz_verbosity", default_value="3"),
        OpaqueFunction(function=_build_sim_actions),
    ])
