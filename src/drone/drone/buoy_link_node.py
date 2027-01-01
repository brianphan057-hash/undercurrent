import math
import subprocess
import time
import rclpy
from geometry_msgs.msg import Point, TransformStamped, WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
try:
    from ros_gz_interfaces.msg import Entity, EntityWrench
    _HAS_GZ_INTERFACES = True
except ImportError:
    Entity = None  # type: ignore[assignment]
    EntityWrench = None  # type: ignore[assignment]
    _HAS_GZ_INTERFACES = False
from sensor_msgs.msg import Image, JointState, NavSatFix, NavSatStatus, Range
from std_msgs.msg import Bool, Float64, String
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker


def _quat_rotate(
    q: tuple[float, float, float, float],
    v: tuple[float, float, float],
) -> tuple[float, float, float]:
    qx, qy, qz, qw = q
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def _quat_from_z_axis(ux: float, uy: float, uz: float) -> tuple[float, float, float, float]:
    dot = max(-1.0, min(1.0, uz))
    if dot < -0.999999:
        return (1.0, 0.0, 0.0, 0.0)
    cx = -uy
    cy = ux
    cz = 0.0
    s = math.sqrt((1.0 + dot) * 2.0)
    inv_s = 1.0 / s
    return (cx * inv_s, cy * inv_s, cz * inv_s, 0.5 * s)


class BuoyLinkNode(Node):
    """Emits buoy GPS, relays feeds while attached, publishes cable marker, and applies wrenches."""

    def __init__(self) -> None:
        super().__init__("buoy_link")
        self.declare_parameter("gps_frame_id", "buoy_gps_link")
        self.declare_parameter("gps_timeout_s", 2.0)
        self.declare_parameter("relay_timeout_s", 1.0)
        self.declare_parameter("gps_rate_hz", 1.0)
        self.declare_parameter("attached_cov_m2", 4.0)
        self.declare_parameter("detached_est_cov_m2", 400.0)
        self.declare_parameter("stub_lat", 0.0)
        self.declare_parameter("stub_lon", 0.0)
        self.declare_parameter("stub_alt", 0.0)
        self.declare_parameter("stub_has_fix", False)

        # Tether physics & plug-to-outlet attachment parameters
        self.declare_parameter("world_name", "default")
        self.declare_parameter("cable_model_name", "tether_cable")
        self.declare_parameter("update_cable_visual", False)
        self.declare_parameter("enable_software_tether_wrench", False)
        self.declare_parameter("buoy_outlet_offset_xyz", [0.0, 0.0, -0.045])
        self.declare_parameter("drone_port_offset_xyz", [-0.12, 0.0, 0.12])
        self.declare_parameter("apply_port_torque", True)

        self.declare_parameter("pose_topic", "/tether/poses")
        self.declare_parameter("wrench_topic", "/world/default/wrench")
        self.declare_parameter("buoy_entity_name", "buoy_tether")
        self.declare_parameter("buoy_link_name", "buoy_tether::buoy_link")
        self.declare_parameter("drone_entity_name", "drone")
        self.declare_parameter("drone_link_name", "drone::base_link")
        self.declare_parameter("prefer_entity_id", True)
        self.declare_parameter("rest_length_m", 1.335)
        self.declare_parameter("spring_k", 95.0)
        self.declare_parameter("damping_c", 55.0)
        self.declare_parameter("max_tension_n", 300.0)
        self.declare_parameter("physics_rate_hz", 50.0)
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("world_frame_id", "world")
        self.declare_parameter("drone_tf_frame", "base_link")
        self.declare_parameter("buoy_tf_frame", "buoy_link")

        self._gps_frame_id = str(self.get_parameter("gps_frame_id").value)
        self._gps_timeout_s = float(self.get_parameter("gps_timeout_s").value)
        self._relay_timeout_s = float(self.get_parameter("relay_timeout_s").value)
        gps_rate_hz = max(float(self.get_parameter("gps_rate_hz").value), 0.1)
        self._attached_cov = float(self.get_parameter("attached_cov_m2").value)
        self._detached_cov = float(self.get_parameter("detached_est_cov_m2").value)
        self._stub_lat = float(self.get_parameter("stub_lat").value)
        self._stub_lon = float(self.get_parameter("stub_lon").value)
        self._stub_alt = float(self.get_parameter("stub_alt").value)
        self._stub_has_fix = bool(self.get_parameter("stub_has_fix").value)

        self._world_name = str(self.get_parameter("world_name").value)
        self._cable_model = str(self.get_parameter("cable_model_name").value)
        self._update_cable_visual = bool(self.get_parameter("update_cable_visual").value)
        self._enable_software_tether_wrench = bool(
            self.get_parameter("enable_software_tether_wrench").value
        )
        self._buoy_outlet_offset = tuple(
            float(v) for v in self.get_parameter("buoy_outlet_offset_xyz").value
        )
        self._drone_port_offset = tuple(
            float(v) for v in self.get_parameter("drone_port_offset_xyz").value
        )
        self._apply_port_torque = bool(self.get_parameter("apply_port_torque").value)

        self._pose_topic = str(self.get_parameter("pose_topic").value)
        self._wrench_topic = str(self.get_parameter("wrench_topic").value)
        self._buoy_entity = str(self.get_parameter("buoy_entity_name").value)
        self._buoy_link = str(self.get_parameter("buoy_link_name").value)
        self._drone_entity = str(self.get_parameter("drone_entity_name").value)
        self._drone_link = str(self.get_parameter("drone_link_name").value)
        self._prefer_entity_id = bool(self.get_parameter("prefer_entity_id").value)
        self._rest_length_m = float(self.get_parameter("rest_length_m").value)
        self._spring_k = float(self.get_parameter("spring_k").value)
        self._damping_c = float(self.get_parameter("damping_c").value)
        self._max_tension_n = float(self.get_parameter("max_tension_n").value)
        physics_rate_hz = max(float(self.get_parameter("physics_rate_hz").value), 10.0)
        self._publish_tf = bool(self.get_parameter("publish_tf").value)
        self._world_frame_id = str(self.get_parameter("world_frame_id").value)
        self._drone_tf_frame = str(self.get_parameter("drone_tf_frame").value)
        self._buoy_tf_frame = str(self.get_parameter("buoy_tf_frame").value)

        self.tether_state = "ATTACHED"
        self._last_gps_time = None
        self._last_relay_ok_time = None
        self._frames_relayed = 0
        self._ranges_relayed = 0
        self._last_tension_n = 0.0
        self._last_visual_update_s = 0.0
        self._scale_service_supported = True

        # entity -> (x, y, z, qx, qy, qz, qw, stamp_s)
        self._poses: dict[str, tuple[float, float, float, float, float, float, float, float]] = {}
        self._vels: dict[str, tuple[float, float, float]] = {}
        self._entity_ids: dict[str, int] = {}

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(Image, "/sensors/camera/image_raw", self._on_camera_frame, 5)
        self.create_subscription(Range, "/sensors/sonar/range_m", self._on_sonar_range, 10)
        self.create_subscription(String, "/tether/state", self._on_tether_state, latch_qos)
        self.create_subscription(TFMessage, self._pose_topic, self._on_pose_info, 20)

        self.gps_pub = self.create_publisher(NavSatFix, "/buoy/gps/fix", 10)
        self.relay_ok_pub = self.create_publisher(Bool, "/buoy/relay/active", 10)
        self.status_pub = self.create_publisher(String, "/buoy/status", latch_qos)
        self.wrench_pub = (
            self.create_publisher(EntityWrench, self._wrench_topic, 20)
            if _HAS_GZ_INTERFACES
            else None
        )
        self.tension_pub = self.create_publisher(Float64, "/tether/tension_n", 10)
        self.marker_pub = self.create_publisher(Marker, "/tether/cable_marker", 20)
        self.buoy_joint_pub = self.create_publisher(JointState, "/buoy/joint_states", 10)
        self._tf_broadcaster = TransformBroadcaster(self) if self._publish_tf else None
        self._last_tf_pub_mono = 0.0
        self._last_tank_pub_mono = 0.0

        self.create_timer(1.0 / gps_rate_hz, self._poll_buoy_gps)
        self.create_timer(0.2, self._tick_status)
        self.create_timer(1.0 / physics_rate_hz, self._tick_tether_wrench)

    def _canonical_entity(self, raw_name: str) -> str | None:
        if raw_name in (self._buoy_entity, self._buoy_link):
            return self._buoy_entity
        if raw_name in (self._drone_entity, self._drone_link):
            return self._drone_entity
        return None

    @staticmethod
    def _parse_gz_id(frame_id: str) -> int | None:
        if frame_id.startswith("gz_id:"):
            try:
                val = int(frame_id.split(":", 1)[1])
                return val if val > 0 else None
            except ValueError:
                return None
        return None

    def _on_tether_state(self, msg: String) -> None:
        state = msg.data.strip().upper() or "ATTACHED"
        if state != self.tether_state:
            self.tether_state = state
            if self.tether_state == "DETACHED":
                self._last_relay_ok_time = None
                self._last_tension_n = 0.0

    def _relay_enabled(self) -> bool:
        return self.tether_state != "DETACHED"

    def _on_pose_info(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            entity = self._canonical_entity(tf.child_frame_id)
            if entity is None:
                continue
            gz_id = self._parse_gz_id(tf.header.frame_id)
            if gz_id is not None:
                self._entity_ids[entity] = gz_id

            t = tf.transform.translation
            r = tf.transform.rotation
            q_norm = math.sqrt(r.x * r.x + r.y * r.y + r.z * r.z + r.w * r.w)
            quat = (
                (r.x / q_norm, r.y / q_norm, r.z / q_norm, r.w / q_norm)
                if q_norm > 1e-9
                else (0.0, 0.0, 0.0, 1.0)
            )
            stamp_s = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9

            prev = self._poses.get(entity)
            if prev is not None and stamp_s > prev[7]:
                dt = stamp_s - prev[7]
                if dt > 1e-3:
                    vx = max(-10.0, min(10.0, (t.x - prev[0]) / dt))
                    vy = max(-10.0, min(10.0, (t.y - prev[1]) / dt))
                    vz = max(-10.0, min(10.0, (t.z - prev[2]) / dt))
                    self._vels[entity] = (vx, vy, vz)
            self._poses[entity] = (t.x, t.y, t.z, quat[0], quat[1], quat[2], quat[3], stamp_s)

    def _publish_entity_wrench(
        self,
        entity_key: str,
        entity_name: str,
        force: tuple[float, float, float],
        torque: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> None:
        if not _HAS_GZ_INTERFACES or self.wrench_pub is None:
            return
        msg = EntityWrench()
        msg.header.stamp = self.get_clock().now().to_msg()
        gz_id = self._entity_ids.get(entity_key)
        if self._prefer_entity_id and gz_id is not None:
            msg.entity.id = gz_id
            msg.entity.type = Entity.MODEL
        else:
            msg.entity.name = entity_name
            msg.entity.type = Entity.LINK
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = force
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = torque
        self.wrench_pub.publish(msg)

    def _publish_cable_marker(
        self,
        p_buoy: tuple[float, float, float],
        p_drone: tuple[float, float, float],
    ) -> None:
        marker = Marker()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.header.frame_id = "world"
        marker.ns = "tether_cable"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD if self.tether_state == "ATTACHED" else Marker.DELETE
        marker.scale.x = 0.036
        marker.color.r = 0.95
        marker.color.g = 0.85
        marker.color.b = 0.20
        marker.color.a = 1.0
        marker.points = [
            Point(x=p_buoy[0], y=p_buoy[1], z=p_buoy[2]),
            Point(x=p_drone[0], y=p_drone[1], z=p_drone[2]),
        ]
        self.marker_pub.publish(marker)

        plug = Marker()
        plug.header = marker.header
        plug.ns = "tether_cable"
        plug.id = 1
        plug.type = Marker.SPHERE
        plug.action = Marker.ADD if self.tether_state == "ATTACHED" else Marker.DELETE
        plug.pose.position = Point(x=p_drone[0], y=p_drone[1], z=p_drone[2])
        plug.pose.orientation.w = 1.0
        plug.scale.x = 0.075
        plug.scale.y = 0.075
        plug.scale.z = 0.075
        plug.color.r = 0.95
        plug.color.g = 0.85
        plug.color.b = 0.20
        plug.color.a = 1.0
        self.marker_pub.publish(plug)

    def _publish_reach_ring(self, p_buoy: tuple[float, float, float]) -> None:
        ring = Marker()
        ring.header.stamp = self.get_clock().now().to_msg()
        ring.header.frame_id = self._world_frame_id
        ring.ns = "tether_cable"
        ring.id = 2
        ring.type = Marker.LINE_STRIP
        ring.action = Marker.ADD
        ring.scale.x = 0.025
        ring.color.r = 0.20
        ring.color.g = 0.85
        ring.color.b = 0.95
        ring.color.a = 0.65
        steps = 48
        r = max(self._rest_length_m, 0.1)
        ring.points = [
            Point(
                x=p_buoy[0] + r * math.cos(2.0 * math.pi * i / steps),
                y=p_buoy[1] + r * math.sin(2.0 * math.pi * i / steps),
                z=p_buoy[2],
            )
            for i in range(steps + 1)
        ]
        self.marker_pub.publish(ring)

    def _publish_tank_markers(self, stamp) -> None:
        # Exact dimensions from worlds/tank_test.sdf (12m x 8m, floor z=-4.0, surface z=0.0)
        parts = [
            (10, (0.0, 0.0, -4.0), (12.0, 8.0, 0.2), (0.08, 0.28, 0.38, 0.85)),   # floor
            (11, (0.0, 4.0, -2.0), (12.0, 0.2, 4.2), (0.14, 0.42, 0.56, 0.22)),   # wall_north
            (12, (0.0, -4.0, -2.0), (12.0, 0.2, 4.2), (0.14, 0.42, 0.56, 0.22)),  # wall_south
            (13, (6.0, 0.0, -2.0), (0.2, 8.0, 4.2), (0.14, 0.42, 0.56, 0.22)),    # wall_east
            (14, (-6.0, 0.0, -2.0), (0.2, 8.0, 4.2), (0.14, 0.42, 0.56, 0.22)),   # wall_west
            (15, (0.0, 0.0, 0.0), (12.0, 8.0, 0.02), (0.20, 0.70, 0.90, 0.12)),   # water surface
        ]
        for mid, pos, size, rgba in parts:
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = self._world_frame_id
            m.ns = "test_tank"
            m.id = mid
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position = Point(x=pos[0], y=pos[1], z=pos[2])
            m.pose.orientation.w = 1.0
            m.scale.x = size[0]
            m.scale.y = size[1]
            m.scale.z = size[2]
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            self.marker_pub.publish(m)

    def _publish_rviz_state(self, now_s: float) -> None:
        _ = now_s
        mono = time.monotonic()
        if mono - self._last_tf_pub_mono < 0.03:
            return
        self._last_tf_pub_mono = mono
        stamp = self.get_clock().now().to_msg()

        if mono - self._last_tank_pub_mono >= 1.0:
            self._last_tank_pub_mono = mono
            self._publish_tank_markers(stamp)

        buoy_pose = self._poses.get(self._buoy_entity)
        drone_pose = self._poses.get(self._drone_entity)

        d_pose = drone_pose if drone_pose is not None else (0.0, 0.0, -1.5, 0.0, 0.0, 0.0, 1.0, 0.0)
        b_pose = buoy_pose if buoy_pose is not None else (-0.12, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0)

        if self._tf_broadcaster is not None:
            tfs = []
            for child_frame, pose in (
                (self._drone_tf_frame, d_pose),
                (self._buoy_tf_frame, b_pose),
            ):
                tf = TransformStamped()
                tf.header.stamp = stamp
                tf.header.frame_id = self._world_frame_id
                tf.child_frame_id = child_frame
                tf.transform.translation.x = pose[0]
                tf.transform.translation.y = pose[1]
                tf.transform.translation.z = pose[2]
                tf.transform.rotation.x = pose[3]
                tf.transform.rotation.y = pose[4]
                tf.transform.rotation.z = pose[5]
                tf.transform.rotation.w = pose[6]
                tfs.append(tf)
            self._tf_broadcaster.sendTransform(tfs)

        q_buoy = (b_pose[3], b_pose[4], b_pose[5], b_pose[6])
        r_buoy_world = _quat_rotate(q_buoy, self._buoy_outlet_offset)
        p_buoy = (
            b_pose[0] + r_buoy_world[0],
            b_pose[1] + r_buoy_world[1],
            b_pose[2] + r_buoy_world[2],
        )
        self._publish_reach_ring(p_buoy)

        q_drone = (d_pose[3], d_pose[4], d_pose[5], d_pose[6])
        r_drone_world = _quat_rotate(q_drone, self._drone_port_offset)
        p_drone = (
            d_pose[0] + r_drone_world[0],
            d_pose[1] + r_drone_world[1],
            d_pose[2] + r_drone_world[2],
        )

        rx, ry = 0.0, 0.0
        if self.tether_state == "ATTACHED":
            vw = (p_drone[0] - p_buoy[0], p_drone[1] - p_buoy[1], p_drone[2] - p_buoy[2])
            dist = math.sqrt(vw[0] * vw[0] + vw[1] * vw[1] + vw[2] * vw[2])
            if dist > 1e-4:
                q_inv = (-q_buoy[0], -q_buoy[1], -q_buoy[2], q_buoy[3])
                ul = _quat_rotate(q_inv, (vw[0] / dist, vw[1] / dist, vw[2] / dist))
                ry = max(-1.2, min(1.2, math.asin(max(-1.0, min(1.0, -ul[0])))))
                rx = max(-1.2, min(1.2, math.atan2(ul[1], max(-ul[2], 1e-4))))

        js = JointState()
        js.header.stamp = stamp
        js.name = ["buoy_tether_rx_joint", "buoy_tether_ry_joint"]
        js.position = [rx, ry]
        self.buoy_joint_pub.publish(js)

        if buoy_pose is None or drone_pose is None:
            self._publish_cable_marker(p_buoy, p_drone)

    def _sync_cable_visual(
        self,
        p_buoy: tuple[float, float, float],
        p_drone: tuple[float, float, float],
        length: float,
        now_s: float,
    ) -> None:
        self._publish_cable_marker(p_buoy, p_drone)
        if not self._update_cable_visual or length < 1e-3:
            return
        if now_s - self._last_visual_update_s < 0.08:
            return
        self._last_visual_update_s = now_s

        mx = 0.5 * (p_buoy[0] + p_drone[0])
        my = 0.5 * (p_buoy[1] + p_drone[1])
        mz = 0.5 * (p_buoy[2] + p_drone[2])
        dx = p_drone[0] - p_buoy[0]
        dy = p_drone[1] - p_buoy[1]
        dz = p_drone[2] - p_buoy[2]
        ux, uy, uz = dx / length, dy / length, dz / length
        qx, qy, qz, qw = _quat_from_z_axis(ux, uy, uz)

        pose_req = (
            f'name: "{self._cable_model}", '
            f'position: {{x: {mx:.4f}, y: {my:.4f}, z: {mz:.4f}}}, '
            f'orientation: {{x: {qx:.5f}, y: {qy:.5f}, z: {qz:.5f}, w: {qw:.5f}}}'
        )
        subprocess.Popen(
            [
                "gz", "service", "-s", f"/world/{self._world_name}/set_pose",
                "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                "--timeout", "200", "--req", pose_req,
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

        if self._scale_service_supported:
            scale_req = (
                f'entity: {{name: "{self._cable_model}", type: MODEL}}, '
                f'scale: {{x: 1.0, y: 1.0, z: {length:.4f}}}'
            )
            proc = subprocess.run(
                [
                    "gz", "service", "-s", f"/world/{self._world_name}/set_scale",
                    "--reqtype", "gz.msgs.EntityScale", "--reptype", "gz.msgs.Boolean",
                    "--timeout", "150", "--req", scale_req,
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )
            if proc.returncode != 0:
                self._scale_service_supported = False

    def _tick_tether_wrench(self) -> None:
        now_s = self.get_clock().now().nanoseconds * 1e-9
        self._publish_rviz_state(now_s)

        tension_msg = Float64()
        buoy_pose = self._poses.get(self._buoy_entity)
        drone_pose = self._poses.get(self._drone_entity)
        if self.tether_state != "ATTACHED":
            self._last_tension_n = 0.0
            tension_msg.data = 0.0
            self.tension_pub.publish(tension_msg)
            if buoy_pose is not None and drone_pose is not None:
                self._publish_cable_marker(
                    (buoy_pose[0], buoy_pose[1], buoy_pose[2]),
                    (drone_pose[0], drone_pose[1], drone_pose[2]),
                )
            return

        if buoy_pose is None or drone_pose is None:
            tension_msg.data = 0.0
            self.tension_pub.publish(tension_msg)
            return

        q_buoy = (buoy_pose[3], buoy_pose[4], buoy_pose[5], buoy_pose[6])
        q_drone = (drone_pose[3], drone_pose[4], drone_pose[5], drone_pose[6])

        r_buoy_world = _quat_rotate(q_buoy, self._buoy_outlet_offset)
        r_drone_world = _quat_rotate(q_drone, self._drone_port_offset)

        p_buoy = (
            buoy_pose[0] + r_buoy_world[0],
            buoy_pose[1] + r_buoy_world[1],
            buoy_pose[2] + r_buoy_world[2],
        )
        p_drone = (
            drone_pose[0] + r_drone_world[0],
            drone_pose[1] + r_drone_world[1],
            drone_pose[2] + r_drone_world[2],
        )

        dx = p_buoy[0] - p_drone[0]
        dy = p_buoy[1] - p_drone[1]
        dz = p_buoy[2] - p_drone[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)

        now_s = self.get_clock().now().nanoseconds * 1e-9
        # Always keep the tether visual (RViz marker + Gazebo cable) locked to both endpoints.
        self._sync_cable_visual(p_buoy, p_drone, max(dist, 1e-3), now_s)

        if dist < 1e-6:
            return

        ux, uy, uz = dx / dist, dy / dist, dz / dist
        stretch = dist - self._rest_length_m
        if stretch <= 0.0:
            self._last_tension_n = 0.0
            tension_msg.data = 0.0
            self.tension_pub.publish(tension_msg)
            return

        bv = self._vels.get(self._buoy_entity, (0.0, 0.0, 0.0))
        dv = self._vels.get(self._drone_entity, (0.0, 0.0, 0.0))
        rel_v_along = (bv[0] - dv[0]) * ux + (bv[1] - dv[1]) * uy + (bv[2] - dv[2]) * uz

        tension = max(
            0.0,
            min(self._max_tension_n, self._spring_k * stretch + self._damping_c * rel_v_along),
        )
        self._last_tension_n = tension

        f_drone = (tension * ux, tension * uy, tension * uz)
        f_buoy = (-f_drone[0], -f_drone[1], -f_drone[2])

        t_drone = (0.0, 0.0, 0.0)
        t_buoy = (0.0, 0.0, 0.0)
        if self._apply_port_torque:
            rx, ry, rz = r_drone_world
            t_drone = (
                ry * f_drone[2] - rz * f_drone[1],
                rz * f_drone[0] - rx * f_drone[2],
                rx * f_drone[1] - ry * f_drone[0],
            )
            bx, by, bz = r_buoy_world
            t_buoy = (
                by * f_buoy[2] - bz * f_buoy[1],
                bz * f_buoy[0] - bx * f_buoy[2],
                bx * f_buoy[1] - by * f_buoy[0],
            )

        if self._enable_software_tether_wrench:
            self._publish_entity_wrench(self._drone_entity, self._drone_link, f_drone, t_drone)
            self._publish_entity_wrench(self._buoy_entity, self._buoy_link, f_buoy, t_buoy)

        tension_msg.data = tension
        self.tension_pub.publish(tension_msg)

    def _on_camera_frame(self, msg: Image) -> None:
        if not self._relay_enabled():
            return
        if msg.width == 0 or msg.height == 0 or len(msg.data) == 0:
            return
        if self._relay_video_to_operators(msg):
            self._frames_relayed += 1
            self._last_relay_ok_time = self.get_clock().now()

    def _on_sonar_range(self, msg: Range) -> None:
        if not self._relay_enabled():
            return
        if self._relay_sonar_to_operators(msg):
            self._ranges_relayed += 1

    def _relay_video_to_operators(self, msg: Image) -> bool:
        _ = msg
        return True

    def _relay_sonar_to_operators(self, msg: Range) -> bool:
        _ = msg
        return True

    def _poll_buoy_gps(self) -> None:
        self.publish_buoy_gps(
            lat=self._stub_lat,
            lon=self._stub_lon,
            alt=self._stub_alt,
            has_fix=self._stub_has_fix,
        )

    def publish_buoy_gps(self, lat: float, lon: float, alt: float, has_fix: bool) -> None:
        now = self.get_clock().now()
        cov = self._detached_cov if self.tether_state == "DETACHED" else self._attached_cov

        msg = NavSatFix()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self._gps_frame_id
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.status.status = NavSatStatus.STATUS_FIX if has_fix else NavSatStatus.STATUS_NO_FIX
        msg.latitude = float(lat)
        msg.longitude = float(lon)
        msg.altitude = float(alt)
        msg.position_covariance = [
            cov, 0.0, 0.0,
            0.0, cov, 0.0,
            0.0, 0.0, cov * 4.0,
        ]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.gps_pub.publish(msg)
        if has_fix:
            self._last_gps_time = now

    def _tick_status(self) -> None:
        now = self.get_clock().now()
        gps_ok = (
            self._last_gps_time is not None
            and (now - self._last_gps_time).nanoseconds * 1e-9 <= self._gps_timeout_s
        )

        if self.tether_state == "DETACHED":
            relay_active = False
            relay_label = "OFF(DETACHED)"
            gps_mode = "EST_DRONE_LOC"
        else:
            fresh = (
                self._last_relay_ok_time is not None
                and (now - self._last_relay_ok_time).nanoseconds * 1e-9 <= self._relay_timeout_s
            )
            relay_active = bool(fresh)
            relay_label = "ACTIVE" if relay_active else "IDLE_OR_STALE"
            gps_mode = "BEACON"

        active_msg = Bool()
        active_msg.data = relay_active
        self.relay_ok_pub.publish(active_msg)

        status = String()
        status.data = (
            f"STATE={self.tether_state}|"
            f"GPS={'OK' if gps_ok else 'STALE'}({gps_mode})|"
            f"RELAY={relay_label}|"
            f"TX_IMG={self._frames_relayed}|TX_RNG={self._ranges_relayed}|"
            f"TENSION_N={self._last_tension_n:.1f}"
        )
        self.status_pub.publish(status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BuoyLinkNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
