import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, NavSatFix, NavSatStatus, Range
from std_msgs.msg import Bool, String


class BuoyLinkNode(Node):
    """Emits buoy GPS and relays drone feeds to operators only while tether is attached."""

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

        self.tether_state = "ATTACHED"
        self._last_gps_time = None
        self._last_relay_ok_time = None
        self._frames_relayed = 0
        self._ranges_relayed = 0

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Local autonomy consumes /sensors/camera/image_raw and /sensors/sonar/range_m directly.
        self.create_subscription(Image, "/sensors/camera/image_raw", self._on_camera_frame, 5)
        self.create_subscription(Range, "/sensors/sonar/range_m", self._on_sonar_range, 10)
        self.create_subscription(String, "/tether/state", self._on_tether_state, latch_qos)

        self.gps_pub = self.create_publisher(NavSatFix, "/buoy/gps/fix", 10)
        self.relay_ok_pub = self.create_publisher(Bool, "/buoy/relay/active", 10)
        self.status_pub = self.create_publisher(String, "/buoy/status", latch_qos)

        self.create_timer(1.0 / gps_rate_hz, self._poll_buoy_gps)
        self.create_timer(0.2, self._tick_status)

    def _on_tether_state(self, msg: String) -> None:
        state = msg.data.strip().upper() or "ATTACHED"
        if state != self.tether_state:
            self.tether_state = state
            if self.tether_state == "DETACHED":
                self._last_relay_ok_time = None

    def _relay_enabled(self) -> bool:
        return self.tether_state != "DETACHED"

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
        # Replace with the buoy's GPS beacon reader (serial/UDP/NMEA).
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
            f"TX_IMG={self._frames_relayed}|TX_RNG={self._ranges_relayed}"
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