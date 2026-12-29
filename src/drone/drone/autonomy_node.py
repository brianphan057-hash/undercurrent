import math
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, NavSatFix, NavSatStatus, Range
from std_msgs.msg import Bool, Float32, String


class AutonomyNode(Node):
    def __init__(self) -> None:
        super().__init__("autonomy_node")
        self.declare_parameter("soft_temp_c", 60.0)
        self.declare_parameter("detached_return_battery_pct", 30.0)
        self.declare_parameter("obstacle_stop_m", 1.5)
        self.declare_parameter("sonar_timeout_s", 1.0)
        self.declare_parameter("camera_timeout_s", 1.0)
        self.declare_parameter("buoy_gps_timeout_s", 5.0)
        self.declare_parameter("coarse_gps_cov_threshold_m2", 100.0)

        self._soft_temp_c = float(self.get_parameter("soft_temp_c").value)
        self._return_batt_pct = float(self.get_parameter("detached_return_battery_pct").value)
        self._obstacle_stop_m = float(self.get_parameter("obstacle_stop_m").value)
        self._sonar_timeout_s = float(self.get_parameter("sonar_timeout_s").value)
        self._camera_timeout_s = float(self.get_parameter("camera_timeout_s").value)
        self._buoy_gps_timeout_s = float(self.get_parameter("buoy_gps_timeout_s").value)
        self._coarse_cov_thresh = float(self.get_parameter("coarse_gps_cov_threshold_m2").value)

        self.tether_state = "ATTACHED"
        self.leak_active = False
        self.battery_pct = 100.0
        self.temp_c = 0.0
        self.sonar_range_m = math.inf
        self.camera_status = "NO_FRAME"

        self._last_sonar_time = None
        self._last_camera_frame_time = None
        self._camera_frames_rx = 0

        self._last_buoy_gps_time = None
        self._buoy_anchor = None  # (lat, lon, is_coarse_estimate)

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.wrench_pub = self.create_publisher(WrenchStamped, "/autonomy/cmd_wrench", 10)
        self.mode_pub = self.create_publisher(String, "/autonomy/mission_mode", 10)

        self.create_subscription(String, "/tether/state", self._on_tether, latch_qos)
        self.create_subscription(Bool, "/sensors/leak_detected", self._on_leak, 10)
        self.create_subscription(Float32, "/battery/percentage", self._on_battery, 10)
        self.create_subscription(Float32, "/sensors/temperature_c", self._on_temp, 10)
        self.create_subscription(Range, "/sensors/sonar/range_m", self._on_sonar, 10)
        self.create_subscription(String, "/sensors/camera/status", self._on_camera_status, latch_qos)

        # Local vision feed for autonomy (independent of buoy_link relay state).
        self.create_subscription(Image, "/sensors/camera/image_raw", self._on_camera_frame, 5)

        # Optional coarse surface/recovery reference only; never used as submerged base_link pose.
        self.create_subscription(NavSatFix, "/buoy/gps/fix", self._on_buoy_gps, 10)

        self.create_timer(0.05, self._tick)

    def _on_tether(self, msg: String) -> None:
        self.tether_state = msg.data.strip().upper() or "ATTACHED"

    def _on_leak(self, msg: Bool) -> None:
        self.leak_active = bool(msg.data)

    def _on_battery(self, msg: Float32) -> None:
        self.battery_pct = float(msg.data)

    def _on_temp(self, msg: Float32) -> None:
        self.temp_c = float(msg.data)

    def _on_sonar(self, msg: Range) -> None:
        self.sonar_range_m = float(msg.range) if math.isfinite(msg.range) else math.inf
        self._last_sonar_time = self.get_clock().now()

    def _on_camera_status(self, msg: String) -> None:
        self.camera_status = msg.data.strip().upper()

    def _on_camera_frame(self, msg: Image) -> None:
        if msg.width == 0 or msg.height == 0 or len(msg.data) == 0:
            return
        self._camera_frames_rx += 1
        self._last_camera_frame_time = self.get_clock().now()
        # Hook local perception/navigation feature extraction here.

    def _on_buoy_gps(self, msg: NavSatFix) -> None:
        if msg.status.status < NavSatStatus.STATUS_FIX:
            return
        horiz_cov = max(float(msg.position_covariance[0]), float(msg.position_covariance[4]))
        is_coarse = horiz_cov > self._coarse_cov_thresh
        self._buoy_anchor = (float(msg.latitude), float(msg.longitude), is_coarse)
        self._last_buoy_gps_time = self.get_clock().now()

    def _is_fresh(self, stamp, timeout_s: float) -> bool:
        if stamp is None:
            return False
        age_s = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        return age_s <= timeout_s

    def _tick(self) -> None:
        wrench = WrenchStamped()
        wrench.header.stamp = self.get_clock().now().to_msg()
        wrench.header.frame_id = "base_link"

        sonar_fresh = self._is_fresh(self._last_sonar_time, self._sonar_timeout_s)
        camera_fresh = self._is_fresh(self._last_camera_frame_time, self._camera_timeout_s)
        buoy_gps_fresh = self._is_fresh(self._last_buoy_gps_time, self._buoy_gps_timeout_s)

        obstacle_close = sonar_fresh and (self.sonar_range_m < self._obstacle_stop_m)

        if self.leak_active:
            mode = "ABORT"
        elif self.tether_state == "DETACHED":
            if self.battery_pct <= self._return_batt_pct or self.temp_c >= self._soft_temp_c:
                mode = "RETURN_DOCK"
                if not obstacle_close:
                    wrench.wrench.force.x = -1.5
            elif obstacle_close or not sonar_fresh:
                mode = "STATION_KEEP"
            else:
                mode = "UNTETHERED"
                # Gate forward autonomy thrust on local camera freshness when available.
                wrench.wrench.force.x = 1.0 if camera_fresh else 0.0
        elif self.tether_state == "DOCKING":
            mode = "DOCKING"
            if sonar_fresh and self.sonar_range_m >= self._obstacle_stop_m:
                wrench.wrench.force.x = -0.5
        else:
            mode = "TETHERED"

        _ = buoy_gps_fresh  # Available for recovery/geofence logic without blocking local control.

        mode_msg = String()
        mode_msg.data = mode
        self.mode_pub.publish(mode_msg)
        self.wrench_pub.publish(wrench)


def main() -> None:
    rclpy.init()
    node = AutonomyNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
