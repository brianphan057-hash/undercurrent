import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan, Range
from std_msgs.msg import String


class SonarNode(Node):
    """Publishes forward sonar range and renders a live polar sonar map image from LaserScan."""

    def __init__(self) -> None:
        super().__init__("sonar")
        self.declare_parameter("frame_id", "sonar_link")
        self.declare_parameter("min_range_m", 0.15)
        self.declare_parameter("max_range_m", 20.0)
        self.declare_parameter("fov_rad", 0.45)
        self.declare_parameter("display_range_m", 10.0)
        self.declare_parameter("image_size", 400)
        self.declare_parameter("scan_topic", "/sensors/sonar/scan")
        self.declare_parameter("image_topic", "/sensors/sonar/image_raw")
        self.declare_parameter("allow_synthetic_stub", False)

        self._frame_id = str(self.get_parameter("frame_id").value)
        self._min_range_m = float(self.get_parameter("min_range_m").value)
        self._max_range_m = float(self.get_parameter("max_range_m").value)
        self._fov_rad = float(self.get_parameter("fov_rad").value)
        self._display_range_m = max(float(self.get_parameter("display_range_m").value), 1.0)
        self._img_size = max(int(self.get_parameter("image_size").value), 160)
        self._scan_topic = str(self.get_parameter("scan_topic").value)
        self._image_topic = str(self.get_parameter("image_topic").value)
        self._allow_synthetic_stub = bool(self.get_parameter("allow_synthetic_stub").value)

        self.tether_state = "ATTACHED"
        self._current_period = 0.0
        self._last_scan: LaserScan | None = None
        self._last_forward_range_m: float | None = None

        self._build_polar_grid()
        self._echo_buffer = np.zeros((self._img_size, self._img_size), dtype=np.float32)

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.range_pub = self.create_publisher(Range, "/sensors/sonar/range_m", 10)
        self.image_pub = self.create_publisher(Image, self._image_topic, 10)
        self.status_pub = self.create_publisher(String, "/sensors/sonar/status", latch_qos)
        self.create_subscription(String, "/tether/state", self._on_tether_state, latch_qos)
        self.create_subscription(LaserScan, self._scan_topic, self._on_scan, 10)

        self._timer = None
        self._apply_ping_rate()

    def _build_polar_grid(self) -> None:
        s = self._img_size
        self._origin_x = s // 2
        self._origin_y = s - 24
        self._max_radius_px = float(s - 40)

        yy, xx = np.mgrid[0:s, 0:s]
        dx = xx.astype(np.float32) - float(self._origin_x)
        dy = float(self._origin_y) - yy.astype(np.float32)

        self._r_px = np.sqrt(dx * dx + dy * dy)
        self._r_m = (self._r_px / self._max_radius_px) * self._display_range_m
        # ROS LaserScan: angle 0 = straight ahead (+Y up on screen), +angle = left (-dx)
        self._angle = np.arctan2(-dx, dy)
        self._in_sector = (
            (dy >= 0.0)
            & (self._r_m >= 0.0)
            & (self._r_m <= self._display_range_m)
            & (np.abs(self._angle) <= math.pi / 2.0 + 0.01)
        )

        # Static dark ocean backdrop + range rings + bearing spokes
        bg = np.zeros((s, s, 3), dtype=np.uint8)
        bg[:, :] = (3, 14, 22)
        bg[self._in_sector] = (5, 24, 36)

        ring_step_m = 2.0 if self._display_range_m <= 14.0 else 5.0
        ring_dist = ring_step_m
        while ring_dist <= self._display_range_m + 0.01:
            ring_mask = self._in_sector & (np.abs(self._r_m - ring_dist) < (self._display_range_m * 0.008))
            bg[ring_mask] = (20, 74, 96)
            ring_dist += ring_step_m

        for deg in (-90, -60, -30, 0, 30, 60, 90):
            rad = math.radians(deg)
            spoke = self._in_sector & (np.abs(self._angle - rad) < 0.010)
            bg[spoke] = (20, 74, 96)

        # Small white forward-facing drone marker at the origin
        tri = (dy >= -8.0) & (dy <= 10.0) & (np.abs(dx) <= (10.0 - dy) * 0.45)
        bg[tri] = (235, 245, 255)
        self._static_bg = bg

    def _on_tether_state(self, msg: String) -> None:
        state = msg.data.strip().upper() or "ATTACHED"
        if state != self.tether_state:
            self.tether_state = state
            self._apply_ping_rate()

    def _apply_ping_rate(self) -> None:
        if self.tether_state == "DOCKING":
            hz = 10.0
        elif self.tether_state == "DETACHED":
            hz = 5.0
        else:
            hz = 4.0

        period = 1.0 / hz
        if abs(period - self._current_period) < 1e-6 and self._timer is not None:
            return
        if self._timer is not None:
            self._timer.cancel()
        self._current_period = period
        self._timer = self.create_timer(period, self._ping)

    def _on_scan(self, msg: LaserScan) -> None:
        self._last_scan = msg
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        if ranges.size == 0 or msg.angle_increment == 0.0:
            return

        angles = msg.angle_min + np.arange(ranges.size, dtype=np.float32) * msg.angle_increment
        half_fov = max(self._fov_rad * 0.5, 0.05)
        valid = (
            np.isfinite(ranges)
            & (ranges >= max(self._min_range_m, msg.range_min))
            & (ranges <= min(self._max_range_m, msg.range_max))
        )
        fwd_mask = valid & (np.abs(angles) <= half_fov)
        if np.any(fwd_mask):
            self._last_forward_range_m = float(np.min(ranges[fwd_mask]))
        elif np.any(valid):
            self._last_forward_range_m = float(np.min(ranges[valid]))
        else:
            self._last_forward_range_m = None

    def _read_range_m(self) -> float:
        if self._last_forward_range_m is not None:
            return self._last_forward_range_m
        if self._allow_synthetic_stub:
            return 12.0
        return float("nan")

    def _render_sonar_image(self) -> Image:
        # Decay previous echo persistence gently so walls stay crisp and smooth
        self._echo_buffer *= 0.45
        scan = self._last_scan
        s = self._img_size

        if scan is not None and len(scan.ranges) > 0 and scan.angle_increment != 0.0:
            ranges = np.asarray(scan.ranges, dtype=np.float32)
            # Map each pixel inside the sector to its nearest LaserScan ray
            ray_idx = np.rint((self._angle - scan.angle_min) / scan.angle_increment).astype(np.int32)
            in_fov = self._in_sector & (ray_idx >= 0) & (ray_idx < ranges.size)
            clamped_idx = np.clip(ray_idx, 0, ranges.size - 1)
            hit_r = ranges[clamped_idx]
            hit_valid = (
                in_fov
                & np.isfinite(hit_r)
                & (hit_r >= max(self._min_range_m, scan.range_min))
                & (hit_r <= min(self._max_range_m, scan.range_max))
            )

            # Soft glowing return band right at the detected wall/object surface
            band_sigma = self._display_range_m * 0.018
            diff = self._r_m - hit_r
            echo = np.where(
                hit_valid,
                np.exp(-0.5 * (diff / band_sigma) ** 2),
                0.0,
            ).astype(np.float32)

            # Subtle water backscatter ahead of the return, dark shadow behind it
            in_water = in_fov & (self._r_m < hit_r - band_sigma)
            clear_glow = np.where(
                in_water,
                0.10 * np.exp(-self._r_m / (self._display_range_m * 0.8)),
                0.0,
            ).astype(np.float32)

            self._echo_buffer = np.maximum(self._echo_buffer, echo)
            intensity = np.clip(self._echo_buffer + clear_glow, 0.0, 1.0)
        else:
            intensity = self._echo_buffer

        img = self._static_bg.copy()
        # Sonar color ramp: dark teal -> bright cyan/emerald -> warm yellow-white peak
        r_ch = np.clip(img[:, :, 0].astype(np.float32) + intensity * 240.0 * (intensity ** 1.4), 0, 255)
        g_ch = np.clip(img[:, :, 1].astype(np.float32) + intensity * 235.0, 0, 255)
        b_ch = np.clip(img[:, :, 2].astype(np.float32) + intensity * 185.0 * (1.0 - 0.45 * intensity), 0, 255)
        img[:, :, 0] = r_ch.astype(np.uint8)
        img[:, :, 1] = g_ch.astype(np.uint8)
        img[:, :, 2] = b_ch.astype(np.uint8)

        # Keep the origin drone marker crisp on top
        yy, xx = np.mgrid[0:s, 0:s]
        dx = xx.astype(np.float32) - float(self._origin_x)
        dy = float(self._origin_y) - yy.astype(np.float32)
        tri = (dy >= -8.0) & (dy <= 10.0) & (np.abs(dx) <= (10.0 - dy) * 0.45)
        img[tri] = (235, 245, 255)

        out = Image()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._frame_id
        out.height = s
        out.width = s
        out.encoding = "rgb8"
        out.is_bigendian = 0
        out.step = s * 3
        out.data = img.tobytes()
        return out

    def _ping(self) -> None:
        dist = self._read_range_m()
        valid = math.isfinite(dist) and (self._min_range_m <= dist <= self._max_range_m)

        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = self._fov_rad
        msg.min_range = self._min_range_m
        msg.max_range = self._max_range_m
        msg.range = float(dist) if valid else float("nan")
        self.range_pub.publish(msg)

        self.image_pub.publish(self._render_sonar_image())

        status = String()
        hz = 1.0 / self._current_period
        scan_flag = "SCAN" if self._last_scan is not None else "NO_SCAN"
        status.data = f"{'OK' if valid else 'INVALID'}|{scan_flag}|STATE={self.tether_state}|HZ={hz:.1f}"
        self.status_pub.publish(status)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SonarNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
