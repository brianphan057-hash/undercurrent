import math
import threading
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Range
from std_msgs.msg import String


def _image_msg_to_rgb(msg: Image, target_w: int, target_h: int) -> tuple[bytes, int, int] | None:
    if msg.width <= 0 or msg.height <= 0 or not msg.data:
        return None
    enc = msg.encoding.lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    h, w = int(msg.height), int(msg.width)

    if enc in {"rgb8", "bgr8"}:
        ch = 3
    elif enc in {"rgba8", "bgra8"}:
        ch = 4
    elif enc in {"mono8", "8uc1"}:
        ch = 1
    else:
        return None

    row_bytes = int(msg.step) if int(msg.step) >= w * ch else w * ch
    if raw.size < row_bytes * h:
        return None

    rows = raw[: row_bytes * h].reshape((h, row_bytes))
    pixels = rows[:, : w * ch].reshape((h, w, ch))

    if enc == "rgb8":
        rgb = pixels
    elif enc == "bgr8":
        rgb = pixels[:, :, ::-1]
    elif enc == "rgba8":
        rgb = pixels[:, :, :3]
    elif enc == "bgra8":
        rgb = pixels[:, :, 2::-1]
    else:
        rgb = np.repeat(pixels, 3, axis=2)

    if w != target_w or h != target_h:
        ys = np.linspace(0, h - 1, target_h).astype(np.int32)
        xs = np.linspace(0, w - 1, target_w).astype(np.int32)
        rgb = rgb[ys][:, xs]

    return np.ascontiguousarray(rgb, dtype=np.uint8).tobytes(), w, h


class SensorViewerNode(Node):
    """Subscribes to camera image, sonar map image, range, and tether state."""

    def __init__(self) -> None:
        super().__init__("sensor_viewer")
        self.declare_parameter("camera_topic", "/sensors/camera/image_raw")
        self.declare_parameter("sonar_image_topic", "/sensors/sonar/image_raw")
        self.declare_parameter("sonar_range_topic", "/sensors/sonar/range_m")
        self.declare_parameter("camera_display_width", 480)
        self.declare_parameter("camera_display_height", 360)
        self.declare_parameter("sonar_display_size", 360)

        cam_topic = str(self.get_parameter("camera_topic").value)
        sonar_img_topic = str(self.get_parameter("sonar_image_topic").value)
        sonar_rng_topic = str(self.get_parameter("sonar_range_topic").value)
        self.cam_w = max(int(self.get_parameter("camera_display_width").value), 160)
        self.cam_h = max(int(self.get_parameter("camera_display_height").value), 120)
        self.sonar_size = max(int(self.get_parameter("sonar_display_size").value), 160)

        self._lock = threading.Lock()
        self._cam_frame: tuple[bytes, int, int] | None = None
        self._sonar_frame: tuple[bytes, int, int] | None = None
        self._cam_dirty = False
        self._sonar_dirty = False
        self._cam_fps = 0.0
        self._last_cam_ts = 0.0
        self._sonar_range_m = float("nan")
        self._tether_state = "UNKNOWN"

        latch_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(Image, cam_topic, self._on_cam, 5)
        self.create_subscription(Image, sonar_img_topic, self._on_sonar_img, 5)
        self.create_subscription(Range, sonar_rng_topic, self._on_sonar_range, 10)
        self.create_subscription(String, "/tether/state", self._on_tether_state, latch_qos)

        self.cam_topic = cam_topic
        self.sonar_img_topic = sonar_img_topic

    def _on_cam(self, msg: Image) -> None:
        converted = _image_msg_to_rgb(msg, self.cam_w, self.cam_h)
        if converted is None:
            return
        now = time.monotonic()
        with self._lock:
            if self._last_cam_ts > 0.0:
                dt = now - self._last_cam_ts
                if dt > 1e-3:
                    inst = 1.0 / dt
                    self._cam_fps = inst if self._cam_fps <= 0.0 else (0.8 * self._cam_fps + 0.2 * inst)
            self._last_cam_ts = now
            self._cam_frame = converted
            self._cam_dirty = True

    def _on_sonar_img(self, msg: Image) -> None:
        converted = _image_msg_to_rgb(msg, self.sonar_size, self.sonar_size)
        if converted is None:
            return
        with self._lock:
            self._sonar_frame = converted
            self._sonar_dirty = True

    def _on_sonar_range(self, msg: Range) -> None:
        with self._lock:
            self._sonar_range_m = float(msg.range)

    def _on_tether_state(self, msg: String) -> None:
        with self._lock:
            self._tether_state = msg.data.strip().upper() or "UNKNOWN"

    def snapshot(self):
        with self._lock:
            cam = self._cam_frame if self._cam_dirty else None
            sonar = self._sonar_frame if self._sonar_dirty else None
            self._cam_dirty = False
            self._sonar_dirty = False
            return cam, sonar, self._cam_fps, self._sonar_range_m, self._tether_state


def _make_placeholder(w: int, h: int, r: int, g: int, b: int) -> bytes:
    arr = np.full((h, w, 3), (r, g, b), dtype=np.uint8)
    header = f"P6\n{w} {h}\n255\n".encode("ascii")
    return header + arr.tobytes()


def main(args=None) -> None:
    try:
        import tkinter as tk
    except Exception as exc:
        print(
            f"[sensor_viewer] tkinter unavailable ({exc}). "
            "Use: ros2 run rqt_image_view rqt_image_view"
        )
        return

    rclpy.init(args=args)
    node = SensorViewerNode()

    try:
        root = tk.Tk()
    except Exception as exc:
        node.get_logger().warning(
            f"Cannot open display for sensor_viewer ({exc}). "
            "View /sensors/camera/image_raw and /sensors/sonar/image_raw with rqt_image_view."
        )
        node.destroy_node()
        rclpy.shutdown()
        return

    root.title("Lifeline ROV — Camera & Sonar")
    root.configure(bg="#0a1620")
    root.resizable(False, False)

    # Top bar
    header = tk.Frame(root, bg="#0a1620")
    header.pack(fill="x", padx=12, pady=(10, 4))
    tk.Label(
        header,
        text="LIFELINE ROV — LIVE SENSORS",
        fg="#dcebf5",
        bg="#0a1620",
        font=("TkDefaultFont", 11, "bold"),
    ).pack(side="left")
    state_var = tk.StringVar(value="TETHER: UNKNOWN")
    tk.Label(
        header,
        textvariable=state_var,
        fg="#f2d933",
        bg="#0a1620",
        font=("TkDefaultFont", 10, "bold"),
    ).pack(side="right")

    body = tk.Frame(root, bg="#0a1620")
    body.pack(padx=12, pady=(4, 12))

    # Left panel: Camera
    cam_panel = tk.Frame(body, bg="#102230", padx=8, pady=8)
    cam_panel.grid(row=0, column=0, padx=(0, 8))
    cam_info_var = tk.StringVar(value=f"Camera ({node.cam_topic}) — waiting...")
    tk.Label(
        cam_panel,
        textvariable=cam_info_var,
        fg="#b8d4e3",
        bg="#102230",
        font=("TkDefaultFont", 9),
    ).pack(anchor="w", pady=(0, 6))

    cam_photo = tk.PhotoImage(
        data=_make_placeholder(node.cam_w, node.cam_h, 12, 34, 48), format="PPM"
    )
    cam_label = tk.Label(cam_panel, image=cam_photo, bg="#031018")
    cam_label.pack()

    # Right panel: Sonar map
    sonar_panel = tk.Frame(body, bg="#102230", padx=8, pady=8)
    sonar_panel.grid(row=0, column=1)
    sonar_info_var = tk.StringVar(value=f"Sonar ({node.sonar_img_topic}) — waiting...")
    tk.Label(
        sonar_panel,
        textvariable=sonar_info_var,
        fg="#b8d4e3",
        bg="#102230",
        font=("TkDefaultFont", 9),
    ).pack(anchor="w", pady=(0, 6))

    sonar_photo = tk.PhotoImage(
        data=_make_placeholder(node.sonar_size, node.sonar_size, 3, 14, 22), format="PPM"
    )
    sonar_label = tk.Label(sonar_panel, image=sonar_photo, bg="#031018")
    sonar_label.pack()

    spin_stop = threading.Event()

    def _spin() -> None:
        while rclpy.ok() and not spin_stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    cam_ppm_prefix = f"P6\n{node.cam_w} {node.cam_h}\n255\n".encode("ascii")
    sonar_ppm_prefix = f"P6\n{node.sonar_size} {node.sonar_size}\n255\n".encode("ascii")

    def _refresh() -> None:
        nonlocal cam_photo, sonar_photo
        if spin_stop.is_set():
            return
        cam, sonar, fps, rng_m, t_state = node.snapshot()
        state_var.set(f"TETHER: {t_state}")

        if cam is not None:
            rgb_bytes, src_w, src_h = cam
            cam_photo = tk.PhotoImage(data=cam_ppm_prefix + rgb_bytes, format="PPM")
            cam_label.configure(image=cam_photo)
            cam_info_var.set(f"Camera {src_w}x{src_h} @ {fps:.1f} FPS")

        if sonar is not None:
            rgb_bytes, _, _ = sonar
            sonar_photo = tk.PhotoImage(data=sonar_ppm_prefix + rgb_bytes, format="PPM")
            sonar_label.configure(image=sonar_photo)
            rng_txt = f"{rng_m:.2f} m" if math.isfinite(rng_m) else "--"
            sonar_info_var.set(f"Sonar 180° Map (10 m range) — fwd: {rng_txt}")

        root.after(50, _refresh)

    def _on_close() -> None:
        spin_stop.set()
        root.quit()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", _on_close)
    root.after(50, _refresh)

    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        spin_stop.set()
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
