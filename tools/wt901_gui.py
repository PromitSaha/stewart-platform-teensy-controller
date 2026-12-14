#!/usr/bin/env python3
"""Desktop verifier for the standalone Teensy WT901 test firmware."""

from __future__ import annotations

import csv
import math
import os
import queue
import threading
import time
import tkinter as tk
from dataclasses import dataclass
from datetime import datetime, timezone
from tkinter import filedialog, messagebox, ttk

import serial
from serial.tools import list_ports


Quaternion = tuple[float, float, float, float]  # w, x, y, z
Vector = tuple[float, float, float]

POSE_TOPIC = "/desired_pose"
DEFAULT_HEIGHT_M = 0.10
DEFAULT_MAX_ROLL_DEG = 10.0
DEFAULT_MAX_PITCH_DEG = 10.0
DEFAULT_MAX_YAW_DEG = 10.0
DEFAULT_MIN_COMMAND_CHANGE_DEG = 5.0
DEFAULT_MAX_PUBLISH_RATE_HZ = 5.0
IMU_STALE_SECONDS = 0.25


def quat_normalize(q: Quaternion) -> Quaternion:
    magnitude = math.sqrt(sum(value * value for value in q))
    if magnitude == 0.0:
        return (1.0, 0.0, 0.0, 0.0)
    return tuple(value / magnitude for value in q)  # type: ignore[return-value]


def quat_multiply(a: Quaternion, b: Quaternion) -> Quaternion:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_conjugate(q: Quaternion) -> Quaternion:
    return (q[0], -q[1], -q[2], -q[3])


def quat_from_euler(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Right-handed intrinsic XYZ / equivalent extrinsic ZYX rotation."""
    half_roll = math.radians(roll) * 0.5
    half_pitch = math.radians(pitch) * 0.5
    half_yaw = math.radians(yaw) * 0.5
    cr, sr = math.cos(half_roll), math.sin(half_roll)
    cp, sp = math.cos(half_pitch), math.sin(half_pitch)
    cy, sy = math.cos(half_yaw), math.sin(half_yaw)
    return quat_normalize((
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ))


def quat_to_euler(q: Quaternion) -> tuple[float, float, float]:
    w, x, y, z = quat_normalize(q)
    roll = math.atan2(2.0 * (w * x + y * z),
                      1.0 - 2.0 * (x * x + y * y))
    pitch_term = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(pitch_term)
    yaw = math.atan2(2.0 * (w * z + x * y),
                     1.0 - 2.0 * (y * y + z * z))
    return tuple(math.degrees(value) for value in (roll, pitch, yaw))


def quat_rotate(q: Quaternion, vector: Vector) -> Vector:
    rotated = quat_multiply(
        quat_multiply(q, (0.0, *vector)), quat_conjugate(q)
    )
    return rotated[1], rotated[2], rotated[3]


def unwrap_angle(previous: float | None, current: float) -> float:
    if previous is None:
        return current
    delta = (current - previous + 180.0) % 360.0 - 180.0
    return previous + delta


def quat_angle_degrees(a: Quaternion, b: Quaternion) -> float:
    """Return the shortest angular distance between two orientations."""
    dot = abs(sum(left * right for left, right in zip(
        quat_normalize(a), quat_normalize(b)
    )))
    return math.degrees(2.0 * math.acos(max(-1.0, min(1.0, dot))))


class RosPosePublisher:
    """Lazily publish poses so IMU monitoring works without a ROS setup."""

    def __init__(self) -> None:
        self._rclpy = None
        self._pose_type = None
        self._node = None
        self._publisher = None
        self._owns_context = False

    def start(self) -> None:
        if self._node is not None:
            return
        try:
            import rclpy
            from geometry_msgs.msg import Pose
        except ImportError as error:
            raise RuntimeError(
                "ROS 2 Python modules are unavailable. Source ROS Humble and "
                "your IK workspace setup.bash before starting this program."
            ) from error

        if not rclpy.ok():
            rclpy.init(args=None)
            self._owns_context = True
        self._rclpy = rclpy
        self._pose_type = Pose
        self._node = rclpy.create_node("wt901_imu_pose_controller")
        self._publisher = self._node.create_publisher(Pose, POSE_TOPIC, 10)

    def publish(self, height_m: float, orientation: Quaternion) -> None:
        if self._publisher is None or self._pose_type is None:
            raise RuntimeError("ROS pose publisher is not running.")
        w, x, y, z = quat_normalize(orientation)
        pose = self._pose_type()
        pose.position.x = 0.0
        pose.position.y = 0.0
        pose.position.z = height_m
        pose.orientation.x = x
        pose.orientation.y = y
        pose.orientation.z = z
        pose.orientation.w = w
        self._publisher.publish(pose)

    def shutdown(self) -> None:
        if self._node is not None:
            self._node.destroy_node()
        self._node = None
        self._publisher = None
        if (self._rclpy is not None and self._owns_context and
                self._rclpy.ok()):
            self._rclpy.shutdown()
        self._owns_context = False


@dataclass
class OrientationRecord:
    teensy_ms: int
    roll: float
    pitch: float
    yaw: float
    status: str
    baud: int
    valid_frames: int
    checksum_errors: int


class SerialWorker(threading.Thread):
    def __init__(self, port: str, baud: int, events: queue.Queue) -> None:
        super().__init__(daemon=True)
        self._port = port
        self._baud = baud
        self._events = events
        self._stop_event = threading.Event()
        self._serial: serial.Serial | None = None
        self._last_unrecognized_notice = 0.0

    def stop(self) -> None:
        self._stop_event.set()
        if self._serial is not None:
            try:
                # Wake a blocking readline without closing its file descriptor
                # from another thread. The reader thread owns final close().
                self._serial.cancel_read()
            except (serial.SerialException, OSError, AttributeError):
                pass

    def run(self) -> None:
        try:
            self._serial = serial.Serial(
                self._port, self._baud, timeout=0.1, exclusive=True
            )
            self._events.put(("connected", self._port))

            while not self._stop_event.is_set():
                line = self._serial.readline().decode(
                    "utf-8", errors="replace"
                ).strip()
                if line:
                    recognized = self._parse_line(line)
                    now = time.monotonic()
                    if (not recognized and not line.startswith("#") and
                            now - self._last_unrecognized_notice >= 1.0):
                        self._last_unrecognized_notice = now
                        self._events.put((
                            "unrecognized",
                            line[:120],
                        ))
        except (serial.SerialException, OSError, TypeError) as error:
            if not self._stop_event.is_set():
                self._events.put((
                    "error",
                    f"{error}. Close Arduino Serial Monitor and any other "
                    "program using this port, then reconnect.",
                ))
        finally:
            if self._serial is not None and self._serial.is_open:
                self._serial.close()
            self._events.put(("disconnected", None))

    def _parse_line(self, line: str) -> bool:
        fields = line.split(",")
        try:
            if len(fields) == 9 and fields[0] == "WT901":
                record = OrientationRecord(
                    teensy_ms=int(fields[1]),
                    roll=float(fields[2]),
                    pitch=float(fields[3]),
                    yaw=float(fields[4]),
                    status=fields[5],
                    baud=int(fields[6]),
                    valid_frames=int(fields[7]),
                    checksum_errors=int(fields[8]),
                )
                self._events.put(("orientation", record))
                return True
            elif len(fields) == 7 and fields[0] == "WT901_STATUS":
                self._events.put(("status", {
                    "teensy_ms": int(fields[1]),
                    "state": fields[2],
                    "age_ms": int(fields[3]),
                    "baud": int(fields[4]),
                    "valid_frames": int(fields[5]),
                    "checksum_errors": int(fields[6]),
                }))
                return True
        except ValueError:
            # Ignore malformed USB text; the Teensy validates WT901 packets.
            return False
        # The merged Teensy firmware shares USB Serial with actuator commands,
        # responses, ADC telemetry, and controller diagnostics. Those lines are
        # valid traffic for other consumers; only malformed WT901-prefixed
        # records should be reported as bad IMU telemetry here.
        return not line.startswith("WT901")


class WT901Gui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("WT901 Stewart Platform IMU Test")
        self.root.geometry("1100x820")
        self.events: queue.Queue = queue.Queue()
        self.worker: SerialWorker | None = None
        self.last_record: OrientationRecord | None = None
        self.last_data_at = 0.0
        self.sensor_state = "DISCONNECTED"

        self.mount_q: Quaternion = (1.0, 0.0, 0.0, 0.0)
        self.reference_q: Quaternion = (1.0, 0.0, 0.0, 0.0)
        self.current_platform_q: Quaternion = (1.0, 0.0, 0.0, 0.0)
        self.display_q: Quaternion = (1.0, 0.0, 0.0, 0.0)
        self.unwrapped: list[float | None] = [None, None, None]
        self.reference_set = False

        self.ros_publisher = RosPosePublisher()
        self.imu_control_enabled = False
        self.last_pose_publish_at = 0.0
        self.last_command_q: Quaternion | None = None

        self.csv_file = None
        self.csv_writer = None

        self._build_ui()
        self._refresh_ports()
        self._draw_plate()
        self.root.after(30, self._poll_events)
        self.root.protocol("WM_DELETE_WINDOW", self._close)

    def _build_ui(self) -> None:
        controls = ttk.Frame(self.root, padding=10)
        controls.pack(fill=tk.X)

        ttk.Label(controls, text="Serial port:").grid(row=0, column=0)
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(
            controls, textvariable=self.port_var, width=28
        )
        self.port_box.grid(row=0, column=1, padx=5)
        ttk.Button(
            controls, text="Refresh", command=self._refresh_ports
        ).grid(row=0, column=2, padx=3)
        self.connect_button = ttk.Button(
            controls, text="Connect", command=self._toggle_connection
        )
        self.connect_button.grid(row=0, column=3, padx=8)

        self.status_label = tk.Label(
            controls, text="DISCONNECTED", bg="#8b1e1e", fg="white",
            padx=12, pady=5, font=("TkDefaultFont", 10, "bold")
        )
        self.status_label.grid(row=0, column=4, padx=15)

        self.record_button = ttk.Button(
            controls, text="Start CSV", command=self._toggle_recording
        )
        self.record_button.grid(row=0, column=5, padx=4)

        attitude = ttk.LabelFrame(self.root, text="Orientation", padding=10)
        attitude.pack(fill=tk.X, padx=10)
        self.angle_vars = [tk.StringVar(value="0.000°") for _ in range(3)]
        for column, name in enumerate(("ROLL (X)", "PITCH (Y)", "YAW (Z)")):
            ttk.Label(attitude, text=name).grid(row=0, column=column, padx=35)
            ttk.Label(
                attitude, textvariable=self.angle_vars[column],
                font=("TkFixedFont", 22, "bold")
            ).grid(row=1, column=column, padx=35)

        reference = ttk.Frame(attitude)
        reference.grid(row=0, column=3, rowspan=2, padx=20)
        ttk.Button(
            reference, text="Set Reference", command=self._set_reference
        ).pack(fill=tk.X, pady=2)
        ttk.Button(
            reference, text="Reset Reference", command=self._reset_reference
        ).pack(fill=tk.X, pady=2)

        mount = ttk.LabelFrame(self.root, text="Sensor-to-platform mounting rotation", padding=8)
        mount.pack(fill=tk.X, padx=10, pady=5)
        self.mount_vars = [tk.StringVar(value="0") for _ in range(3)]
        for column, name in enumerate(("Roll°", "Pitch°", "Yaw°")):
            ttk.Label(mount, text=name).grid(row=0, column=column * 2)
            ttk.Entry(
                mount, textvariable=self.mount_vars[column], width=8
            ).grid(row=0, column=column * 2 + 1, padx=(2, 12))
        ttk.Button(
            mount, text="Apply Mount", command=self._apply_mount
        ).grid(row=0, column=6, padx=8)
        ttk.Label(
            mount,
            text="Convention: right-handed X forward, Y left, Z up; Z-Y-X yaw/pitch/roll"
        ).grid(row=0, column=7, padx=15)

        pose_control = ttk.LabelFrame(
            self.root, text="IMU stabilization test (/desired_pose)", padding=8
        )
        pose_control.pack(fill=tk.X, padx=10, pady=5)
        self.control_status_var = tk.StringVar(value="MONITOR ONLY")
        self.control_status_label = tk.Label(
            pose_control, textvariable=self.control_status_var,
            bg="#555555", fg="white", padx=10, pady=4,
            font=("TkDefaultFont", 9, "bold"),
        )
        self.control_status_label.grid(row=0, column=0, padx=(0, 10))

        self.height_var = tk.StringVar(value=f"{DEFAULT_HEIGHT_M:.2f}")
        self.max_roll_var = tk.StringVar(value=str(DEFAULT_MAX_ROLL_DEG))
        self.max_pitch_var = tk.StringVar(value=str(DEFAULT_MAX_PITCH_DEG))
        self.min_change_var = tk.StringVar(
            value=str(DEFAULT_MIN_COMMAND_CHANGE_DEG)
        )
        self.publish_rate_var = tk.StringVar(
            value=str(DEFAULT_MAX_PUBLISH_RATE_HZ)
        )
        settings = (
            ("Height m", self.height_var),
            ("Max roll°", self.max_roll_var),
            ("Max pitch°", self.max_pitch_var),
            ("Min change°", self.min_change_var),
            ("Max Hz", self.publish_rate_var),
        )
        for index, (label, variable) in enumerate(settings):
            column = 1 + index * 2
            ttk.Label(pose_control, text=label).grid(row=0, column=column)
            ttk.Entry(
                pose_control, textvariable=variable, width=7
            ).grid(row=0, column=column + 1, padx=(2, 8))

        self.yaw_control_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(
            pose_control, text="Enable yaw", variable=self.yaw_control_var
        ).grid(row=0, column=11, padx=5)
        ttk.Button(
            pose_control, text="Enable Control", command=self._enable_control
        ).grid(row=0, column=12, padx=4)
        ttk.Button(
            pose_control, text="Disable", command=self._disable_control
        ).grid(row=0, column=13, padx=4)

        self.command_var = tk.StringVar(
            value="No pose commands are being published."
        )
        ttk.Label(pose_control, textvariable=self.command_var).grid(
            row=1, column=0, columnspan=14, sticky=tk.W, pady=(6, 0)
        )

        self.canvas = tk.Canvas(
            self.root, bg="#0b1420", highlightthickness=0
        )
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=10, pady=(5, 10))
        self.canvas.bind("<Configure>", lambda _event: self._draw_plate())

        self.details_var = tk.StringVar(value="No sensor data")
        ttk.Label(self.root, textvariable=self.details_var).pack(pady=(0, 8))

    def _refresh_ports(self) -> None:
        ports = [port.device for port in list_ports.comports()]
        stable_port = "/dev/teensy-motion"
        if os.path.exists(stable_port) and stable_port not in ports:
            ports.insert(0, stable_port)
        self.port_box["values"] = ports
        if not self.port_var.get() and ports:
            self.port_var.set(stable_port if stable_port in ports else ports[0])

    def _toggle_connection(self) -> None:
        if self.worker is not None:
            self._disconnect()
            return

        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("Serial port", "Select a serial port.")
            return

        self._set_status("CONNECTING", "#8a6500")
        self.worker = SerialWorker(port, 115200, self.events)
        self.worker.start()
        self.connect_button.configure(text="Disconnect")

    def _disconnect(self) -> None:
        self._disable_control("Serial disconnected")
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        self.connect_button.configure(text="Connect")
        self.sensor_state = "DISCONNECTED"
        self._set_status("DISCONNECTED", "#8b1e1e")

    def _poll_events(self) -> None:
        try:
            while True:
                event, value = self.events.get_nowait()
                if event == "orientation":
                    self._handle_orientation(value)
                elif event == "status":
                    self._handle_status(value)
                elif event == "connected":
                    self._set_status("SENSOR SEARCH", "#8a6500")
                    self.details_var.set(
                        "USB port open; waiting for WT901 telemetry. "
                        "Keep Arduino Serial Monitor closed."
                    )
                elif event == "unrecognized":
                    self._set_status("BAD USB DATA", "#a05a00")
                    self.details_var.set(
                        "Unrecognized serial text. Another reader may be "
                        f"splitting the stream: {value}"
                    )
                elif event == "error":
                    self.details_var.set(f"Serial error: {value}")
                    self._disconnect()
                elif event == "disconnected" and self.worker is not None:
                    self._disconnect()
        except queue.Empty:
            pass

        if self.worker is not None and self.last_data_at > 0.0:
            age = time.monotonic() - self.last_data_at
            if age > 0.5:
                self._set_status("STALE", "#a05a00")
            if age > IMU_STALE_SECONDS and self.imu_control_enabled:
                self._disable_control("IMU data became stale")

        self.root.after(30, self._poll_events)

    def _handle_orientation(self, record: OrientationRecord) -> None:
        self.last_record = record
        self.last_data_at = time.monotonic()
        self.sensor_state = "LIVE"
        self._set_status("LIVE", "#19733a")

        sensor_q = quat_from_euler(record.roll, record.pitch, record.yaw)
        self.current_platform_q = quat_normalize(quat_multiply(
            quat_multiply(self.mount_q, sensor_q),
            quat_conjugate(self.mount_q),
        ))
        self.display_q = quat_normalize(quat_multiply(
            quat_conjugate(self.reference_q), self.current_platform_q
        ))

        wrapped = quat_to_euler(self.display_q)
        displayed = []
        for index, value in enumerate(wrapped):
            unwrapped = unwrap_angle(self.unwrapped[index], value)
            self.unwrapped[index] = unwrapped
            displayed.append(unwrapped)
            self.angle_vars[index].set(f"{unwrapped:8.3f}°")

        self.details_var.set(
            f"Teensy {record.teensy_ms} ms | sensor baud {record.baud} | "
            f"valid frames {record.valid_frames} | "
            f"checksum errors {record.checksum_errors}"
        )
        self._draw_plate()
        self._record(record, displayed)
        self._maybe_publish_pose()

    def _handle_status(self, status: dict) -> None:
        state = status["state"]
        if state == "SEARCHING":
            self._set_status("SENSOR SEARCH", "#8a6500")
        elif state == "STALE":
            self._set_status("STALE", "#a05a00")
            self._disable_control("IMU reported stale data")
        self.details_var.set(
            f"Sensor {state.lower()} | baud probe {status['baud']} | "
            f"valid frames {status['valid_frames']} | "
            f"checksum errors {status['checksum_errors']}"
        )

    def _set_status(self, text: str, color: str) -> None:
        self.status_label.configure(text=text, bg=color)

    def _apply_mount(self) -> None:
        try:
            values = [float(value.get()) for value in self.mount_vars]
        except ValueError:
            messagebox.showerror("Mount rotation", "Enter numeric angles.")
            return
        self.mount_q = quat_from_euler(*values)
        self.reference_q = (1.0, 0.0, 0.0, 0.0)
        self.reference_set = False
        self.unwrapped = [None, None, None]
        self._disable_control("Mount changed; set a new reference")

    def _set_reference(self) -> None:
        if self.last_record is None:
            return
        self.reference_q = self.current_platform_q
        self.reference_set = True
        self.unwrapped = [0.0, 0.0, 0.0]
        self.last_command_q = None
        self.command_var.set("Reference set. Control remains disabled.")

    def _reset_reference(self) -> None:
        self.reference_q = (1.0, 0.0, 0.0, 0.0)
        self.reference_set = False
        self.unwrapped = [None, None, None]
        self._disable_control("Reference reset")

    def _control_settings(self) -> tuple[float, float, float, float, float]:
        try:
            values = (
                float(self.height_var.get()),
                float(self.max_roll_var.get()),
                float(self.max_pitch_var.get()),
                float(self.min_change_var.get()),
                float(self.publish_rate_var.get()),
            )
        except ValueError as error:
            raise ValueError("All IMU control settings must be numeric.") from error
        height, max_roll, max_pitch, min_change, publish_rate = values
        if height <= 0.0:
            raise ValueError("Height must be greater than zero.")
        if max_roll <= 0.0 or max_pitch <= 0.0:
            raise ValueError("Roll and pitch limits must be greater than zero.")
        if min_change < 0.0 or publish_rate <= 0.0:
            raise ValueError("Min change cannot be negative and Max Hz must be positive.")
        return values

    def _enable_control(self) -> None:
        if self.worker is None or self.last_record is None:
            messagebox.showerror("IMU control", "Connect to a live IMU first.")
            return
        if time.monotonic() - self.last_data_at > IMU_STALE_SECONDS:
            messagebox.showerror("IMU control", "IMU telemetry is stale.")
            return
        if not self.reference_set:
            messagebox.showerror(
                "IMU control", "Place the IMU at neutral and click Set Reference first."
            )
            return
        try:
            self._control_settings()
        except ValueError as error:
            messagebox.showerror("IMU control", str(error))
            return
        if not messagebox.askyesno(
            "Enable IMU control",
            "Confirm that the YOLO/object-tracking pose publisher is stopped, "
            "the platform is clear, and an emergency STOP is available.\n\n"
            "Enable IMU compensation on /desired_pose?",
        ):
            return
        try:
            self.ros_publisher.start()
        except RuntimeError as error:
            messagebox.showerror("ROS 2", str(error))
            return
        self.imu_control_enabled = True
        self.last_pose_publish_at = 0.0
        self.last_command_q = None
        self.control_status_var.set("CONTROL ACTIVE")
        self.control_status_label.configure(bg="#19733a")
        self.command_var.set("Waiting to publish the first compensation pose.")

    def _disable_control(self, reason: str = "Disabled by user") -> None:
        was_enabled = self.imu_control_enabled
        self.imu_control_enabled = False
        self.last_command_q = None
        if hasattr(self, "control_status_var"):
            self.control_status_var.set("MONITOR ONLY")
            self.control_status_label.configure(bg="#555555")
            if was_enabled or reason != "Disabled by user":
                self.command_var.set(
                    f"Publishing stopped: {reason}. No neutral pose was sent."
                )

    def _maybe_publish_pose(self) -> None:
        if not self.imu_control_enabled:
            return
        try:
            height, max_roll, max_pitch, min_change, publish_rate = (
                self._control_settings()
            )
            # Stabilization requests the inverse of the reference-relative IMU
            # rotation. Limits are applied in platform roll/pitch/yaw axes.
            compensation_q = quat_conjugate(self.display_q)
            roll, pitch, yaw = quat_to_euler(compensation_q)
            roll = max(-max_roll, min(max_roll, roll))
            pitch = max(-max_pitch, min(max_pitch, pitch))
            yaw = (max(-DEFAULT_MAX_YAW_DEG,
                       min(DEFAULT_MAX_YAW_DEG, yaw))
                   if self.yaw_control_var.get() else 0.0)
            command_q = quat_from_euler(roll, pitch, yaw)

            now = time.monotonic()
            if now - self.last_pose_publish_at < 1.0 / publish_rate:
                return
            if (self.last_command_q is not None and
                    quat_angle_degrees(self.last_command_q, command_q) < min_change):
                return

            self.ros_publisher.publish(height, command_q)
            self.last_pose_publish_at = now
            self.last_command_q = command_q
            self.command_var.set(
                f"Published z={height:.3f} m | roll={roll:+.2f}° "
                f"pitch={pitch:+.2f}° yaw={yaw:+.2f}°"
            )
        except (RuntimeError, ValueError) as error:
            self._disable_control(f"publish error: {error}")
            messagebox.showerror("IMU control", str(error))

    def _project(self, vector: Vector) -> tuple[float, float]:
        width = max(self.canvas.winfo_width(), 500)
        height = max(self.canvas.winfo_height(), 350)
        scale = min(width, height) * 0.20
        x, y, z = vector
        # Camera is above and behind the platform. Positive Y is drawn left.
        return (
            width * 0.5 - y * scale,
            height * 0.53 - (0.75 * z + 0.34 * x) * scale,
        )

    def _draw_plate(self) -> None:
        self.canvas.delete("all")
        points = []
        for index in range(72):
            angle = 2.0 * math.pi * index / 72
            local = (1.65 * math.cos(angle), 1.65 * math.sin(angle), 0.0)
            points.extend(self._project(quat_rotate(self.display_q, local)))
        self.canvas.create_polygon(
            points, fill="#265777", outline="#9bd8f4", width=3
        )

        origin = self._project((0.0, 0.0, 0.0))
        axes = (
            ((1.9, 0.0, 0.0), "X FWD", "#ff5d5d"),
            ((0.0, 1.9, 0.0), "Y LEFT", "#63db75"),
            ((0.0, 0.0, 1.9), "Z UP", "#5da2ff"),
        )
        for endpoint, label, color in axes:
            rotated = quat_rotate(self.display_q, endpoint)
            projected = self._project(rotated)
            self.canvas.create_line(
                *origin, *projected, fill=color, width=4, arrow=tk.LAST
            )
            self.canvas.create_text(
                projected[0], projected[1] - 12,
                text=label, fill=color, font=("TkDefaultFont", 10, "bold")
            )

        # Yellow marker makes rotation about Z (yaw) immediately visible.
        forward = self._project(quat_rotate(self.display_q, (1.65, 0.0, 0.0)))
        self.canvas.create_oval(
            forward[0] - 8, forward[1] - 8,
            forward[0] + 8, forward[1] + 8,
            fill="#ffd34d", outline="white", width=2
        )

    def _toggle_recording(self) -> None:
        if self.csv_file is not None:
            self._stop_recording()
            return

        path = filedialog.asksaveasfilename(
            title="Record WT901 data",
            defaultextension=".csv",
            filetypes=(("CSV files", "*.csv"), ("All files", "*.*")),
        )
        if not path:
            return

        self.csv_file = open(path, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow((
            "pc_time_utc", "teensy_ms",
            "raw_roll_deg", "raw_pitch_deg", "raw_yaw_deg",
            "display_roll_deg", "display_pitch_deg", "display_yaw_deg",
            "status", "sensor_baud", "valid_frames", "checksum_errors",
        ))
        self.record_button.configure(text="Stop CSV")

    def _record(self, record: OrientationRecord, displayed: list[float]) -> None:
        if self.csv_writer is None:
            return
        self.csv_writer.writerow((
            datetime.now(timezone.utc).isoformat(),
            record.teensy_ms,
            record.roll, record.pitch, record.yaw,
            *displayed,
            record.status, record.baud,
            record.valid_frames, record.checksum_errors,
        ))
        self.csv_file.flush()

    def _stop_recording(self) -> None:
        if self.csv_file is not None:
            self.csv_file.close()
        self.csv_file = None
        self.csv_writer = None
        self.record_button.configure(text="Start CSV")

    def _close(self) -> None:
        self._stop_recording()
        self._disable_control("Application closing")
        self.ros_publisher.shutdown()
        self._disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    WT901Gui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
