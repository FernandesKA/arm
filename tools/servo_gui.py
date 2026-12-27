#!/usr/bin/env python3
"""Tkinter GUI for controlling the STM32 servo firmware over UART.

Requires pyserial:
    python3 -m pip install pyserial

Frame format (protocol v2):
    AA 55 | CMD | LEN | SEQ | PAYLOAD[LEN] | CRC16_LO CRC16_HI
CRC16-CCITT-FALSE over CMD + LEN + SEQ + PAYLOAD.
"""

import queue
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from tkinter.scrolledtext import ScrolledText

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("pyserial is required: python3 -m pip install pyserial", file=sys.stderr)
    sys.exit(1)

SYNC0 = 0xAA
SYNC1 = 0x55
MAX_PAYLOAD = 16
RESPONSE_FLAG = 0x80

CMD_SET_TARGET = 0x01
CMD_GET_TARGET = 0x02
CMD_PING = 0x03
CMD_GET_STATUS = 0x04
CMD_STOP = 0x05
CMD_EMERGENCY_STOP = 0x06
CMD_CLEAR_ESTOP = 0x07
CMD_SET_SPEED = 0x08
CMD_GET_SPEED = 0x09
CMD_SET_CALIBRATION = 0x0A
CMD_GET_CALIBRATION = 0x0B
CMD_SET_CAL_MODE = 0x0C
CMD_GET_VERSION = 0x0D
CMD_MOVE_ALL = 0x0E
CMD_RESET_CALIBRATION = 0x0F
CMD_TRAJ_POINT = 0x10
CMD_TRAJ_START = 0x11
CMD_TRAJ_CLEAR = 0x12
CMD_SET_TELEMETRY = 0x13
CMD_SAVE_CONFIG = 0x14
CMD_SET_WATCHDOG = 0x15
CMD_GET_WATCHDOG = 0x16
CMD_SET_LOAD_LIMIT = 0x17
CMD_GET_LOAD_LIMIT = 0x18
CMD_STEPPER_TARGET = 0x19
CMD_STEPPER_GET_STATUS = 0x1A
CMD_STEPPER_SET_SPEED = 0x1B
CMD_STEPPER_STOP = 0x1C
CMD_STEPPER_ENABLE = 0x1D
CMD_STEPPER_SET_ZERO = 0x1E
CMD_STEPPER_TARGET_DEG = 0x1F
CMD_STEPPER_GET_ANGLE = 0x20
CMD_GET_DIAG = 0x21
CMD_STEPPER_SET_LIMITS = 0x22
CMD_STEPPER_SET_STEPS_PER_REV = 0x23
CMD_STEPPER_SET_RESTORE = 0x24
CMD_STEPPER_GET_CONFIG = 0x25

RESET_CAUSE_TEXT = [
    (0x01, "IWDG"),
    (0x02, "WWDG"),
    (0x04, "software"),
    (0x08, "power-on"),
    (0x10, "pin-reset"),
    (0x20, "brown-out"),
]

STATUS_TEXT = {
    0x00: "OK",
    0x01: "invalid command",
    0x02: "invalid length",
    0x03: "invalid channel",
    0x04: "invalid angle",
    0x05: "busy",
    0x06: "emergency stop active",
    0x07: "flash error",
    0x08: "invalid calibration",
    0x09: "invalid speed",
    0x0A: "trajectory empty",
    0x0B: "trajectory full",
    0x0C: "invalid value",
}

STATUS_FLAG_TEXT = [
    (0x01, "self-test"),
    (0x02, "e-stop"),
    (0x04, "link-timeout"),
    (0x08, "pwm-off"),
    (0x10, "default-calibration"),
    (0x20, "calibration-mode"),
    (0x40, "watchdog-timeout"),
]

SERVO_COUNT = 4
BAUDRATE = 115200
ACK_TIMEOUT_S = 0.25
MAX_RETRIES = 3


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(cmd: int, payload: bytes = b"", seq: int = 0) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = bytes([cmd, len(payload), seq & 0xFF]) + payload
    crc = crc16_ccitt_false(body)
    return bytes([SYNC0, SYNC1]) + body + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def status_name(status: int) -> str:
    return STATUS_TEXT.get(status, f"unknown status 0x{status:02X}")


def flags_name(flags: int) -> str:
    names = [name for bit, name in STATUS_FLAG_TEXT if flags & bit]
    return ", ".join(names) if names else "none"


class ServoGui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("STM32 Servo Control")
        self.root.geometry("1080x820")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.ser = None
        self.connected = False
        self.write_lock = threading.Lock()
        self.rx_queue: queue.Queue = queue.Queue()

        self.tx_seq = 0
        self.pending = {}
        self.telemetry_interval_ms = 0
        self.last_status_log_time = 0.0
        self.last_current = [90] * SERVO_COUNT
        self.pending_capture = None
        self.traj_points_queued = 0

        self.port_var = tk.StringVar()
        self.connect_button_text = tk.StringVar(value="Connect")
        self.angle_vars = [tk.IntVar(value=90) for _ in range(SERVO_COUNT)]
        self.angle_labels = []
        self.slider_send_ids = [None] * SERVO_COUNT

        channel_values = [f"CH{i}" for i in range(1, SERVO_COUNT + 1)]
        self._channel_values = channel_values
        self.speed_channel_var = tk.StringVar(value="CH1")
        self.speed_var = tk.StringVar(value="5")
        self.cal_channel_var = tk.StringVar(value="CH1")
        self.cal_min_var = tk.StringVar(value="0")
        self.cal_max_var = tk.StringVar(value="180")
        self.cal_center_var = tk.StringVar(value="90")
        self.cal_mode_var = tk.BooleanVar(value=False)
        self.mode_label_var = tk.StringVar(value="Mode: normal (scaled 0..180)")
        self.traj_duration_var = tk.StringVar(value="1000")
        self.traj_count_var = tk.StringVar(value="Queued points: 0")
        self.telemetry_var = tk.StringVar(value="0")
        self.stepper_target_var = tk.StringVar(value="0")
        self.stepper_deg_var = tk.StringVar(value="90")
        self.stepper_speed_var = tk.StringVar(value="3")
        self.stepper_min_deg_var = tk.StringVar(value="-360")
        self.stepper_max_deg_var = tk.StringVar(value="360")
        self.stepper_steps_per_rev_var = tk.StringVar(value="4096")
        self.stepper_restore_var = tk.BooleanVar(value=False)
        self.stepper_status_var = tk.StringVar(value="Stepper: unknown")
        self.stepper_pos_mdeg = None
        self.stepper_target_mdeg = None
        self.stepper_pos_steps = None
        self.stepper_target_steps = None
        self.stepper_busy = None
        self.stepper_enabled = None
        self.stepper_period = None
        self.keepalive_after_id = None
        self.keepalive_seq = None

        self._build_ui()
        self._refresh_ports()
        self._poll_rx_queue()

    def _build_ui(self) -> None:
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill=tk.X)

        ttk.Label(top, text="Port:").pack(side=tk.LEFT)
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=20, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(4, 4))

        ttk.Button(top, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, padx=2)
        ttk.Label(top, text=f"{BAUDRATE} baud").pack(side=tk.LEFT, padx=(10, 4))

        self.connect_button = ttk.Button(top, textvariable=self.connect_button_text, command=self.toggle_connection)
        self.connect_button.pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Ping", command=self.send_ping).pack(side=tk.LEFT, padx=2)
        ttk.Button(top, text="Version", command=self.get_version).pack(side=tk.LEFT, padx=2)
        ttk.Checkbutton(
            top, text="Calibration mode", variable=self.cal_mode_var,
            command=self.toggle_calibration_mode
        ).pack(side=tk.LEFT, padx=(10, 2))

        ttk.Label(self.root, textvariable=self.mode_label_var, padding=(10, 0)).pack(fill=tk.X)

        servos = ttk.LabelFrame(self.root, text="Servo targets", padding=10)
        servos.pack(fill=tk.X, padx=8, pady=6)

        for index in range(SERVO_COUNT):
            row = ttk.Frame(servos)
            row.pack(fill=tk.X, pady=4)

            ttk.Label(row, text=f"CH{index + 1}", width=5).pack(side=tk.LEFT)
            scale = ttk.Scale(
                row, from_=0, to=180, orient=tk.HORIZONTAL, length=720,
                variable=self.angle_vars[index],
                command=lambda value, i=index: self._on_slider(i, value),
            )
            scale.pack(side=tk.LEFT, padx=6)

            value_label = ttk.Label(row, text="90°", width=5, anchor=tk.E)
            value_label.pack(side=tk.LEFT, padx=(4, 4))
            self.angle_labels.append(value_label)

        actions = ttk.Frame(self.root, padding=(8, 0))
        actions.pack(fill=tk.X)

        ttk.Button(actions, text="Send all targets", command=self.send_all_targets).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="Center all (90°)", command=self.center_all).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="Read all targets", command=self.read_all_targets).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="STOP", command=self.send_stop).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="E-STOP", command=self.send_emergency_stop).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="Clear E-STOP", command=self.send_clear_estop).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="Status", command=self.get_status).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="Diag", command=self.get_diag).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="Clear log", command=self.clear_log).pack(side=tk.RIGHT, padx=2)

        advanced = ttk.LabelFrame(self.root, text="Speed, telemetry & calibration", padding=6)
        advanced.pack(fill=tk.X, padx=8, pady=4)

        speed_row = ttk.Frame(advanced)
        speed_row.pack(fill=tk.X, pady=2)
        ttk.Label(speed_row, text="Speed:").pack(side=tk.LEFT)
        ttk.Combobox(
            speed_row, textvariable=self.speed_channel_var, values=self._channel_values,
            width=5, state="readonly"
        ).pack(side=tk.LEFT, padx=(4, 4))
        ttk.Entry(speed_row, textvariable=self.speed_var, width=6).pack(side=tk.LEFT)
        ttk.Label(speed_row, text="ms/deg").pack(side=tk.LEFT, padx=(4, 8))
        ttk.Button(speed_row, text="Set speed", command=self.send_speed).pack(side=tk.LEFT, padx=2)
        ttk.Button(speed_row, text="Get speed", command=self.get_speed).pack(side=tk.LEFT, padx=2)
        ttk.Button(speed_row, text="Save config", command=self.save_config).pack(side=tk.LEFT, padx=(12, 2))

        ttk.Label(speed_row, text="Telemetry ms:").pack(side=tk.LEFT, padx=(14, 4))
        ttk.Entry(speed_row, textvariable=self.telemetry_var, width=7).pack(side=tk.LEFT)
        ttk.Button(speed_row, text="Set telemetry", command=self.send_telemetry).pack(side=tk.LEFT, padx=2)

        cal_row = ttk.Frame(advanced)
        cal_row.pack(fill=tk.X, pady=2)
        ttk.Label(cal_row, text="Calibration:").pack(side=tk.LEFT)
        ttk.Combobox(
            cal_row, textvariable=self.cal_channel_var, values=self._channel_values,
            width=5, state="readonly"
        ).pack(side=tk.LEFT, padx=(4, 4))
        ttk.Label(cal_row, text="min").pack(side=tk.LEFT)
        ttk.Entry(cal_row, textvariable=self.cal_min_var, width=5).pack(side=tk.LEFT, padx=(2, 6))
        ttk.Label(cal_row, text="max").pack(side=tk.LEFT)
        ttk.Entry(cal_row, textvariable=self.cal_max_var, width=5).pack(side=tk.LEFT, padx=(2, 6))
        ttk.Label(cal_row, text="center").pack(side=tk.LEFT)
        ttk.Entry(cal_row, textvariable=self.cal_center_var, width=5).pack(side=tk.LEFT, padx=(2, 8))
        ttk.Button(cal_row, text="Save calibration", command=self.send_calibration).pack(side=tk.LEFT, padx=2)
        ttk.Button(cal_row, text="Read calibration", command=self.read_calibration).pack(side=tk.LEFT, padx=2)
        ttk.Button(cal_row, text="Reset all calibration", command=self.reset_calibration).pack(side=tk.LEFT, padx=2)

        wizard_row = ttk.Frame(advanced)
        wizard_row.pack(fill=tk.X, pady=2)
        ttk.Label(wizard_row, text="Calibration wizard (requires Calibration mode):").pack(side=tk.LEFT)
        ttk.Button(
            wizard_row, text="Min <- current",
            command=lambda: self._capture_calibration("min")
        ).pack(side=tk.LEFT, padx=(8, 2))
        ttk.Button(
            wizard_row, text="Center <- current",
            command=lambda: self._capture_calibration("center")
        ).pack(side=tk.LEFT, padx=2)
        ttk.Button(
            wizard_row, text="Max <- current",
            command=lambda: self._capture_calibration("max")
        ).pack(side=tk.LEFT, padx=2)

        traj_frame = ttk.LabelFrame(self.root, text="Trajectory", padding=6)
        traj_frame.pack(fill=tk.X, padx=8, pady=4)
        ttk.Label(traj_frame, text="Point duration ms:").pack(side=tk.LEFT)
        ttk.Entry(traj_frame, textvariable=self.traj_duration_var, width=7).pack(side=tk.LEFT, padx=(4, 8))
        ttk.Button(traj_frame, text="Append current targets", command=self.traj_append_point).pack(side=tk.LEFT, padx=2)
        ttk.Button(traj_frame, text="Play trajectory", command=self.traj_start).pack(side=tk.LEFT, padx=2)
        ttk.Button(traj_frame, text="Clear trajectory", command=self.traj_clear).pack(side=tk.LEFT, padx=2)
        ttk.Label(traj_frame, textvariable=self.traj_count_var).pack(side=tk.LEFT, padx=(12, 2))

        stepper_frame = ttk.LabelFrame(self.root, text="Stepper (ULN2003AN, PA0..PA3)", padding=6)
        stepper_frame.pack(fill=tk.X, padx=8, pady=4)

        stepper_row1 = ttk.Frame(stepper_frame)
        stepper_row1.pack(fill=tk.X, pady=2)
        ttk.Label(stepper_row1, text="Target deg:").pack(side=tk.LEFT)
        ttk.Entry(stepper_row1, textvariable=self.stepper_deg_var, width=8).pack(side=tk.LEFT, padx=(4, 6))
        ttk.Button(stepper_row1, text="Move °", command=self.stepper_move_deg).pack(side=tk.LEFT, padx=2)
        ttk.Button(stepper_row1, text="Set 0°", command=self.stepper_set_zero).pack(side=tk.LEFT, padx=(8, 2))
        ttk.Button(stepper_row1, text="Status", command=self.stepper_get_status).pack(side=tk.LEFT, padx=2)
        ttk.Button(stepper_row1, text="Stop / release", command=self.stepper_stop).pack(side=tk.LEFT, padx=2)
        ttk.Button(stepper_row1, text="Enable hold", command=lambda: self.stepper_enable(1)).pack(side=tk.LEFT, padx=2)
        ttk.Button(stepper_row1, text="Disable", command=lambda: self.stepper_enable(0)).pack(side=tk.LEFT, padx=2)

        stepper_row2 = ttk.Frame(stepper_frame)
        stepper_row2.pack(fill=tk.X, pady=2)
        ttk.Label(stepper_row2, text="Target half-steps:").pack(side=tk.LEFT)
        ttk.Entry(stepper_row2, textvariable=self.stepper_target_var, width=8).pack(side=tk.LEFT, padx=(4, 6))
        ttk.Button(stepper_row2, text="Move steps", command=self.stepper_move).pack(side=tk.LEFT, padx=2)
        ttk.Label(stepper_row2, text="ms/half-step:").pack(side=tk.LEFT, padx=(12, 2))
        ttk.Entry(stepper_row2, textvariable=self.stepper_speed_var, width=5).pack(side=tk.LEFT, padx=(2, 4))
        ttk.Button(stepper_row2, text="Set speed", command=self.stepper_set_speed).pack(side=tk.LEFT, padx=2)

        stepper_row3 = ttk.Frame(stepper_frame)
        stepper_row3.pack(fill=tk.X, pady=2)
        ttk.Label(stepper_row3, text="Limits deg:").pack(side=tk.LEFT)
        ttk.Entry(stepper_row3, textvariable=self.stepper_min_deg_var, width=7).pack(side=tk.LEFT, padx=(4, 2))
        ttk.Label(stepper_row3, text="..").pack(side=tk.LEFT)
        ttk.Entry(stepper_row3, textvariable=self.stepper_max_deg_var, width=7).pack(side=tk.LEFT, padx=(2, 4))
        ttk.Button(stepper_row3, text="Set limits", command=self.stepper_set_limits).pack(side=tk.LEFT, padx=2)
        ttk.Label(stepper_row3, text="half-steps/rev:").pack(side=tk.LEFT, padx=(10, 2))
        ttk.Entry(stepper_row3, textvariable=self.stepper_steps_per_rev_var, width=6).pack(side=tk.LEFT, padx=(2, 4))
        ttk.Button(
            stepper_row3, text="Set steps/rev", command=self.stepper_set_steps_per_rev
        ).pack(side=tk.LEFT, padx=2)
        ttk.Checkbutton(
            stepper_row3, text="Restore pos on boot", variable=self.stepper_restore_var,
            command=self.stepper_set_restore
        ).pack(side=tk.LEFT, padx=(10, 2))
        ttk.Button(stepper_row3, text="Get config", command=self.stepper_get_config).pack(side=tk.LEFT, padx=2)

        ttk.Label(stepper_frame, textvariable=self.stepper_status_var).pack(fill=tk.X, pady=(2, 0))

        log_frame = ttk.LabelFrame(self.root, text="Log", padding=6)
        log_frame.pack(fill=tk.BOTH, expand=True, padx=8, pady=8)

        self.log_text = ScrolledText(log_frame, height=14, state=tk.DISABLED, font=("monospace", 9))
        self.log_text.pack(fill=tk.BOTH, expand=True)

        self.log("Ready. Select a serial port and connect.")

    def _refresh_ports(self) -> None:
        ports = [port.device for port in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])
        elif not ports:
            self.port_var.set("")

    def _on_slider(self, index: int, value: str) -> None:
        try:
            angle = int(round(float(value)))
        except ValueError:
            return
        self.angle_vars[index].set(angle)
        self.angle_labels[index].configure(text=f"{angle}°")

        # Debounce slider updates: send once the user pauses dragging.
        if self.connected:
            pending = self.slider_send_ids[index]
            if pending is not None:
                self.root.after_cancel(pending)
            self.slider_send_ids[index] = self.root.after(
                150, lambda i=index: self._send_slider_target(i)
            )

    def _send_slider_target(self, index: int) -> None:
        self.slider_send_ids[index] = None
        if self.connected:
            self.send_target(index + 1, self.angle_vars[index].get())

    def _set_angle_ui(self, channel: int, angle: int) -> None:
        index = channel - 1
        if not 0 <= index < SERVO_COUNT:
            return
        self.angle_vars[index].set(angle)
        self.angle_labels[index].configure(text=f"{angle}°")

    def log(self, text: str) -> None:
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, f"[{timestamp}] {text}\n")
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def clear_log(self) -> None:
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.delete("1.0", tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def toggle_connection(self) -> None:
        if self.connected:
            self.disconnect()
        else:
            self.connect()

    def connect(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("Serial port", "No serial port selected")
            return

        try:
            ser = serial.Serial(port, BAUDRATE, timeout=0.05, write_timeout=0.2)
        except serial.SerialException as exc:
            self.log(f"Connect failed: {exc}")
            messagebox.showerror("Serial port", str(exc))
            return

        self.ser = ser
        self.connected = True
        self.pending.clear()
        self.tx_seq = 0
        self.connect_button_text.set("Disconnect")
        self.port_combo.configure(state=tk.DISABLED)
        self.log(f"Connected to {port} at {BAUDRATE} baud")

        reader = threading.Thread(target=self._reader_loop, args=(ser,), daemon=True)
        reader.start()
        self.root.after(150, self.get_status)
        self._schedule_keepalive()

    def _schedule_keepalive(self) -> None:
        if self.keepalive_after_id is not None:
            self.root.after_cancel(self.keepalive_after_id)
        self.keepalive_after_id = None
        if self.connected:
            self.keepalive_after_id = self.root.after(1000, self._send_keepalive)

    def _send_keepalive(self) -> None:
        self.keepalive_after_id = None
        if not self.connected:
            return
        seq = self._next_seq()
        frame = build_frame(CMD_PING, b"", seq)
        if self._write_raw(frame):
            self.keepalive_seq = seq
        self._schedule_keepalive()

    def disconnect(self) -> None:
        self.connected = False
        if self.keepalive_after_id is not None:
            self.root.after_cancel(self.keepalive_after_id)
            self.keepalive_after_id = None
        self.pending.clear()
        ser = self.ser
        self.ser = None
        if ser is not None:
            try:
                ser.close()
            except serial.SerialException:
                pass
        self.connect_button_text.set("Connect")
        self.port_combo.configure(state="readonly")
        self.log("Disconnected")

    def _reader_loop(self, ser: serial.Serial) -> None:
        buffer = bytearray()
        while self.connected and self.ser is ser:
            try:
                data = ser.read(64)
            except (serial.SerialException, OSError) as exc:
                if self.connected:
                    self.rx_queue.put(("log", f"Serial read error: {exc}"))
                    self.rx_queue.put(("disconnected", None))
                break

            if not data:
                continue
            buffer.extend(data)
            self._extract_frames(buffer)

    def _extract_frames(self, buffer: bytearray) -> None:
        while True:
            sync_index = buffer.find(bytes([SYNC0, SYNC1]))
            if sync_index < 0:
                if len(buffer) > 1:
                    del buffer[:-1]
                return
            if sync_index > 0:
                del buffer[:sync_index]
            if len(buffer) < 5:
                return

            payload_len = buffer[3]
            if payload_len > MAX_PAYLOAD:
                del buffer[0]
                continue

            total_len = 7 + payload_len
            if len(buffer) < total_len:
                return

            frame = bytes(buffer[:total_len])
            expected_crc = crc16_ccitt_false(frame[2:5 + payload_len])
            actual_crc = frame[5 + payload_len] | (frame[6 + payload_len] << 8)
            if expected_crc != actual_crc:
                self.rx_queue.put(("log", f"RX CRC error: {frame.hex(' ')}"))
                del buffer[0]
                continue

            del buffer[:total_len]
            self.rx_queue.put(("frame", frame[2], frame[5:5 + payload_len], frame[4]))

    def _next_seq(self) -> int:
        seq = self.tx_seq
        self.tx_seq = (self.tx_seq + 1) & 0xFF
        return seq

    def _write_raw(self, frame: bytes) -> bool:
        ser = self.ser
        if not self.connected or ser is None:
            return False
        try:
            with self.write_lock:
                ser.write(frame)
            return True
        except serial.SerialException as exc:
            self.log(f"Write failed: {exc}")
            return False

    def _send_frame(self, cmd: int, payload: bytes = b"") -> bool:
        if not self.connected or self.ser is None:
            self.log("Not connected")
            return False

        seq = self._next_seq()
        frame = build_frame(cmd, payload, seq)
        if not self._write_raw(frame):
            return False

        self.pending[seq] = {
            "cmd": cmd,
            "payload": payload,
            "frame": frame,
            "sent_at": time.monotonic(),
            "retries": 0,
        }
        self.log(f"TX seq={seq:02X} {frame.hex(' ')}")
        return True

    def _check_pending_retries(self) -> None:
        now = time.monotonic()
        for seq in list(self.pending.keys()):
            entry = self.pending.get(seq)
            if entry is None:
                continue
            if now - entry["sent_at"] < ACK_TIMEOUT_S:
                continue
            if entry["retries"] >= MAX_RETRIES:
                self.log(f"Timeout seq={seq:02X} cmd=0x{entry['cmd']:02X}")
                del self.pending[seq]
            else:
                entry["retries"] += 1
                entry["sent_at"] = now
                self._write_raw(entry["frame"])
                self.log(f"Retry seq={seq:02X} ({entry['retries']}/{MAX_RETRIES})")

    def send_target(self, channel: int, angle: int) -> None:
        if not 1 <= channel <= SERVO_COUNT:
            return
        angle = max(0, min(180, int(angle)))
        self._set_angle_ui(channel, angle)
        if self._send_frame(CMD_SET_TARGET, bytes([channel, angle])):
            self.log(f"Set CH{channel} -> {angle}°")

    def send_all_targets(self) -> None:
        angles = [self.angle_vars[i].get() for i in range(SERVO_COUNT)]
        if self._send_frame(CMD_MOVE_ALL, bytes(angles)):
            self.log(f"Move all -> {angles}")

    def center_all(self) -> None:
        for index in range(SERVO_COUNT):
            self._set_angle_ui(index + 1, 90)
        self.send_all_targets()

    def read_all_targets(self) -> None:
        for channel in range(1, SERVO_COUNT + 1):
            if self._send_frame(CMD_GET_TARGET, bytes([channel])):
                self.log(f"Get CH{channel} target")

    def send_ping(self) -> None:
        if self._send_frame(CMD_PING, b""):
            self.log("Ping")

    def stepper_move(self) -> None:
        try:
            target = int(self.stepper_target_var.get(), 0)
        except ValueError:
            self.log("Invalid stepper target")
            return
        if self._send_frame(CMD_STEPPER_TARGET, struct.pack("<i", target)):
            self.log(f"Stepper -> {target} half-steps")

    def stepper_move_deg(self) -> None:
        try:
            degrees = float(self.stepper_deg_var.get().replace(",", "."))
        except ValueError:
            self.log("Invalid stepper target angle")
            return
        mdeg = int(round(degrees * 1000.0))
        if self._send_frame(CMD_STEPPER_TARGET_DEG, struct.pack("<i", mdeg)):
            self.log(f"Stepper -> {degrees:.3f}°")

    def _refresh_stepper_label(self) -> None:
        parts = []
        if self.stepper_pos_mdeg is not None:
            parts.append(f"pos={self.stepper_pos_mdeg / 1000.0:.2f}°")
        if self.stepper_target_mdeg is not None:
            parts.append(f"target={self.stepper_target_mdeg / 1000.0:.2f}°")
        if self.stepper_pos_steps is not None:
            parts.append(f"pos_steps={self.stepper_pos_steps}")
        if self.stepper_target_steps is not None:
            parts.append(f"target_steps={self.stepper_target_steps}")
        if self.stepper_busy is not None:
            parts.append("moving" if self.stepper_busy else "idle")
        if self.stepper_enabled is not None:
            parts.append("coils on" if self.stepper_enabled else "coils off")
        if self.stepper_period is not None:
            parts.append(f"{self.stepper_period} ms/half-step")
        self.stepper_status_var.set("Stepper: " + ", ".join(parts) if parts else "Stepper: unknown")

    def stepper_get_status(self) -> None:
        if self._send_frame(CMD_STEPPER_GET_STATUS, b""):
            self.log("Get stepper status")
        if self._send_frame(CMD_STEPPER_GET_ANGLE, b""):
            pass

    def stepper_set_speed(self) -> None:
        try:
            period = int(self.stepper_speed_var.get(), 0)
        except ValueError:
            self.log("Invalid stepper speed")
            return
        if self._send_frame(CMD_STEPPER_SET_SPEED, struct.pack("<H", period)):
            self.log(f"Stepper speed -> {period} ms/half-step")

    def stepper_stop(self) -> None:
        if self._send_frame(CMD_STEPPER_STOP, b""):
            self.log("Stepper stop")

    def stepper_enable(self, enable: int) -> None:
        if self._send_frame(CMD_STEPPER_ENABLE, bytes([enable])):
            self.log(f"Stepper enable -> {enable}")

    def stepper_set_zero(self) -> None:
        if self._send_frame(CMD_STEPPER_SET_ZERO, b""):
            self.log("Stepper set zero")

    def stepper_set_limits(self) -> None:
        try:
            min_deg = float(self.stepper_min_deg_var.get().replace(",", "."))
            max_deg = float(self.stepper_max_deg_var.get().replace(",", "."))
        except ValueError:
            self.log("Invalid stepper limits")
            return
        min_mdeg = int(round(min_deg * 1000.0))
        max_mdeg = int(round(max_deg * 1000.0))
        if self._send_frame(CMD_STEPPER_SET_LIMITS, struct.pack("<ii", min_mdeg, max_mdeg)):
            self.log(f"Stepper limits -> {min_deg:.3f} .. {max_deg:.3f}°")

    def stepper_set_steps_per_rev(self) -> None:
        try:
            steps_per_rev = int(self.stepper_steps_per_rev_var.get(), 0)
        except ValueError:
            self.log("Invalid steps/rev")
            return
        if self._send_frame(CMD_STEPPER_SET_STEPS_PER_REV, struct.pack("<H", steps_per_rev)):
            self.log(f"Stepper half-steps/rev -> {steps_per_rev}")

    def stepper_set_restore(self) -> None:
        enable = 1 if self.stepper_restore_var.get() else 0
        if self._send_frame(CMD_STEPPER_SET_RESTORE, bytes([enable])):
            self.log(f"Stepper restore position -> {enable} (use Save config to persist)")

    def stepper_get_config(self) -> None:
        if self._send_frame(CMD_STEPPER_GET_CONFIG, b""):
            self.log("Get stepper config")

    def get_version(self) -> None:
        if self._send_frame(CMD_GET_VERSION, b""):
            self.log("Get version")

    def send_stop(self) -> None:
        if self._send_frame(CMD_STOP, b""):
            self.log("STOP")

    def send_emergency_stop(self) -> None:
        if self._send_frame(CMD_EMERGENCY_STOP, b""):
            self.log("EMERGENCY STOP")

    def send_clear_estop(self) -> None:
        if self._send_frame(CMD_CLEAR_ESTOP, b""):
            self.log("Clear E-STOP")

    def get_status(self) -> None:
        if self._send_frame(CMD_GET_STATUS, b""):
            self.log("Get status")

    def get_diag(self) -> None:
        if self._send_frame(CMD_GET_DIAG, b""):
            self.log("Get diagnostics")

    def save_config(self) -> None:
        if self._send_frame(CMD_SAVE_CONFIG, b""):
            self.log("Save config")

    def _update_mode_label(self) -> None:
        if self.cal_mode_var.get():
            self.mode_label_var.set("Mode: calibration (raw 0..180, not scaled)")
        else:
            self.mode_label_var.set("Mode: normal (0..180 scaled to calibrated range)")

    @staticmethod
    def _parse_channel(name: str) -> int:
        try:
            channel = int(name.replace("CH", ""))
        except ValueError:
            return 1
        return max(1, min(SERVO_COUNT, channel))

    def toggle_calibration_mode(self) -> None:
        enable = 1 if self.cal_mode_var.get() else 0
        if self._send_frame(CMD_SET_CAL_MODE, bytes([enable])):
            self.log(f"Calibration mode {'ON' if enable else 'OFF'}")
            self._update_mode_label()
            self.get_status()
        else:
            self.cal_mode_var.set(not self.cal_mode_var.get())

    def send_speed(self) -> None:
        channel = self._parse_channel(self.speed_channel_var.get())
        try:
            period = int(self.speed_var.get())
        except ValueError:
            messagebox.showwarning("Speed", "Speed must be an integer 1..1000 ms/deg")
            return
        if not 1 <= period <= 1000:
            messagebox.showwarning("Speed", "Speed must be 1..1000 ms/deg")
            return
        payload = bytes([channel, period & 0xFF, (period >> 8) & 0xFF])
        if self._send_frame(CMD_SET_SPEED, payload):
            self.log(f"Set CH{channel} speed: {period} ms/deg")

    def get_speed(self) -> None:
        channel = self._parse_channel(self.speed_channel_var.get())
        if self._send_frame(CMD_GET_SPEED, bytes([channel])):
            self.log(f"Get CH{channel} speed")

    def send_calibration(self) -> None:
        channel = self._parse_channel(self.cal_channel_var.get())
        try:
            min_deg = int(self.cal_min_var.get())
            max_deg = int(self.cal_max_var.get())
            center_deg = int(self.cal_center_var.get())
        except ValueError:
            messagebox.showwarning("Calibration", "Calibration values must be integers")
            return
        if not (0 <= min_deg <= center_deg <= max_deg <= 180):
            messagebox.showwarning("Calibration", "Require 0 <= min <= center <= max <= 180")
            return
        payload = bytes([channel, min_deg, max_deg, center_deg])
        if self._send_frame(CMD_SET_CALIBRATION, payload):
            self.log(f"Set CH{channel} calibration: min={min_deg} max={max_deg} center={center_deg}")

    def read_calibration(self) -> None:
        channel = self._parse_channel(self.cal_channel_var.get())
        if self._send_frame(CMD_GET_CALIBRATION, bytes([channel])):
            self.log(f"Get CH{channel} calibration")

    def reset_calibration(self) -> None:
        if messagebox.askyesno("Reset calibration", "Reset all servo calibration to 0/180/90?"):
            if self._send_frame(CMD_RESET_CALIBRATION, bytes([0])):
                self.log("Reset all calibration")

    def _capture_calibration(self, which: str) -> None:
        if not self.connected:
            self.log("Not connected")
            return
        if not self.cal_mode_var.get():
            messagebox.showwarning(
                "Calibration", "Enable Calibration mode before capturing positions"
            )
            return
        self.pending_capture = which
        self.get_status()

    def send_telemetry(self) -> None:
        try:
            interval = int(self.telemetry_var.get())
        except ValueError:
            messagebox.showwarning("Telemetry", "Telemetry interval must be an integer ms")
            return
        if not 0 <= interval <= 65535:
            messagebox.showwarning("Telemetry", "Telemetry interval must be 0..65535 ms")
            return
        payload = bytes([interval & 0xFF, (interval >> 8) & 0xFF])
        if self._send_frame(CMD_SET_TELEMETRY, payload):
            self.telemetry_interval_ms = interval
            self.log(f"Telemetry interval: {interval} ms")

    def traj_append_point(self) -> None:
        try:
            duration = int(self.traj_duration_var.get())
        except ValueError:
            messagebox.showwarning("Trajectory", "Duration must be an integer ms")
            return
        if not 0 <= duration <= 65535:
            messagebox.showwarning("Trajectory", "Duration must be 0..65535 ms")
            return
        angles = [self.angle_vars[i].get() for i in range(SERVO_COUNT)]
        payload = bytes([
            duration & 0xFF, (duration >> 8) & 0xFF,
            angles[0], angles[1], angles[2], angles[3],
        ])
        if self._send_frame(CMD_TRAJ_POINT, payload):
            self.log(f"Trajectory point: {duration} ms, {angles}")

    def traj_start(self) -> None:
        if self._send_frame(CMD_TRAJ_START, b""):
            self.log("Start trajectory")

    def traj_clear(self) -> None:
        if self._send_frame(CMD_TRAJ_CLEAR, b""):
            self.log("Clear trajectory")

    def _poll_rx_queue(self) -> None:
        try:
            while True:
                event = self.rx_queue.get_nowait()
                kind = event[0]

                if kind == "log":
                    self.log(event[1])
                elif kind == "disconnected":
                    if self.connected:
                        self.disconnect()
                elif kind == "frame":
                    self._handle_frame(event[1], event[2], event[3])
        except queue.Empty:
            pass

        self._check_pending_retries()
        self.root.after(50, self._poll_rx_queue)

    def _handle_frame(self, cmd: int, payload: bytes, seq: int) -> None:
        pending_entry = self.pending.get(seq)
        if pending_entry is not None:
            expected_response = RESPONSE_FLAG | pending_entry["cmd"]
            if cmd == expected_response:
                del self.pending[seq]

        if cmd == (RESPONSE_FLAG | CMD_SET_TARGET):
            if len(payload) >= 1:
                self.log(f"Set target response: {status_name(payload[0])}")
            else:
                self.log("Malformed SET_TARGET response")
        elif cmd == (RESPONSE_FLAG | CMD_GET_TARGET):
            if len(payload) >= 3:
                status = payload[0]
                channel = payload[1]
                angle = payload[2]
                if status == 0:
                    self._set_angle_ui(channel, angle)
                    self.log(f"CH{channel} target = {angle}°")
                else:
                    self.log(f"Get target response: {status_name(status)}")
            else:
                self.log("Malformed GET_TARGET response")
        elif cmd == (RESPONSE_FLAG | CMD_PING):
            if seq == self.keepalive_seq:
                self.keepalive_seq = None
            elif len(payload) >= 1:
                self.log(f"Pong: {status_name(payload[0])}")
            else:
                self.log("Malformed PING response")
        elif cmd == (RESPONSE_FLAG | CMD_GET_VERSION):
            if len(payload) >= 6 and payload[0] == 0:
                self.log(
                    f"Protocol v{payload[1]}, firmware {payload[2]}.{payload[3]}.{payload[4]}, "
                    f"channels={payload[5]}"
                )
            elif len(payload) >= 1:
                self.log(f"Get version response: {status_name(payload[0])}")
            else:
                self.log("Malformed GET_VERSION response")
        elif cmd == (RESPONSE_FLAG | CMD_GET_STATUS):
            if len(payload) >= 10:
                status = payload[0]
                if status == 0:
                    flags = payload[1]
                    current = list(payload[2:6])
                    targets = list(payload[6:10])
                    self.last_current = current
                    self.cal_mode_var.set(bool(flags & 0x20))
                    self._update_mode_label()
                    for ch, angle in enumerate(targets, start=1):
                        self._set_angle_ui(ch, angle)

                    if self.pending_capture is not None:
                        channel = self._parse_channel(self.cal_channel_var.get())
                        captured = current[channel - 1]
                        if self.pending_capture == "min":
                            self.cal_min_var.set(str(captured))
                        elif self.pending_capture == "max":
                            self.cal_max_var.set(str(captured))
                        else:
                            self.cal_center_var.set(str(captured))
                        self.log(
                            f"Captured CH{channel} {self.pending_capture} = {captured}° (raw)"
                        )
                        self.pending_capture = None

                    now = time.monotonic()
                    if pending_entry is not None or self.telemetry_interval_ms == 0 or (
                        now - self.last_status_log_time >= 1.0
                    ):
                        self.log(
                            f"Status: flags=0x{flags:02X} ({flags_name(flags)}), "
                            f"current={current}, target={targets}"
                        )
                        self.last_status_log_time = now
                else:
                    self.log(f"Get status response: {status_name(status)}")
            else:
                self.log("Malformed GET_STATUS response")
        elif cmd in (
            RESPONSE_FLAG | CMD_STOP,
            RESPONSE_FLAG | CMD_EMERGENCY_STOP,
            RESPONSE_FLAG | CMD_CLEAR_ESTOP,
            RESPONSE_FLAG | CMD_SET_SPEED,
            RESPONSE_FLAG | CMD_SET_CALIBRATION,
            RESPONSE_FLAG | CMD_SET_CAL_MODE,
            RESPONSE_FLAG | CMD_MOVE_ALL,
            RESPONSE_FLAG | CMD_RESET_CALIBRATION,
            RESPONSE_FLAG | CMD_SAVE_CONFIG,
            RESPONSE_FLAG | CMD_SET_TELEMETRY,
            RESPONSE_FLAG | CMD_SET_WATCHDOG,
            RESPONSE_FLAG | CMD_SET_LOAD_LIMIT,
            RESPONSE_FLAG | CMD_STEPPER_TARGET,
            RESPONSE_FLAG | CMD_STEPPER_SET_SPEED,
            RESPONSE_FLAG | CMD_STEPPER_STOP,
            RESPONSE_FLAG | CMD_STEPPER_ENABLE,
            RESPONSE_FLAG | CMD_STEPPER_SET_ZERO,
            RESPONSE_FLAG | CMD_STEPPER_TARGET_DEG,
            RESPONSE_FLAG | CMD_STEPPER_SET_LIMITS,
            RESPONSE_FLAG | CMD_STEPPER_SET_STEPS_PER_REV,
            RESPONSE_FLAG | CMD_STEPPER_SET_RESTORE,
        ):
            names = {
                RESPONSE_FLAG | CMD_STOP: "STOP",
                RESPONSE_FLAG | CMD_EMERGENCY_STOP: "EMERGENCY STOP",
                RESPONSE_FLAG | CMD_CLEAR_ESTOP: "CLEAR E-STOP",
                RESPONSE_FLAG | CMD_SET_SPEED: "SET_SPEED",
                RESPONSE_FLAG | CMD_SET_CALIBRATION: "SET_CALIBRATION",
                RESPONSE_FLAG | CMD_SET_CAL_MODE: "SET_CAL_MODE",
                RESPONSE_FLAG | CMD_MOVE_ALL: "MOVE_ALL",
                RESPONSE_FLAG | CMD_RESET_CALIBRATION: "RESET_CALIBRATION",
                RESPONSE_FLAG | CMD_SAVE_CONFIG: "SAVE_CONFIG",
                RESPONSE_FLAG | CMD_SET_TELEMETRY: "SET_TELEMETRY",
                RESPONSE_FLAG | CMD_SET_WATCHDOG: "SET_WATCHDOG",
                RESPONSE_FLAG | CMD_SET_LOAD_LIMIT: "SET_LOAD_LIMIT",
                RESPONSE_FLAG | CMD_STEPPER_TARGET: "STEPPER_TARGET",
                RESPONSE_FLAG | CMD_STEPPER_SET_SPEED: "STEPPER_SET_SPEED",
                RESPONSE_FLAG | CMD_STEPPER_STOP: "STEPPER_STOP",
                RESPONSE_FLAG | CMD_STEPPER_ENABLE: "STEPPER_ENABLE",
                RESPONSE_FLAG | CMD_STEPPER_SET_ZERO: "STEPPER_SET_ZERO",
                RESPONSE_FLAG | CMD_STEPPER_TARGET_DEG: "STEPPER_TARGET_DEG",
                RESPONSE_FLAG | CMD_STEPPER_SET_LIMITS: "STEPPER_SET_LIMITS",
                RESPONSE_FLAG | CMD_STEPPER_SET_STEPS_PER_REV: "STEPPER_SET_STEPS_PER_REV",
                RESPONSE_FLAG | CMD_STEPPER_SET_RESTORE: "STEPPER_SET_RESTORE",
            }
            if len(payload) >= 1:
                self.log(f"{names[cmd]} response: {status_name(payload[0])}")
            else:
                self.log(f"Malformed {names[cmd]} response")
        elif cmd == (RESPONSE_FLAG | CMD_GET_SPEED):
            if len(payload) >= 4 and payload[0] == 0:
                channel = payload[1]
                period = payload[2] | (payload[3] << 8)
                self.log(f"CH{channel} speed = {period} ms/deg")
            elif len(payload) >= 1:
                self.log(f"Get speed response: {status_name(payload[0])}")
            else:
                self.log("Malformed GET_SPEED response")
        elif cmd == (RESPONSE_FLAG | CMD_GET_CALIBRATION):
            if len(payload) >= 5 and payload[0] == 0:
                channel = payload[1]
                min_deg, max_deg, center_deg = payload[2], payload[3], payload[4]
                self.log(
                    f"CH{channel} calibration: min={min_deg} max={max_deg} center={center_deg}"
                )
                if self._parse_channel(self.cal_channel_var.get()) == channel:
                    self.cal_min_var.set(str(min_deg))
                    self.cal_max_var.set(str(max_deg))
                    self.cal_center_var.set(str(center_deg))
            elif len(payload) >= 1:
                self.log(f"Get calibration response: {status_name(payload[0])}")
            else:
                self.log("Malformed GET_CALIBRATION response")
        elif cmd == (RESPONSE_FLAG | CMD_TRAJ_POINT):
            if len(payload) >= 1:
                status = payload[0]
                if status == 0:
                    self.traj_points_queued += 1
                    self.traj_count_var.set(f"Queued points: {self.traj_points_queued}")
                self.log(f"TRAJ_POINT response: {status_name(status)}")
            else:
                self.log("Malformed TRAJ_POINT response")
        elif cmd == (RESPONSE_FLAG | CMD_TRAJ_START):
            if len(payload) >= 1:
                self.log(f"TRAJ_START response: {status_name(payload[0])}")
            else:
                self.log("Malformed TRAJ_START response")
        elif cmd == (RESPONSE_FLAG | CMD_TRAJ_CLEAR):
            if len(payload) >= 1:
                status = payload[0]
                if status == 0:
                    self.traj_points_queued = 0
                    self.traj_count_var.set("Queued points: 0")
                self.log(f"TRAJ_CLEAR response: {status_name(status)}")
            else:
                self.log("Malformed TRAJ_CLEAR response")
        elif cmd == (RESPONSE_FLAG | CMD_GET_WATCHDOG):
            if len(payload) >= 5 and payload[0] == 0:
                command_timeout = payload[1] | (payload[2] << 8)
                watchdog_timeout = payload[3] | (payload[4] << 8)
                self.log(
                    f"Timeouts: command={command_timeout} ms, "
                    f"watchdog={watchdog_timeout} ms"
                )
            elif len(payload) >= 1:
                self.log(f"Get watchdog response: {status_name(payload[0])}")
            else:
                self.log("Malformed GET_WATCHDOG response")
        elif cmd == (RESPONSE_FLAG | CMD_GET_LOAD_LIMIT):
            if len(payload) >= 2 and payload[0] == 0:
                self.log(f"Max active channels = {payload[1]}")
            elif len(payload) >= 1:
                self.log(f"Get load limit response: {status_name(payload[0])}")
            else:
                self.log("Malformed GET_LOAD_LIMIT response")
        elif cmd == (RESPONSE_FLAG | CMD_STEPPER_GET_STATUS):
            if len(payload) >= 13 and payload[0] == 0:
                self.stepper_busy = payload[1]
                self.stepper_enabled = payload[2]
                self.stepper_pos_steps, self.stepper_target_steps = struct.unpack_from("<ii", payload, 3)
                self.stepper_period = struct.unpack_from("<H", payload, 11)[0]
                self._refresh_stepper_label()
                self.log(
                    f"Stepper steps: pos={self.stepper_pos_steps}, "
                    f"target={self.stepper_target_steps}, busy={self.stepper_busy}, "
                    f"enabled={self.stepper_enabled}, period={self.stepper_period} ms"
                )
            elif len(payload) >= 1:
                self.log(f"Get stepper status response: {status_name(payload[0])}")
            else:
                self.log("Malformed STEPPER_GET_STATUS response")
        elif cmd == (RESPONSE_FLAG | CMD_STEPPER_GET_ANGLE):
            if len(payload) >= 11 and payload[0] == 0:
                self.stepper_pos_mdeg, self.stepper_target_mdeg = struct.unpack_from("<ii", payload, 1)
                steps_per_rev = struct.unpack_from("<H", payload, 9)[0]
                self._refresh_stepper_label()
                self.log(
                    f"Stepper angle: pos={self.stepper_pos_mdeg / 1000.0:.2f}°, "
                    f"target={self.stepper_target_mdeg / 1000.0:.2f}°, "
                    f"half-steps/rev={steps_per_rev}"
                )
            elif len(payload) >= 1:
                self.log(f"Get stepper angle response: {status_name(payload[0])}")
            else:
                self.log("Malformed STEPPER_GET_ANGLE response")
        elif cmd == (RESPONSE_FLAG | CMD_STEPPER_GET_CONFIG):
            if len(payload) >= 12 and payload[0] == 0:
                steps_per_rev = struct.unpack_from("<H", payload, 1)[0]
                min_mdeg, max_mdeg = struct.unpack_from("<ii", payload, 3)
                restore = payload[11]
                self.stepper_min_deg_var.set(f"{min_mdeg / 1000.0:g}")
                self.stepper_max_deg_var.set(f"{max_mdeg / 1000.0:g}")
                self.stepper_steps_per_rev_var.set(str(steps_per_rev))
                self.stepper_restore_var.set(bool(restore))
                self.log(
                    f"Stepper config: steps_per_rev={steps_per_rev}, "
                    f"limits={min_mdeg / 1000.0:.3f}..{max_mdeg / 1000.0:.3f}°, "
                    f"restore_pos={restore}"
                )
            elif len(payload) >= 1:
                self.log(f"Get stepper config response: {status_name(payload[0])}")
            else:
                self.log("Malformed STEPPER_GET_CONFIG response")
        elif cmd == (RESPONSE_FLAG | CMD_GET_DIAG):
            if len(payload) >= 14 and payload[0] == 0:
                reset_cause = payload[1]
                reset_names = [name for bit, name in RESET_CAUSE_TEXT if reset_cause & bit]
                crc_errors, rx_overflow, tx_dropped, link_timeouts, watchdog_trips, estops = (
                    struct.unpack_from("<HHHHHH", payload, 2)
                )
                self.log(
                    f"Diag: reset={', '.join(reset_names) if reset_names else 'none'} "
                    f"(0x{reset_cause:02X}), crc_errors={crc_errors}, "
                    f"rx_overflow={rx_overflow}, tx_dropped={tx_dropped}, "
                    f"link_timeouts={link_timeouts}, watchdog_trips={watchdog_trips}, "
                    f"estops={estops}"
                )
            elif len(payload) >= 1:
                self.log(f"Get diag response: {status_name(payload[0])}")
            else:
                self.log("Malformed GET_DIAG response")
        else:
            self.log(f"RX unknown frame cmd=0x{cmd:02X} seq=0x{seq:02X} payload={payload.hex(' ')}")

    def on_close(self) -> None:
        for pending in self.slider_send_ids:
            if pending is not None:
                self.root.after_cancel(pending)
        self.disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    ServoGui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
