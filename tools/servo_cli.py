#!/usr/bin/env python3
"""Command-line client for the STM32 servo/stepper UART protocol (v2).

Examples:
    python3 tools/servo_cli.py -p /dev/ttyUSB0 ping
    python3 tools/servo_cli.py -p /dev/ttyUSB0 status
    python3 tools/servo_cli.py -p /dev/ttyUSB0 target 1 90
    python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-deg 90 --wait
    python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-zero
    python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-deg 180 --wait
    python3 tools/servo_cli.py -p /dev/ttyUSB0 diag
    python3 tools/servo_cli.py -p /dev/ttyUSB0 save

Requires pyserial (`python3 -m pip install pyserial`).
"""

import argparse
import os
import struct
import sys
import time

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
CMD_GET_EVENT_COUNT = 0x26
CMD_GET_EVENT = 0x27
CMD_CLEAR_EVENTS = 0x28
CMD_OTA_ENTER = 0x29
CMD_SCENE_SET = 0x2A
CMD_SCENE_GET = 0x2B
CMD_SCENE_APPLY = 0x2C
CMD_GET_FAULT = 0x2D
CMD_GET_PERF = 0x2E

BOOT_CMD_INFO = 0x01
BOOT_CMD_BEGIN = 0x02
BOOT_CMD_DATA = 0x03
BOOT_CMD_END = 0x04
BOOT_CMD_EXIT = 0x05
OTA_MAX_SIZE = 0x58000
OTA_CHUNK = 12

EVENT_TYPE_TEXT = {
    0x01: "boot",
    0x02: "selftest-done",
    0x03: "link-timeout",
    0x04: "watchdog-trip",
    0x05: "estop",
    0x06: "clear-estop",
    0x07: "calibration-saved",
    0x08: "config-saved",
    0x09: "stepper-zero",
    0x0A: "stop",
}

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

RESET_CAUSE_TEXT = [
    (0x01, "IWDG"),
    (0x02, "WWDG"),
    (0x04, "software"),
    (0x08, "power-on"),
    (0x10, "pin-reset"),
    (0x20, "brown-out"),
]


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


def extract_frames(buffer: bytearray):
    """Remove and return complete valid frames as (cmd, payload, seq)."""
    frames = []
    while True:
        start = buffer.find(bytes([SYNC0, SYNC1]))
        if start < 0:
            # Keep a trailing 0xAA in case it is the start of the next frame.
            if buffer and buffer[-1] == SYNC0:
                del buffer[:-1]
            else:
                buffer.clear()
            return frames
        if start > 0:
            del buffer[:start]
        if len(buffer) < 5:
            return frames
        length = buffer[3]
        if length > MAX_PAYLOAD:
            del buffer[0]
            continue
        total_len = 5 + length + 2
        if len(buffer) < total_len:
            return frames
        crc_rx = buffer[5 + length] | (buffer[6 + length] << 8)
        body = bytes(buffer[2:5 + length])
        if crc_rx != crc16_ccitt_false(body):
            del buffer[0]
            continue
        frames.append((buffer[2], bytes(buffer[5:5 + length]), buffer[4]))
        del buffer[:total_len]


def status_text(status: int) -> str:
    return STATUS_TEXT.get(status, f"unknown 0x{status:02X}")


class LinkError(RuntimeError):
    pass


class SerialLink:
    def __init__(self, port: str, baud: int, timeout: float):
        try:
            import serial
        except ImportError as exc:
            raise LinkError("pyserial is required: python3 -m pip install pyserial") from exc
        self.ser = serial.Serial(port, baud, timeout=0.05, write_timeout=0.5)
        self.timeout = timeout
        # Start at a pseudo-random sequence number: the firmware caches recent
        # responses by (seq, cmd), so restarting from 0 would replay stale data.
        self.seq = int(time.monotonic_ns()) & 0xFF
        self.buffer = bytearray()

    def close(self) -> None:
        self.ser.close()

    def _next_seq(self) -> int:
        seq = self.seq
        self.seq = (self.seq + 1) & 0xFF
        return seq

    def _read_frame(self, deadline: float):
        while time.monotonic() < deadline:
            frames = extract_frames(self.buffer)
            if frames:
                return frames[0]
            data = self.ser.read(64)
            if data:
                self.buffer.extend(data)
        return None

    def request(self, cmd: int, payload: bytes = b"", retries: int = 2):
        seq = self._next_seq()
        frame = build_frame(cmd, payload, seq)
        expected_cmd = RESPONSE_FLAG | (cmd & 0x7F)
        for _ in range(retries + 1):
            self.ser.write(frame)
            deadline = time.monotonic() + self.timeout
            while True:
                item = self._read_frame(deadline)
                if item is None:
                    break
                rcmd, rpayload, rseq = item
                if rcmd == expected_cmd and rseq == seq:
                    return rpayload
                # Ignore telemetry/other responses that arrived meanwhile.
        raise LinkError(f"no response to cmd 0x{cmd:02X} (seq=0x{seq:02X})")

    def request_status(self, cmd: int, payload: bytes = b"", retries: int = 2):
        response = self.request(cmd, payload, retries)
        if not response:
            raise LinkError("empty response")
        status = response[0]
        if status != 0:
            raise LinkError(f"cmd 0x{cmd:02X}: {status_text(status)}")
        return response[1:]


def require_len(payload: bytes, length: int) -> None:
    if len(payload) < length:
        raise LinkError("malformed response")


def cmd_ping(link, args):
    link.request_status(CMD_PING)
    print("pong")


def cmd_version(link, args):
    p = link.request_status(CMD_GET_VERSION)
    require_len(p, 5)
    proto, major, minor, patch, channels = p[:5]
    print(f"protocol v{proto}, firmware {major}.{minor}.{patch}, channels={channels}")


def cmd_status(link, args):
    p = link.request_status(CMD_GET_STATUS)
    require_len(p, 9)
    flags = p[0]
    current = list(p[1:5])
    targets = list(p[5:9])
    print(f"flags=0x{flags:02X} current={current} targets={targets}")


def cmd_target(link, args):
    link.request_status(CMD_SET_TARGET, bytes([args.channel, args.angle]))
    print(f"CH{args.channel} -> {args.angle}")


def cmd_move_all(link, args):
    link.request_status(CMD_MOVE_ALL, bytes(args.angles))
    print(f"all -> {args.angles}")


def cmd_get_target(link, args):
    p = link.request_status(CMD_GET_TARGET, bytes([args.channel]))
    require_len(p, 2)
    print(f"CH{p[0]} target={p[1]}")


def cmd_speed(link, args):
    link.request_status(CMD_SET_SPEED, struct.pack("<BH", args.channel, args.period))
    print(f"CH{args.channel} speed={args.period} ms/deg")


def cmd_get_speed(link, args):
    p = link.request_status(CMD_GET_SPEED, bytes([args.channel]))
    require_len(p, 3)
    period = struct.unpack_from("<H", p, 1)[0]
    print(f"CH{p[0]} speed={period} ms/deg")


def cmd_calibration(link, args):
    link.request_status(
        CMD_SET_CALIBRATION,
        bytes([args.channel, args.min, args.max, args.center]),
    )
    print(f"CH{args.channel} calibration saved: min={args.min} max={args.max} center={args.center}")


def cmd_get_calibration(link, args):
    p = link.request_status(CMD_GET_CALIBRATION, bytes([args.channel]))
    require_len(p, 4)
    print(f"CH{p[0]} calibration: min={p[1]} max={p[2]} center={p[3]}")


def cmd_reset_calibration(link, args):
    link.request_status(CMD_RESET_CALIBRATION, bytes([args.channel]))
    print("calibration reset")


def cmd_cal_mode(link, args):
    link.request_status(CMD_SET_CAL_MODE, bytes([args.enable]))
    print(f"calibration mode -> {args.enable}")


def cmd_save(link, args):
    link.request_status(CMD_SAVE_CONFIG)
    print("config saved to flash")


def cmd_telemetry(link, args):
    link.request_status(CMD_SET_TELEMETRY, struct.pack("<H", args.interval_ms))
    print(f"telemetry interval={args.interval_ms} ms")


def cmd_traj_point(link, args):
    payload = struct.pack("<H", args.duration_ms) + bytes(args.angles)
    link.request_status(CMD_TRAJ_POINT, payload)
    print(f"trajectory point queued: {args.duration_ms} ms, {args.angles}")


def cmd_traj_start(link, args):
    loops = getattr(args, "loops", 1)
    payload = bytes([loops]) if loops > 1 else b""
    link.request_status(CMD_TRAJ_START, payload)
    print(f"trajectory started (loops={loops})")


def cmd_traj_clear(link, args):
    link.request_status(CMD_TRAJ_CLEAR)
    print("trajectory cleared")


def cmd_stop(link, args):
    link.request_status(CMD_STOP)
    print("stopped")


def cmd_estop(link, args):
    link.request_status(CMD_EMERGENCY_STOP)
    print("emergency stop")


def cmd_clear_estop(link, args):
    link.request_status(CMD_CLEAR_ESTOP)
    print("emergency stop cleared")


def cmd_watchdog(link, args):
    payload = struct.pack("<HH", args.command_timeout_ms, args.watchdog_timeout_ms)
    link.request_status(CMD_SET_WATCHDOG, payload)
    print(f"timeouts: command={args.command_timeout_ms} ms, watchdog={args.watchdog_timeout_ms} ms")


def cmd_get_watchdog(link, args):
    p = link.request_status(CMD_GET_WATCHDOG)
    require_len(p, 4)
    command_timeout, watchdog_timeout = struct.unpack_from("<HH", p, 0)
    print(f"timeouts: command={command_timeout} ms, watchdog={watchdog_timeout} ms")


def cmd_load_limit(link, args):
    link.request_status(CMD_SET_LOAD_LIMIT, bytes([args.channels]))
    print(f"max active channels={args.channels}")


def cmd_get_load_limit(link, args):
    p = link.request_status(CMD_GET_LOAD_LIMIT)
    require_len(p, 1)
    print(f"max active channels={p[0]}")


def print_stepper_status(p: bytes) -> bool:
    require_len(p, 12)
    busy = p[0]
    enabled = p[1]
    pos, target = struct.unpack_from("<ii", p, 2)
    period = struct.unpack_from("<H", p, 10)[0]
    state = "moving" if busy else "idle"
    hold = "coils on" if enabled else "coils off"
    print(f"stepper: pos={pos} target={target} {state}, {hold}, {period} ms/half-step")
    return busy != 0


def cmd_stepper_steps(link, args):
    link.request_status(CMD_STEPPER_TARGET, struct.pack("<i", args.steps))
    print(f"stepper target={args.steps} half-steps")
    if args.wait:
        while True:
            if not print_stepper_status(link.request_status(CMD_STEPPER_GET_STATUS)):
                break
            time.sleep(0.3)


def cmd_stepper_deg(link, args):
    mdeg = int(round(args.degrees * 1000.0))
    link.request_status(CMD_STEPPER_TARGET_DEG, struct.pack("<i", mdeg))
    print(f"stepper target={args.degrees:.3f} deg")
    if args.wait:
        while True:
            if not print_stepper_status(link.request_status(CMD_STEPPER_GET_STATUS)):
                break
            time.sleep(0.3)


def cmd_stepper_status(link, args):
    print_stepper_status(link.request_status(CMD_STEPPER_GET_STATUS))


def cmd_stepper_angle(link, args):
    p = link.request_status(CMD_STEPPER_GET_ANGLE)
    require_len(p, 10)
    pos, target = struct.unpack_from("<ii", p, 0)
    steps_per_rev = struct.unpack_from("<H", p, 8)[0]
    print(
        f"stepper angle: pos={pos / 1000.0:.3f} deg, "
        f"target={target / 1000.0:.3f} deg, half-steps/rev={steps_per_rev}"
    )


def cmd_stepper_speed(link, args):
    link.request_status(CMD_STEPPER_SET_SPEED, struct.pack("<H", args.period_ms))
    print(f"stepper speed={args.period_ms} ms/half-step")


def cmd_stepper_stop(link, args):
    link.request_status(CMD_STEPPER_STOP)
    print("stepper stopped and released")


def cmd_stepper_enable(link, args):
    link.request_status(CMD_STEPPER_ENABLE, bytes([args.enable]))
    print(f"stepper enabled={args.enable}")


def cmd_stepper_zero(link, args):
    link.request_status(CMD_STEPPER_SET_ZERO)
    print("stepper zero calibrated")


def cmd_stepper_limits(link, args):
    min_mdeg = int(round(args.min_deg * 1000.0))
    max_mdeg = int(round(args.max_deg * 1000.0))
    link.request_status(CMD_STEPPER_SET_LIMITS, struct.pack("<ii", min_mdeg, max_mdeg))
    print(f"stepper limits: {args.min_deg:.3f} .. {args.max_deg:.3f} deg")


def cmd_stepper_steps_per_rev(link, args):
    link.request_status(CMD_STEPPER_SET_STEPS_PER_REV, struct.pack("<H", args.steps_per_rev))
    print(f"stepper half-steps/rev={args.steps_per_rev}")


def cmd_stepper_restore(link, args):
    link.request_status(CMD_STEPPER_SET_RESTORE, bytes([args.enable]))
    print(f"stepper position restore after reboot -> {args.enable}")
    print("run 'save' to persist the current position and settings in flash")


def cmd_stepper_config(link, args):
    p = link.request_status(CMD_STEPPER_GET_CONFIG)
    require_len(p, 11)
    steps_per_rev = struct.unpack_from("<H", p, 0)[0]
    min_mdeg, max_mdeg = struct.unpack_from("<ii", p, 2)
    restore = p[10]
    print(
        f"stepper config: steps_per_rev={steps_per_rev}, "
        f"limits={min_mdeg / 1000.0:.3f}..{max_mdeg / 1000.0:.3f} deg, "
        f"restore_pos={restore}"
    )


def cmd_scene_set(link, args):
    angles = args.angles
    if any(a < 0 or a > 180 for a in angles):
        raise LinkError("servo angles must be 0..180")
    mdeg = int(round(args.stepper_deg * 1000.0))
    payload = bytes([args.slot] + list(angles)) + struct.pack("<i", mdeg)
    link.request_status(CMD_SCENE_SET, payload)
    print(f"Scene {args.slot} saved (run 'save' to persist in flash)")


def cmd_scene_get(link, args):
    p = link.request_status(CMD_SCENE_GET, bytes([args.slot]))
    require_len(p, 9)
    angles = list(p[1:5])
    mdeg = struct.unpack_from("<i", p, 5)[0]
    print(f"Scene {p[0]}: servos={angles}, stepper={mdeg / 1000.0:.3f} deg")


def cmd_scene_apply(link, args):
    link.request_status(CMD_SCENE_APPLY, bytes([args.slot]))
    print(f"Scene {args.slot} applied")


def cmd_fault(link, args):
    p = link.request_status(CMD_GET_FAULT)
    require_len(p, 13)
    valid = p[0]
    pc, cfsr, bfar = struct.unpack_from("<III", p, 1)
    print(f"fault_valid={valid} pc=0x{pc:08X} cfsr=0x{cfsr:08X} bfar=0x{bfar:08X}")


def cmd_perf(link, args):
    p = link.request_status(CMD_GET_PERF)
    require_len(p, 8)
    stack_used, cpu_load = struct.unpack_from("<HH", p, 0)
    uptime = struct.unpack_from("<I", p, 4)[0]
    print(
        f"stack_used={stack_used} bytes, cpu_load={cpu_load / 10.0:.1f}%, "
        f"uptime={uptime} s"
    )


def cmd_events(link, args):
    p = link.request_status(CMD_GET_EVENT_COUNT)
    require_len(p, 2)
    count = struct.unpack_from("<H", p, 0)[0]
    print(f"Event log: {count} event(s)")
    for index in range(count):
        p = link.request_status(CMD_GET_EVENT, struct.pack("<H", index))
        require_len(p, 9)
        tick = struct.unpack_from("<I", p, 2)[0]
        event_type = p[6]
        arg0, arg1 = p[7], p[8]
        print(
            f"[{index}] t={tick} ms "
            f"{EVENT_TYPE_TEXT.get(event_type, f'type-0x{event_type:02X}')} "
            f"arg0={arg0} arg1={arg1}"
        )


def cmd_clear_events(link, args):
    link.request_status(CMD_CLEAR_EVENTS)
    print("Event log cleared")


def cmd_ota(link, args):
    import zlib

    with open(args.firmware, "rb") as handle:
        image = bytearray(handle.read())
    if not image:
        raise LinkError("firmware file is empty")
    while len(image) % 4 != 0:
        image.append(0xFF)
    if len(image) > OTA_MAX_SIZE:
        raise LinkError(f"firmware too large: {len(image)} > {OTA_MAX_SIZE}")
    crc = zlib.crc32(image) & 0xFFFFFFFF

    print("Entering bootloader...")
    try:
        link.request_status(CMD_OTA_ENTER)
    except LinkError:
        pass
    time.sleep(0.5)
    link.buffer.clear()
    link.ser.reset_input_buffer()

    link.timeout = max(link.timeout, 10.0)
    info = None
    for _ in range(10):
        try:
            info = link.request_status(BOOT_CMD_INFO, retries=0)
            break
        except LinkError:
            time.sleep(0.2)
    if info is None or len(info) < 5:
        raise LinkError("bootloader did not respond")
    print(f"Bootloader v{info[1]}.{info[2]}.{info[3]}, max chunk={info[4]}")
    max_chunk = min(OTA_CHUNK, info[4]) if info[4] else OTA_CHUNK
    max_chunk -= max_chunk % 4
    if max_chunk < 4:
        max_chunk = 4

    print(f"Erasing application flash ({len(image)} bytes, crc32=0x{crc:08X})...")
    link.request_status(BOOT_CMD_BEGIN, struct.pack("<II", len(image), crc), retries=0)

    sent = 0
    next_report = 0
    while sent < len(image):
        chunk = bytes(image[sent:sent + max_chunk])
        link.request_status(BOOT_CMD_DATA, struct.pack("<I", sent) + chunk, retries=1)
        sent += len(chunk)
        if sent >= next_report or sent == len(image):
            print(f"  {sent}/{len(image)} bytes ({sent * 100 // len(image)}%)")
            next_report = sent + max(4096, max_chunk * 64)

    print("Verifying CRC32...")
    link.request_status(BOOT_CMD_END, retries=0)
    print("Jumping to application...")
    link.request_status(BOOT_CMD_EXIT, retries=1)
    print("OTA complete")


def cmd_diag(link, args):
    p = link.request_status(CMD_GET_DIAG)
    require_len(p, 13)
    reset_cause = p[0]
    names = [name for bit, name in RESET_CAUSE_TEXT if reset_cause & bit]
    crc_errors, rx_ovf, tx_drop, link_to, wd_trips, estops = struct.unpack_from("<HHHHHH", p, 1)
    print(
        f"reset={','.join(names) if names else 'none'} (0x{reset_cause:02X}) "
        f"crc_errors={crc_errors} rx_overflow={rx_ovf} tx_dropped={tx_drop} "
        f"link_timeouts={link_to} watchdog_trips={wd_trips} estops={estops}"
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="STM32 servo/stepper UART CLI")
    parser.add_argument(
        "-p", "--port", default=os.environ.get("SERVO_PORT", "/dev/ttyUSB0"),
        help="serial port (default: $SERVO_PORT or /dev/ttyUSB0)",
    )
    parser.add_argument("-b", "--baud", type=int, default=115200)
    parser.add_argument("-t", "--timeout", type=float, default=0.5)

    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("ping").set_defaults(func=cmd_ping)
    sub.add_parser("version").set_defaults(func=cmd_version)
    sub.add_parser("status").set_defaults(func=cmd_status)
    sub.add_parser("stop").set_defaults(func=cmd_stop)
    sub.add_parser("estop").set_defaults(func=cmd_estop)
    sub.add_parser("clear-estop").set_defaults(func=cmd_clear_estop)
    sub.add_parser("save").set_defaults(func=cmd_save)
    sub.add_parser("diag").set_defaults(func=cmd_diag)
    sub.add_parser("events").set_defaults(func=cmd_events)
    sub.add_parser("clear-events").set_defaults(func=cmd_clear_events)
    sub.add_parser("fault").set_defaults(func=cmd_fault)
    sub.add_parser("perf").set_defaults(func=cmd_perf)
    p = sub.add_parser("traj-start")
    p.add_argument("--loops", type=int, default=1)
    p.set_defaults(func=cmd_traj_start)
    sub.add_parser("traj-clear").set_defaults(func=cmd_traj_clear)
    sub.add_parser("get-watchdog").set_defaults(func=cmd_get_watchdog)
    sub.add_parser("get-load-limit").set_defaults(func=cmd_get_load_limit)
    sub.add_parser("stepper-status").set_defaults(func=cmd_stepper_status)
    sub.add_parser("stepper-angle").set_defaults(func=cmd_stepper_angle)
    sub.add_parser("stepper-stop").set_defaults(func=cmd_stepper_stop)
    sub.add_parser("stepper-zero").set_defaults(func=cmd_stepper_zero)
    sub.add_parser("stepper-config").set_defaults(func=cmd_stepper_config)

    p = sub.add_parser("target")
    p.add_argument("channel", type=int, choices=range(1, 5))
    p.add_argument("angle", type=int, choices=range(0, 181))
    p.set_defaults(func=cmd_target)

    p = sub.add_parser("move-all")
    p.add_argument("angles", type=int, nargs=4, metavar="ANGLE")
    p.set_defaults(func=cmd_move_all)

    p = sub.add_parser("get-target")
    p.add_argument("channel", type=int, choices=range(1, 5))
    p.set_defaults(func=cmd_get_target)

    p = sub.add_parser("speed")
    p.add_argument("channel", type=int, choices=range(1, 5))
    p.add_argument("period", type=int)
    p.set_defaults(func=cmd_speed)

    p = sub.add_parser("get-speed")
    p.add_argument("channel", type=int, choices=range(1, 5))
    p.set_defaults(func=cmd_get_speed)

    p = sub.add_parser("calibration")
    p.add_argument("channel", type=int, choices=range(1, 5))
    p.add_argument("min", type=int)
    p.add_argument("max", type=int)
    p.add_argument("center", type=int)
    p.set_defaults(func=cmd_calibration)

    p = sub.add_parser("get-calibration")
    p.add_argument("channel", type=int, choices=range(1, 5))
    p.set_defaults(func=cmd_get_calibration)

    p = sub.add_parser("reset-calibration")
    p.add_argument("channel", type=int, choices=range(0, 5))
    p.set_defaults(func=cmd_reset_calibration)

    p = sub.add_parser("cal-mode")
    p.add_argument("enable", type=int, choices=(0, 1))
    p.set_defaults(func=cmd_cal_mode)

    p = sub.add_parser("telemetry")
    p.add_argument("interval_ms", type=int)
    p.set_defaults(func=cmd_telemetry)

    p = sub.add_parser("traj-point")
    p.add_argument("duration_ms", type=int)
    p.add_argument("angles", type=int, nargs=4, metavar="ANGLE")
    p.set_defaults(func=cmd_traj_point)

    p = sub.add_parser("watchdog")
    p.add_argument("command_timeout_ms", type=int)
    p.add_argument("watchdog_timeout_ms", type=int)
    p.set_defaults(func=cmd_watchdog)

    p = sub.add_parser("load-limit")
    p.add_argument("channels", type=int, choices=range(1, 5))
    p.set_defaults(func=cmd_load_limit)

    p = sub.add_parser("stepper-steps")
    p.add_argument("steps", type=int)
    p.add_argument("--wait", action="store_true")
    p.set_defaults(func=cmd_stepper_steps)

    p = sub.add_parser("stepper-deg")
    p.add_argument("degrees", type=float)
    p.add_argument("--wait", action="store_true")
    p.set_defaults(func=cmd_stepper_deg)

    p = sub.add_parser("stepper-speed")
    p.add_argument("period_ms", type=int)
    p.set_defaults(func=cmd_stepper_speed)

    p = sub.add_parser("stepper-enable")
    p.add_argument("enable", type=int, choices=(0, 1))
    p.set_defaults(func=cmd_stepper_enable)

    p = sub.add_parser("stepper-limits")
    p.add_argument("min_deg", type=float)
    p.add_argument("max_deg", type=float)
    p.set_defaults(func=cmd_stepper_limits)

    p = sub.add_parser("stepper-steps-per-rev")
    p.add_argument("steps_per_rev", type=int)
    p.set_defaults(func=cmd_stepper_steps_per_rev)

    p = sub.add_parser("stepper-restore")
    p.add_argument("enable", type=int, choices=(0, 1))
    p.set_defaults(func=cmd_stepper_restore)

    p = sub.add_parser("ota")
    p.add_argument("firmware", help="raw .bin application image (linked at 0x08008000)")
    p.set_defaults(func=cmd_ota)

    p = sub.add_parser("scene-set")
    p.add_argument("slot", type=int, choices=range(0, 4))
    p.add_argument("angles", type=int, nargs=4, metavar="ANGLE")
    p.add_argument("stepper_deg", type=float)
    p.set_defaults(func=cmd_scene_set)

    p = sub.add_parser("scene-get")
    p.add_argument("slot", type=int, choices=range(0, 4))
    p.set_defaults(func=cmd_scene_get)

    p = sub.add_parser("scene-apply")
    p.add_argument("slot", type=int, choices=range(0, 4))
    p.set_defaults(func=cmd_scene_apply)

    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    try:
        link = SerialLink(args.port, args.baud, args.timeout)
    except (LinkError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    try:
        args.func(link, args)
    except (LinkError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
