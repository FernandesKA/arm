#!/usr/bin/env python3
"""Virtual STM32 servo/stepper device speaking protocol v2 over a PTY.

Run:
    python3 tools/servo_sim.py
It prints the /dev/pts/N name; connect servo_gui.py or servo_cli.py to it.
"""

import argparse
import os
import pty
import select
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import servo_cli as cli  # noqa: E402


class SimDevice:
    def __init__(self):
        self.current = [90] * 4
        self.target = [90] * 4
        self.speed = [5] * 4
        self.flags = 0
        self.cal = [[90, 0, 180, 90] for _ in range(4)]  # min,max,center? stored below
        self.cal = [[0, 180, 90] for _ in range(4)]
        self.cal_mode = 0
        self.step_pos = 0
        self.step_target = 0
        self.step_speed = 3
        self.step_enabled = 0
        self.step_spr = 4096
        self.step_min = -360000000
        self.step_max = 360000000
        self.step_restore = 0
        self.cmd_timeout = 3000
        self.wd_timeout = 10000
        self.max_active = 1
        self.telemetry_ms = 0
        self.telemetry_next = 0.0
        self.telemetry_seq = 0
        self.events = []
        self.scenes = [([90, 90, 90, 90], 0) for _ in range(4)]
        self.selftest_until = time.monotonic() + 0.5
        self.last_tick = time.monotonic()

    def log_event(self, etype, a0=0, a1=0):
        self.events.append((int(time.monotonic() * 1000) & 0xFFFFFFFF, etype, a0, a1))
        if len(self.events) > 32:
            self.events = self.events[-32:]

    def tick(self):
        now = time.monotonic()
        dt = min(0.05, now - self.last_tick)
        self.last_tick = now
        if now < self.selftest_until:
            self.flags |= 0x01
            return
        self.flags &= ~0x01
        if self.flags & (0x02 | 0x08):
            return
        # Simple visual servo motion (not the exact S-curve)
        active = [i for i in range(4) if self.current[i] != self.target[i]]
        max_active = max(1, self.max_active)
        for ch in active[:max_active]:
            step_dir = 1 if self.target[ch] > self.current[ch] else -1
            # move approximately one degree per speed ms
            if dt * 1000.0 >= self.speed[ch] * 0.5:
                self.current[ch] += step_dir
        # Stepper: approximate constant-speed steps
        if self.step_enabled and self.step_pos != self.step_target:
            steps = int(dt * 1000.0 / max(1, self.step_speed))
            if self.step_pos < self.step_target:
                self.step_pos = min(self.step_target, self.step_pos + max(1, steps))
            else:
                self.step_pos = max(self.step_target, self.step_pos - max(1, steps))

    def raw_to_logical(self, ch, raw):
        if self.cal_mode:
            return raw
        mn, mx, c = self.cal[ch]
        if raw <= mn:
            return 0
        if raw >= mx:
            return 180
        if raw <= c:
            span = c - mn
            return 0 if span == 0 else int(((raw - mn) * 90 + span // 2) / span)
        span = mx - c
        return 180 if span == 0 else 90 + int(((raw - c) * 90 + span // 2) / span)

    def logical_to_raw(self, ch, logical):
        if self.cal_mode:
            return logical
        mn, mx, c = self.cal[ch]
        if logical <= 90:
            span = c - mn
            return mn + (logical * span + 45) // 90
        span = mx - c
        return c + ((logical - 90) * span + 45) // 90

    def status_payload(self):
        cur = [self.raw_to_logical(i, self.current[i]) for i in range(4)]
        tgt = [self.raw_to_logical(i, self.target[i]) for i in range(4)]
        flags = self.flags | (0x20 if self.cal_mode else 0)
        return bytes([0, flags] + cur + tgt)

    def response(self, cmd, payload, seq):
        return cli.build_frame(cmd, payload, seq)

    def status(self, cmd, status, seq):
        return self.response(0x80 | (cmd & 0x7F), bytes([status]), seq)

    def handle(self, cmd, payload, seq):
        tick = self.tick()
        now_ms = int(time.monotonic() * 1000) & 0xFFFFFFFF
        if cmd == cli.CMD_PING and len(payload) == 0:
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_GET_VERSION and len(payload) == 0:
            return self.response(0x8D, bytes([0, 2, 0, 11, 0, 4]), seq)
        if cmd == cli.CMD_GET_STATUS and len(payload) == 0:
            return self.response(0x84, self.status_payload(), seq)
        if cmd == cli.CMD_SET_TARGET and len(payload) == 2:
            ch, angle = payload
            if not 1 <= ch <= 4:
                return self.status(cmd, 3, seq)
            if angle > 180:
                return self.status(cmd, 4, seq)
            if self.flags & 0x01:
                return self.status(cmd, 5, seq)
            if self.flags & 0x02:
                return self.status(cmd, 6, seq)
            self.target[ch - 1] = self.logical_to_raw(ch - 1, angle)
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_GET_TARGET and len(payload) == 1:
            ch = payload[0]
            if not 1 <= ch <= 4:
                return self.status(cmd, 3, seq)
            val = self.raw_to_logical(ch - 1, self.target[ch - 1])
            return self.response(0x82, bytes([0, ch, val]), seq)
        if cmd == cli.CMD_MOVE_ALL and len(payload) == 4:
            if any(a > 180 for a in payload):
                return self.status(cmd, 4, seq)
            for i, a in enumerate(payload):
                self.target[i] = self.logical_to_raw(i, a)
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STOP and len(payload) == 0:
            self.target = list(self.current)
            self.step_target = self.step_pos
            self.step_enabled = 0
            self.log_event(0x0A)
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_EMERGENCY_STOP and len(payload) == 0:
            self.flags |= 0x02 | 0x08
            self.step_enabled = 0
            self.log_event(0x05)
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_CLEAR_ESTOP and len(payload) == 0:
            self.flags &= ~(0x02 | 0x08)
            self.step_enabled = 0
            self.log_event(0x06)
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_SET_SPEED and len(payload) == 3:
            ch, period = payload[0], payload[1] | (payload[2] << 8)
            if not 1 <= ch <= 4:
                return self.status(cmd, 3, seq)
            if not 1 <= period <= 1000:
                return self.status(cmd, 9, seq)
            self.speed[ch - 1] = period
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_GET_SPEED and len(payload) == 1:
            ch = payload[0]
            if not 1 <= ch <= 4:
                return self.status(cmd, 3, seq)
            return self.response(0x89, struct.pack("<BBH", 0, ch, self.speed[ch - 1]), seq)
        if cmd == cli.CMD_SET_CALIBRATION and len(payload) == 4:
            ch, mn, mx, c = payload
            if not 1 <= ch <= 4:
                return self.status(cmd, 3, seq)
            if not (0 <= mn <= c <= mx <= 180):
                return self.status(cmd, 8, seq)
            self.cal[ch - 1] = [mn, mx, c]
            self.log_event(0x07, ch - 1, 0)
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_GET_CALIBRATION and len(payload) == 1:
            ch = payload[0]
            if not 1 <= ch <= 4:
                return self.status(cmd, 3, seq)
            mn, mx, c = self.cal[ch - 1]
            return self.response(0x8B, bytes([0, ch, mn, mx, c]), seq)
        if cmd == cli.CMD_SET_CAL_MODE and len(payload) == 1:
            self.cal_mode = 1 if payload[0] else 0
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_SET_TELEMETRY and len(payload) == 2:
            self.telemetry_ms = payload[0] | (payload[1] << 8)
            self.telemetry_next = time.monotonic() + self.telemetry_ms / 1000.0
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_SAVE_CONFIG and len(payload) == 0:
            self.log_event(0x08)
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_SET_WATCHDOG and len(payload) == 4:
            ct, wd = struct.unpack_from("<HH", payload)
            if (ct and ct < 100) or (wd and wd < 100):
                return self.status(cmd, 0x0C, seq)
            self.cmd_timeout, self.wd_timeout = ct, wd
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_GET_WATCHDOG and len(payload) == 0:
            return self.response(0x96, struct.pack("<BHH", 0, self.cmd_timeout, self.wd_timeout), seq)
        if cmd == cli.CMD_SET_LOAD_LIMIT and len(payload) == 1:
            if not 1 <= payload[0] <= 4:
                return self.status(cmd, 0x0C, seq)
            self.max_active = payload[0]
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_GET_LOAD_LIMIT and len(payload) == 0:
            return self.response(0x98, bytes([0, self.max_active]), seq)
        if cmd == cli.CMD_GET_DIAG and len(payload) == 0:
            p = struct.pack("<BBHHHHHH", 0, 0, 0, 0, 0, 0, 0, 0)
            return self.response(0xA1, p, seq)
        if cmd == cli.CMD_GET_FAULT and len(payload) == 0:
            return self.response(0xAD, struct.pack("<BBIII", 0, 0, 0, 0, 0), seq)
        if cmd == cli.CMD_GET_PERF and len(payload) == 0:
            return self.response(0xAE, struct.pack("<BHHI", 0, 512, 10, 1), seq)
        if cmd == cli.CMD_GET_EVENT_COUNT and len(payload) == 0:
            return self.response(0xA6, struct.pack("<BH", 0, len(self.events)), seq)
        if cmd == cli.CMD_GET_EVENT and len(payload) == 2:
            idx = struct.unpack("<H", payload)[0]
            if idx >= len(self.events):
                return self.status(cmd, 0x0C, seq)
            tick_e, et, a0, a1 = self.events[idx]
            return self.response(0xA7, struct.pack("<BHIBBB", 0, idx, tick_e, et, a0, a1), seq)
        if cmd == cli.CMD_CLEAR_EVENTS and len(payload) == 0:
            self.events.clear()
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_OTA_ENTER and len(payload) == 0:
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STEPPER_TARGET and len(payload) == 4:
            target = struct.unpack("<i", payload)[0]
            self.step_target = target
            self.step_enabled = 1
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STEPPER_TARGET_DEG and len(payload) == 4:
            mdeg = struct.unpack("<i", payload)[0]
            if mdeg < self.step_min or mdeg > self.step_max:
                return self.status(cmd, 4, seq)
            self.step_target = int(round(mdeg * self.step_spr / 360000.0))
            self.step_enabled = 1
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STEPPER_GET_STATUS and len(payload) == 0:
            busy = 1 if self.step_pos != self.step_target else 0
            p = struct.pack("<BBBBiiH", 0, busy, self.step_enabled, 0,
                            self.step_pos, self.step_target, self.step_speed)[:13]
            p = struct.pack("<BBBiiH", 0, busy, self.step_enabled,
                            self.step_pos, self.step_target, self.step_speed)
            return self.response(0x9A, p, seq)
        if cmd == cli.CMD_STEPPER_GET_ANGLE and len(payload) == 0:
            pos_mdeg = int(round(self.step_pos * 360000.0 / self.step_spr))
            tgt_mdeg = int(round(self.step_target * 360000.0 / self.step_spr))
            return self.response(0xA0, struct.pack("<BiiH", 0, pos_mdeg, tgt_mdeg, self.step_spr), seq)
        if cmd == cli.CMD_STEPPER_SET_SPEED and len(payload) == 2:
            period = struct.unpack("<H", payload)[0]
            if not 1 <= period <= 1000:
                return self.status(cmd, 9, seq)
            self.step_speed = period
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STEPPER_STOP and len(payload) == 0:
            self.step_target = self.step_pos
            self.step_enabled = 0
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STEPPER_ENABLE and len(payload) == 1:
            if payload[0] > 1:
                return self.status(cmd, 0x0C, seq)
            self.step_enabled = payload[0]
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STEPPER_SET_ZERO and len(payload) == 0:
            self.step_pos = self.step_target = 0
            self.log_event(0x09)
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STEPPER_SET_LIMITS and len(payload) == 8:
            mn, mx = struct.unpack("<ii", payload)
            if mn > mx or mn < -360000000 or mx > 360000000:
                return self.status(cmd, 0x0C, seq)
            self.step_min, self.step_max = mn, mx
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STEPPER_SET_STEPS_PER_REV and len(payload) == 2:
            spr = struct.unpack("<H", payload)[0]
            if spr == 0:
                return self.status(cmd, 0x0C, seq)
            self.step_spr = spr
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STEPPER_SET_RESTORE and len(payload) == 1:
            if payload[0] > 1:
                return self.status(cmd, 0x0C, seq)
            self.step_restore = payload[0]
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_STEPPER_GET_CONFIG and len(payload) == 0:
            return self.response(0xA5, struct.pack("<BHiiB", 0, self.step_spr, self.step_min,
                                                    self.step_max, self.step_restore), seq)
        if cmd == cli.CMD_SCENE_SET and len(payload) == 9:
            slot = payload[0]
            if slot >= 4 or any(a > 180 for a in payload[1:5]):
                return self.status(cmd, 0x0C, seq)
            step_mdeg = struct.unpack_from("<i", payload, 5)[0]
            self.scenes[slot] = (list(payload[1:5]), step_mdeg)
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_SCENE_GET and len(payload) == 1:
            slot = payload[0]
            if slot >= 4:
                return self.status(cmd, 0x0C, seq)
            angles, step_mdeg = self.scenes[slot]
            return self.response(0xAB, bytes([0, slot] + angles) + struct.pack("<i", step_mdeg), seq)
        if cmd == cli.CMD_SCENE_APPLY and len(payload) == 1:
            slot = payload[0]
            if slot >= 4:
                return self.status(cmd, 0x0C, seq)
            angles, step_mdeg = self.scenes[slot]
            for i, a in enumerate(angles):
                self.target[i] = self.logical_to_raw(i, a)
            self.step_target = int(round(step_mdeg * self.step_spr / 360000.0))
            self.step_enabled = 1
            return self.status(cmd, 0, seq)
        # Trajectory minimal support
        if cmd == cli.CMD_TRAJ_POINT and len(payload) == 6:
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_TRAJ_START and len(payload) in (0, 1):
            return self.status(cmd, 0, seq)
        if cmd == cli.CMD_TRAJ_CLEAR and len(payload) == 0:
            return self.status(cmd, 0, seq)
        return self.status(cmd, 0x01, seq)

    def telemetry_frame(self):
        if self.telemetry_ms == 0:
            return None
        now = time.monotonic()
        if now < self.telemetry_next:
            return None
        self.telemetry_next = now + self.telemetry_ms / 1000.0
        frame = self.response(0x84, self.status_payload(), self.telemetry_seq)
        self.telemetry_seq = (self.telemetry_seq + 1) & 0xFF
        return frame


def serve(pty_path):
    master, slave = pty.openpty()
    try:
        import tty
        tty.setraw(slave)
    except Exception:
        pass
    print(f"Virtual servo device on {os.ttyname(slave)}", flush=True)
    if pty_path:
        try:
            if os.path.lexists(pty_path):
                os.unlink(pty_path)
            os.symlink(os.ttyname(slave), pty_path)
            print(f"Symlink: {pty_path} -> {os.ttyname(slave)}", flush=True)
        except OSError as exc:
            print(f"warning: cannot create symlink {pty_path}: {exc}", file=sys.stderr)
    dev = SimDevice()
    buf = bytearray()
    try:
        while True:
            timeout = 0.01
            ready, _, _ = select.select([master], [], [], timeout)
            if ready:
                try:
                    data = os.read(master, 256)
                except OSError:
                    break
                if data:
                    buf.extend(data)
                    for cmd, payload, seq in cli.extract_frames(buf):
                        resp = dev.handle(cmd, payload, seq)
                        if resp:
                            os.write(master, resp)
            dev.tick()
            tf = dev.telemetry_frame()
            if tf:
                os.write(master, tf)
    except KeyboardInterrupt:
        pass
    finally:
        os.close(master)
        os.close(slave)


def main():
    parser = argparse.ArgumentParser(description="Virtual STM32 servo/stepper device")
    parser.add_argument("--link", help="optional symlink path, e.g. /tmp/servo_sim")
    args = parser.parse_args()
    serve(args.link)


if __name__ == "__main__":
    main()
