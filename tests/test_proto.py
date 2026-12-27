import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import servo_cli  # noqa: E402
import servo_sim  # noqa: E402


class ProtocolFrameTests(unittest.TestCase):
    def test_crc16_known_vector(self):
        self.assertEqual(servo_cli.crc16_ccitt_false(b"123456789"), 0x29B1)
        self.assertEqual(servo_cli.crc16_ccitt_false(b""), 0xFFFF)

    def test_build_frame_layout(self):
        frame = servo_cli.build_frame(servo_cli.CMD_SET_TARGET, bytes([2, 90]), seq=0x34)
        self.assertEqual(frame[:2], bytes([0xAA, 0x55]))
        self.assertEqual(frame[2], 0x01)
        self.assertEqual(frame[3], 2)
        self.assertEqual(frame[4], 0x34)
        self.assertEqual(frame[5:7], bytes([2, 90]))
        crc = servo_cli.crc16_ccitt_false(frame[2:7])
        self.assertEqual(frame[7], crc & 0xFF)
        self.assertEqual(frame[8], crc >> 8)
        self.assertEqual(len(frame), 9)

    def test_extract_multiple_and_partial_frames(self):
        f1 = servo_cli.build_frame(servo_cli.CMD_PING, b"", seq=1)
        f2 = servo_cli.build_frame(servo_cli.CMD_STEPPER_TARGET_DEG, (90000).to_bytes(4, "little"), seq=2)
        buf = bytearray(f1 + f2)
        frames = servo_cli.extract_frames(buf)
        self.assertEqual(frames, [(0x03, b"", 1), (0x1F, (90000).to_bytes(4, "little"), 2)])
        self.assertEqual(buf, bytearray())

        buf = bytearray(f1[:4])
        self.assertEqual(servo_cli.extract_frames(buf), [])
        self.assertEqual(buf, bytearray(f1[:4]))
        buf.extend(f1[4:])
        self.assertEqual(servo_cli.extract_frames(buf), [(0x03, b"", 1)])

    def test_extract_skips_garbage_and_bad_crc(self):
        good = servo_cli.build_frame(servo_cli.CMD_GET_STATUS, b"", seq=7)
        bad = bytearray(good)
        bad[-1] ^= 0xFF
        buf = bytearray(b"\x00\x11\x22\xAA" + bytes(bad) + good)
        frames = servo_cli.extract_frames(buf)
        self.assertEqual(frames, [(0x04, b"", 7)])

    def test_extract_rejects_oversized_length(self):
        buf = bytearray([0xAA, 0x55, 0x01, 0xFF, 0x00])
        self.assertEqual(servo_cli.extract_frames(buf), [])
        self.assertNotIn(bytes([0xAA, 0x55, 0x01, 0xFF]), buf)

    def test_cli_parser_accepts_stepper_deg(self):
        args = servo_cli.build_parser().parse_args(["stepper-deg", "90.5", "--wait"])
        self.assertEqual(args.degrees, 90.5)
        self.assertTrue(args.wait)

    def test_cli_parser_accepts_stepper_config_commands(self):
        parser = servo_cli.build_parser()
        args = parser.parse_args(["stepper-limits", "-90", "90"])
        self.assertEqual((args.min_deg, args.max_deg), (-90.0, 90.0))
        args = parser.parse_args(["stepper-steps-per-rev", "2048"])
        self.assertEqual(args.steps_per_rev, 2048)
        args = parser.parse_args(["stepper-restore", "1"])
        self.assertEqual(args.enable, 1)
        args = parser.parse_args(["stepper-config"])
        self.assertIs(args.func, servo_cli.cmd_stepper_config)
        args = parser.parse_args(["events"])
        self.assertIs(args.func, servo_cli.cmd_events)
        args = parser.parse_args(["clear-events"])
        self.assertIs(args.func, servo_cli.cmd_clear_events)

    def test_build_frame_max_payload_and_overflow(self):
        frame = servo_cli.build_frame(servo_cli.CMD_GET_DIAG, b"\x00" * 16, seq=0)
        self.assertEqual(len(frame), 23)
        with self.assertRaises(ValueError):
            servo_cli.build_frame(servo_cli.CMD_GET_DIAG, b"\x00" * 17, seq=0)


class SimulatorTests(unittest.TestCase):
    def _parse_response(self, raw):
        frames = servo_cli.extract_frames(bytearray(raw))
        self.assertEqual(len(frames), 1)
        return frames[0]

    def test_ping_and_status(self):
        dev = servo_sim.SimDevice()
        dev.selftest_until = 0.0
        cmd, payload, seq = self._parse_response(dev.handle(servo_cli.CMD_PING, b"", 5))
        self.assertEqual((cmd, payload, seq), (0x83, b"\x00", 5))
        cmd, payload, seq = self._parse_response(dev.handle(servo_cli.CMD_GET_STATUS, b"", 6))
        self.assertEqual(cmd, 0x84)
        self.assertEqual(len(payload), 10)
        self.assertEqual(payload[0], 0)

    def test_target_and_stepper(self):
        dev = servo_sim.SimDevice()
        dev.selftest_until = 0.0
        cmd, payload, _ = self._parse_response(dev.handle(servo_cli.CMD_SET_TARGET, bytes([1, 45]), 1))
        self.assertEqual((cmd, payload), (0x81, b"\x00"))
        self.assertNotEqual(dev.target[0], 90)
        cmd, payload, _ = self._parse_response(
            dev.handle(servo_cli.CMD_STEPPER_TARGET_DEG, (90000).to_bytes(4, "little"), 2)
        )
        self.assertEqual(payload, b"\x00")
        self.assertEqual(dev.step_target, 1024)
        cmd, payload, _ = self._parse_response(dev.handle(servo_cli.CMD_STEPPER_GET_ANGLE, b"", 3))
        self.assertEqual(cmd, 0xA0)
        self.assertEqual(len(payload), 11)
        pos_mdeg = int.from_bytes(payload[1:5], "little", signed=True)
        target_mdeg = int.from_bytes(payload[5:9], "little", signed=True)
        self.assertEqual(target_mdeg, 90000)
        self.assertGreaterEqual(pos_mdeg, 0)
        self.assertLess(pos_mdeg, 1000)


if __name__ == "__main__":
    unittest.main()
