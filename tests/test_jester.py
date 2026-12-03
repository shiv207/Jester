"""Exercise the controller and driver together without energizing an arm."""

import io
import math
import struct
import time
import unittest
from contextlib import ExitStack, redirect_stderr, redirect_stdout
from unittest.mock import patch

from jester_pydobot import Dobot
from jester_pydobot.limits import HOME_JOINTS, MotionError
from main import main
from robot import RobotController, pair_leader_follower
from teleop import Mode, TeleopSession
from terminal import _command, run_terminal


def frame(command, control, params=b""):
    payload = bytes((command, control)) + params
    return bytes((170, 170, len(payload))) + payload + bytes((-sum(payload) % 256,))


class FakeSerial:
    def __init__(self, joints=HOME_JOINTS):
        self.joints = joints
        self.data = bytearray()
        self.writes = []
        self.settings = {}
        self.target = None
        self.queue_running = False
        self.index = 2**32 + 10
        self.complete_index = self.index
        self.alarm = bytes(16)
        self.sucking = False
        self.drop = set()
        self.corrupt = set()
        self.closed = False

    def reset_input_buffer(self):
        self.data.clear()

    def read(self, size):
        size = min(size, 3)
        result = self.data[:size]
        del self.data[:size]
        return result

    def write(self, data):
        assert data[:2] == bytes((170, 170))
        assert data[2] == len(data) - 4
        assert sum(data[3:]) % 256 == 0
        command, control, params = data[3], data[4], data[5:-1]
        self.writes.append((command, control, params))
        if command == 10:
            response = struct.pack("<8f", 260, 0, -8, 0, *self.joints)
        elif command == 20:
            response = self.alarm
        elif command in (80, 83):
            if control:
                self.settings[command] = params
            response = b"" if control else self.settings[command]
        elif command == 62:
            if control:
                self.sucking = bool(params[1])
            response = b"" if control else bytes((1, self.sucking))
        elif command == 242:
            self.queue_running = False
            response = b""
        elif command == 245:
            assert not self.queue_running
            self.target = None
            response = b""
        elif command == 240:
            assert self.target is None
            assert self.settings[80] == struct.pack("<8f", 30, 30, 30, 30, 60, 60, 60, 60)
            assert self.settings[83] == struct.pack("<2f", 100, 100)
            self.queue_running = True
            response = b""
        elif command == 84:
            assert self.queue_running
            assert self.target is None
            assert control == 3
            mode, *target = struct.unpack("<B4f", params)
            assert mode == 4
            self.target = tuple(target)
            self.index += 1
            response = struct.pack("<Q", self.index)
        elif command == 246:
            response = struct.pack("<Q", self.complete_index)
        else:
            raise AssertionError(f"Unexpected command {command}")

        if command not in self.drop:
            encoded = frame(command, control, response)
            if command in self.corrupt:
                encoded = encoded[:-1] + bytes(((encoded[-1] + 1) % 256,))
            self.data.extend(encoded)
        return len(data)

    def finish(self, *, arrive=True):
        if arrive:
            self.joints = self.target
        self.target = None
        self.complete_index = self.index

    def close(self):
        self.closed = True

    def commands(self, command):
        return [params for code, _, params in self.writes if code == command]


class DriverTests(unittest.TestCase):
    def setUp(self):
        self.serial = FakeSerial()
        serial_patch = patch("jester_pydobot.dobot.serial.Serial", return_value=self.serial)
        self.addCleanup(serial_patch.stop)
        serial_patch.start()
        self.device = Dobot("test")
        self.addCleanup(self.device.close)

    def test_read_only_connection_accepts_fragmented_frames(self):
        self.assertEqual(self.serial.writes, [])
        self.assertEqual(self.device.checked_pose()[4:], HOME_JOINTS)
        self.assertEqual([entry[0] for entry in self.serial.writes], [20, 10])

    def test_rejects_invalid_targets_including_wrist(self):
        self.device.prepare_motion()
        for target in [(0, 45, 45), (math.nan, 45, 45, 0), (0, 45, 45, math.inf),
                       (74, 45, 45, 0), (0, 31, 45, 0), (0, 45, 59, 0), (0, 45, 45, 90)]:
            with self.subTest(target=target), self.assertRaises(MotionError):
                self.device.move_joints(target)
        self.assertEqual(self.serial.commands(84), [])

    def test_outside_measured_envelope_or_firmware_alarm_prevents_arming(self):
        self.serial.joints = (0, 25, 45, 0)
        with self.assertRaisesRegex(MotionError, "Starting pose J2"):
            self.device.prepare_motion()
        self.serial.joints = HOME_JOINTS
        self.serial.alarm = bytes([1]) + bytes(15)
        with self.assertRaisesRegex(MotionError, "firmware alarm"):
            self.device.prepare_motion()
        self.assertEqual(self.serial.commands(240), [])
        self.assertEqual(self.serial.commands(84), [])

    def test_fresh_start_is_rechecked_after_arming(self):
        self.device.prepare_motion()
        self.serial.joints = (0, 45, 61, 0)
        with self.assertRaisesRegex(MotionError, "Starting pose J3"):
            self.device.move_joints((5, 45, 45, 0))
        self.assertEqual(self.serial.commands(84), [])

    def test_expired_leader_sample_sends_no_move(self):
        self.device.prepare_motion()
        with self.assertRaisesRegex(MotionError, "sample expired"):
            self.device.move_joints((15, 45, 45, 0), source_deadline=0.0)
        self.assertEqual(self.serial.commands(84), [])

    def test_follow_steps_and_allows_only_one_outstanding_move(self):
        self.device.prepare_motion()
        self.assertTrue(self.device.move_joints((73, 45, 45, -73), source_deadline=time.monotonic() + 1))
        self.assertEqual(self.serial.target, (4.0, 45.0, 45.0, -4.0))
        with self.assertRaisesRegex(MotionError, "idle queue"):
            self.device.move_joints((0, 45, 45, 0))
        self.assertFalse(self.device.poll_motion()[1])
        self.serial.finish()
        self.assertTrue(self.device.poll_motion()[1])
        self.assertEqual(len(self.serial.commands(84)), 1)

    def test_queue_index_without_measured_arrival_does_not_finish(self):
        self.device.prepare_motion()
        self.device.move_joints((5, 45, 45, 0))
        self.serial.finish(arrive=False)
        self.assertFalse(self.device.poll_motion()[1])
        with patch("jester_pydobot.dobot.time.monotonic", return_value=time.monotonic() + 20):
            with self.assertRaises(TimeoutError):
                self.device.poll_motion()

    def test_measured_overshoot_is_detected_inside_operating_envelope(self):
        self.device.prepare_motion()
        self.device.move_joints((5, 45, 45, 0))
        self.serial.joints = (7, 45, 45, 0)
        with self.assertRaisesRegex(MotionError, "Trajectory deviation J1"):
            self.device.poll_motion()

    def test_ack_loss_prevents_another_command(self):
        self.device.prepare_motion()
        self.serial.drop.add(84)
        with patch("jester_pydobot.dobot.RESPONSE_TIMEOUT", 0.01):
            with self.assertRaises(TimeoutError):
                self.device.move_joints((5, 45, 45, 0))
        with self.assertRaisesRegex(MotionError, "armed"):
            self.device.move_joints((10, 45, 45, 0))
        self.device.stop()
        self.assertIsNone(self.serial.target)
        self.assertEqual(len(self.serial.commands(84)), 1)

    def test_clear_is_attempted_even_when_force_stop_reply_is_lost(self):
        self.device.prepare_motion()
        self.device.move_joints((5, 45, 45, 0))
        self.serial.drop.add(242)
        with patch("jester_pydobot.dobot.RESPONSE_TIMEOUT", 0.01):
            with self.assertRaises(TimeoutError):
                self.device.stop()
        self.assertIsNone(self.serial.target)
        self.assertEqual([code for code, _, _ in self.serial.writes[-2:]], [242, 245])
        self.serial.drop.clear()

    def test_corrupt_pose_is_rejected(self):
        self.serial.corrupt.add(10)
        with self.assertRaisesRegex(OSError, "checksum"):
            self.device.checked_pose()


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.hardware = {"arm-a": FakeSerial((8, 40, 50, 1)), "arm-b": FakeSerial((-3, 50, 40, 2))}
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(patch("jester_pydobot.dobot.serial.Serial",
                                  side_effect=lambda port, **_: self.hardware[port]))
        self.session = TeleopSession(*(stack.enter_context(RobotController(port)) for port in self.hardware))

    def _home_both(self):
        session = self.session
        session.home("both")
        for port in self.hardware:
            session.tick()
            self.assertEqual(self.hardware[port].target, HOME_JOINTS)
            self.hardware[port].finish()
            session.tick()
        self.assertEqual(session.mode, Mode.PAUSED)

    def test_both_home_sequentially_and_swap_reverses_control_ports(self):
        with self.assertRaisesRegex(ValueError, "home"):
            self.session.start()
        self._home_both()
        self.session.start()
        self.hardware["arm-a"].joints = (85, 1, 89, -80)
        self.session.tick()
        self.assertAlmostEqual(self.hardware["arm-b"].target[0], 4)
        self.assertAlmostEqual(self.hardware["arm-b"].target[1], 45 - 13 * 4 / 73, places=5)
        self.assertAlmostEqual(self.hardware["arm-b"].target[2], 45 + 13 * 4 / 73, places=5)
        self.assertAlmostEqual(self.hardware["arm-b"].target[3], -4)
        self.session.pause()
        self.assertIsNone(self.hardware["arm-b"].target)
        self.hardware["arm-a"].joints = (1, 45, 45, 0)
        self.hardware["arm-b"].joints = (7, 45, 45, 0)
        self.session.swap()
        self.session.start()
        self.session.tick()
        self.assertEqual(self.hardware["arm-a"].target, (5.0, 45.0, 45.0, 0.0))

    def test_valid_leader_extremes_clamp_and_hold_all_four_joints(self):
        self._home_both()
        self.session.start()
        self.hardware["arm-a"].joints = (-90, 85, -10, 90)
        follower = self.hardware["arm-b"]
        for _ in range(20):
            self.session.tick()
            if follower.target is None:
                break
            follower.finish()
            self.session.tick()
        self.assertEqual(follower.joints, (-73, 58, 32, 73))
        moves = len(follower.commands(84))
        self.session.tick()
        self.assertEqual(len(follower.commands(84)), moves)

    def test_second_arm_preflight_failure_prevents_either_home_move(self):
        self.hardware["arm-b"].joints = (0, 20, 45, 0)
        with self.assertRaisesRegex(MotionError, "arm-b starting pose"):
            self.session.home("both")
        self.assertEqual(self.session.mode, Mode.PAUSED)
        for hardware in self.hardware.values():
            self.assertEqual(hardware.commands(84), [])

    def test_leader_read_failure_stops_follower_and_latches_fault(self):
        self._home_both()
        self.session.start()
        self.hardware["arm-a"].joints = (10, 45, 45, 0)
        self.session.tick()
        self.assertIsNotNone(self.hardware["arm-b"].target)
        self.hardware["arm-a"].corrupt.add(10)
        with self.assertRaises(OSError) as raised:
            self.session.tick()
        self.session.fault(raised.exception)
        self.assertEqual(self.session.mode, Mode.FAULT)
        self.assertIsNone(self.hardware["arm-b"].target)
        with self.assertRaisesRegex(ValueError, "latched"):
            self.session.start()

    def test_terminal_role_selection_and_reports_suction_on_selected_arm(self):
        output = io.StringIO()
        with redirect_stdout(output):
            role = _command(self.session, "follower", "leader")
            _command(self.session, role, "suction on")
            _command(self.session, role, "status both")
        self.assertTrue(self.hardware["arm-a"].sucking)
        self.assertFalse(self.hardware["arm-b"].sucking)
        self.assertIn("Leader arm-a | home pending | suction on", output.getvalue())
        self.assertIn("Follower arm-b | home pending | suction off", output.getvalue())

    def test_terminal_eof_closes_motion_session(self):
        self._home_both()
        output = io.StringIO()
        with patch("sys.stdin", io.StringIO("start\n")), redirect_stdout(output), redirect_stderr(output):
            self.assertEqual(run_terminal(self.session), 0)
        self.assertIn("Following arm-a → arm-b", output.getvalue())
        self.assertFalse(self.hardware["arm-b"].queue_running)


class EntryPointTests(unittest.TestCase):
    def test_explicit_status_does_not_write_control_commands(self):
        hardware = {name: FakeSerial() for name in ("arm-a", "arm-b")}
        output = io.StringIO()
        with patch("jester_pydobot.dobot.serial.Serial", side_effect=lambda port, **_: hardware[port]), redirect_stdout(output):
            self.assertEqual(main(["--status", "--leader", "arm-a", "--follower", "arm-b"]), 0)
        self.assertIn("Leader arm-a | Follower arm-b", output.getvalue())
        for serial in hardware.values():
            self.assertEqual([entry[0] for entry in serial.writes], [20, 10])
            self.assertTrue(serial.closed)

    def test_single_home_needs_only_the_explicitly_selected_arm(self):
        hardware = FakeSerial()
        with patch("jester_pydobot.dobot.serial.Serial", return_value=hardware) as opened, redirect_stdout(io.StringIO()):
            self.assertEqual(main(["--home", "follower", "--follower", "arm-b"]), 0)
        self.assertEqual(opened.call_args.args, ("arm-b",))
        self.assertEqual(hardware.commands(84), [])
        self.assertTrue(hardware.closed)

    def test_serial_aliases_cannot_be_assigned_to_both_roles(self):
        with self.assertRaisesRegex(RuntimeError, "different physical serial ports"):
            pair_leader_follower("/dev/tty.usbserial-123", "/dev/cu.usbserial-123")


if __name__ == "__main__":
    unittest.main()
