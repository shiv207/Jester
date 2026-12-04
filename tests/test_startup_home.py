import io
import struct
import unittest
from contextlib import redirect_stdout
from unittest.mock import patch

import main
from pydobot import Dobot


class BenchSerial:
    def __init__(self, *, move=True, home_x=259.0):
        self.joints = (40.0, 30.0, 55.0, 0.0)
        self.move = move
        self.home_x = home_x
        self.alarms = bytes(16)
        self.index = 0
        self.settings = {}
        self.motion = []
        self.writes = []
        self.stopped = False
        self.closed = False
        self.data = bytearray()

    def isOpen(self):
        return True

    def close(self):
        self.closed = True

    def read_all(self):
        chunk = self.data[:3]
        del self.data[:3]
        return bytes(chunk)

    def write(self, packet):
        self.assert_frame(packet)
        command, control = packet[3:5]
        self.writes.append((command, control))
        payload = bytes(packet[5:-1])
        result = b""
        if command == 10:
            result = struct.pack("<8f", self.home_x, 0.0, -8.5, 0.0, *self.joints)
        elif command == 20:
            result = self.alarms
        elif command in (80, 81, 82, 83):
            if control:
                self.settings[command] = payload
            else:
                result = self.settings[command]
        elif command == 84:
            assert not self.stopped
            mode, *target = struct.unpack("<B4f", payload)
            self.motion.append((mode, tuple(target)))
            if self.move:
                self.joints = tuple(target)
        elif command == 240:
            self.stopped = False
        elif command == 242:
            self.stopped = True
        elif command == 246:
            result = struct.pack("<Q", self.index)
        else:
            assert command == 245
        if control == 3:
            self.index += 1
            result = struct.pack("<Q", self.index)
        payload = bytes((command, control)) + result
        self.data.extend(b"\xaa\xaa" + bytes((len(payload),)) + payload + bytes((-sum(payload) & 0xFF,)))
        return len(packet)

    @staticmethod
    def assert_frame(packet):
        assert packet[:2] == b"\xaa\xaa"
        assert packet[2] == len(packet) - 4
        assert sum(packet[3:]) & 0xFF == 0


class StartupHomeTests(unittest.TestCase):
    def connect(self, hardware):
        with patch("pydobot.dobot.serial.Serial", return_value=hardware):
            arm = Dobot("test-port")
        self.addCleanup(arm.close)
        return arm

    @patch("pydobot.dobot.time.sleep")
    def test_factory_joint_move_is_verified_and_leaves_the_queue_stopped(self, _sleep):
        hardware = BenchSerial()
        arm = self.connect(hardware)
        original_settings = hardware.settings.copy()
        pose = arm.move_to_joints((0.0, 45.0, 45.0, 0.0))
        self.assertEqual(hardware.motion, [(4, (0.0, 45.0, 45.0, 0.0))])
        self.assertEqual(pose[4:], (0.0, 45.0, 45.0, 0.0))
        self.assertTrue(hardware.stopped)
        self.assertEqual(hardware.settings, original_settings)

    @patch("pydobot.dobot.time.sleep")
    def test_queue_completion_with_stalled_joints_fails_and_stops(self, _sleep):
        hardware = BenchSerial(move=False)
        arm = self.connect(hardware)
        with self.assertRaisesRegex(TimeoutError, "test-port.*reported.*target"):
            arm.move_to_joints((0.0, 45.0, 45.0, 0.0), timeout=0.01)
        self.assertTrue(hardware.stopped)
        self.assertEqual(len(hardware.motion), 1)

    def run_startup(self, leader, follower, console, *, external_leader=False):
        ports = {"leader-port": leader, "follower-port": follower}
        argv = ["main.py", "--leader", "leader-port", "--follower", "follower-port"]
        if external_leader:
            argv.append("--external-leader")
        with (
            patch("sys.argv", argv),
            patch("pydobot.dobot.serial.Serial", side_effect=lambda port, **_: ports[port]),
            patch("pydobot.dobot.time.sleep"),
            patch.object(main, "run_console", console),
            redirect_stdout(io.StringIO()),
        ):
            main.main()

    def test_app_starts_following_from_both_measured_homes(self):
        leader_arm = BenchSerial(home_x=262.0)
        follower_arm = BenchSerial(home_x=259.0)
        calls = []

        def console(leader, follower):
            calls.append(True)
            self.assertEqual(leader.home.joints, (0.0, 45.0, 45.0, 0.0))
            self.assertEqual(follower.home.joints, leader.home.joints)
            self.assertEqual(struct.unpack("<4f", follower_arm.settings[81]), (200.0, 150.0, 200.0, 150.0))
            self.assertEqual(struct.unpack("<2f", follower_arm.settings[83]), (150.0, 150.0))
            self.assertEqual(struct.unpack("<4f", leader_arm.settings[81]), (80.0, 80.0, 80.0, 80.0))
            self.assertFalse(follower.follow_jester(leader.home, leader.home))
            self.assertEqual(len(follower_arm.motion), 1)

        self.run_startup(leader_arm, follower_arm, console)
        self.assertEqual(calls, [True])
        self.assertTrue(leader_arm.closed and follower_arm.closed)

    def test_app_fails_preflight_before_moving_either_arm(self):
        leader_arm, follower_arm = BenchSerial(), BenchSerial()
        follower_arm.alarms = b"\x01" + bytes(15)
        with self.assertRaisesRegex(RuntimeError, "follower-port.*firmware alarm"):
            self.run_startup(leader_arm, follower_arm, lambda *_: self.fail("Console opened despite an alarm"))
        self.assertEqual(leader_arm.motion, [])
        self.assertEqual(follower_arm.motion, [])
        self.assertTrue(leader_arm.closed and follower_arm.closed)

    def test_external_controller_owns_leader_and_tracking_stops_on_pose_failure(self):
        leader_arm, follower_arm = BenchSerial(), BenchSerial()
        leader_arm.joints = (12.0, 42.0, 48.0, 0.0)

        def console(leader, follower):
            self.assertEqual(leader.home.joints, follower.home.joints)
            self.assertEqual(len(follower_arm.motion), 1)
            self.assertEqual(follower_arm.motion[0], (4, leader_arm.joints))
            leader_arm.home_x += 8.0
            self.assertTrue(follower.follow_jester(leader.read_pose(), leader.home))
            leader_arm.alarms = b"\x01" + bytes(15)
            leader.read_pose()

        with self.assertRaisesRegex(RuntimeError, "leader-port.*firmware alarm"):
            self.run_startup(leader_arm, follower_arm, console, external_leader=True)
        self.assertTrue(leader_arm.writes)
        self.assertTrue(all(control == 0 for _, control in leader_arm.writes))
        self.assertEqual([mode for mode, _ in follower_arm.motion], [4, 2])
        self.assertTrue(follower_arm.stopped)
        self.assertTrue(leader_arm.closed and follower_arm.closed)

    def test_external_leader_outside_following_workspace_prevents_follower_startup(self):
        leader_arm, follower_arm = BenchSerial(home_x=100.0), BenchSerial()
        with self.assertRaisesRegex(RuntimeError, "leader-port.*following workspace"):
            self.run_startup(leader_arm, follower_arm, lambda *_: self.fail("Console opened"),
                             external_leader=True)
        self.assertFalse(follower_arm.writes)
        self.assertTrue(all(control == 0 for _, control in leader_arm.writes))
        self.assertTrue(leader_arm.closed)
