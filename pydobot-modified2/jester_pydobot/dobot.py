"""JESTER's local PyDobot driver for the four-axis Dobot Magician."""

import struct
import time
from dataclasses import dataclass
from math import isfinite
from threading import RLock

import serial

from .enums import PTPMode
from .enums.CommunicationProtocolIDs import CommunicationProtocolIDs as Command
from .limits import (
    ARRIVAL_TOLERANCE_DEG,
    COMMAND_LIMITS,
    FOLLOW_STEP_DEG,
    OPERATING_LIMITS,
    MotionError,
    joint_error,
    validate_joints,
)
from .message import Message

RESPONSE_TIMEOUT = 0.25
HOME_TIMEOUT = 12.0
FOLLOW_TIMEOUT = 1.5
TRACKING_TOLERANCE_DEG = 1.0
JOINT_SPEED = 30.0  # degrees/s
JOINT_ACCELERATION = 60.0  # degrees/s²


@dataclass(frozen=True)
class PendingMove:
    index: int
    deadline: float
    target: tuple
    corridor: tuple


class Dobot:
    def __init__(self, port, verbose=False):
        self.verbose = verbose
        self._lock = RLock()
        self._armed = False
        self._stop_needed = False
        self._pending = None
        self._suction_touched = False
        self.ser = serial.Serial(port, baudrate=115200, timeout=0.025,
                                 write_timeout=RESPONSE_TIMEOUT, exclusive=True)
        try:
            self.ser.reset_input_buffer()
        except BaseException:
            self.ser.close()
            raise

    def _read_exact(self, size, deadline):
        data = bytearray()
        while len(data) < size and time.monotonic() < deadline:
            data.extend(self.ser.read(size - len(data)))
        if len(data) != size or time.monotonic() >= deadline:
            raise TimeoutError("Timed out reading Dobot response")
        return bytes(data)

    def _request(self, command, ctrl=0, params=b"", *, size=0, stopping=False):
        request = Message(command.value, ctrl, params).bytes()
        with self._lock:
            if self.verbose:
                print(f"pydobot: >> {request.hex(' ')}")
            if self.ser.write(request) != len(request):
                raise OSError("Incomplete Dobot serial write")
            deadline = time.monotonic() + RESPONSE_TIMEOUT
            while True:
                header = self._read_exact(3, deadline)
                if header[:2] != b"\xaa\xaa" or header[2] < 2:
                    raise OSError("Invalid Dobot response header")
                frame = header + self._read_exact(header[2] + 1, deadline)
                try:
                    response = Message.from_bytes(frame)
                except ValueError as error:
                    raise OSError(str(error)) from error
                if self.verbose:
                    print(f"pydobot: << {frame.hex(' ')}")
                if response.id == command.value and response.ctrl == ctrl:
                    if len(response.params) != size:
                        raise OSError(f"Unexpected {command.name} response size")
                    return response.params
                # After an ambiguous write, a delayed reply can precede the stop acknowledgement.
                if not stopping:
                    raise OSError(f"Unexpected reply to {command.name}")

    def pose(self):
        pose = struct.unpack("<8f", self._request(Command.GET_POSE, size=32))
        if not all(map(isfinite, pose)):
            raise MotionError("Dobot returned non-finite pose telemetry")
        return pose

    def checked_pose(self):
        alarms = self._request(Command.GET_ALARMS_STATE, size=16)
        if any(alarms):
            raise MotionError(f"Dobot firmware alarm ({alarms.hex()})")
        return self.pose()

    def prepare_motion(self):
        """Claim an empty queue and apply low-speed joint parameters."""
        with self._lock:
            if self._armed:
                raise MotionError("Motion is already armed")
            self.stop()
            validate_joints(self.checked_pose()[4:], OPERATING_LIMITS, "Starting pose")
            params = struct.pack("<8f", *([JOINT_SPEED] * 4 + [JOINT_ACCELERATION] * 4))
            self._request(Command.SET_GET_PTP_JOINT_PARAMS, 1, params)
            ratios = struct.pack("<2f", 100.0, 100.0)
            self._request(Command.SET_GET_PTP_COMMON_PARAMS, 1, ratios)
            if (self._request(Command.SET_GET_PTP_JOINT_PARAMS, size=32) != params or
                    self._request(Command.SET_GET_PTP_COMMON_PARAMS, size=8) != ratios):
                raise MotionError("Dobot did not apply the requested motion limits")
            self._stop_needed = True  # START may have taken effect even if its reply is lost.
            self._request(Command.SET_QUEUED_CMD_START_EXEC, 1)
            self._armed = True

    def move_joints(self, target, *, source_deadline=None):
        """Validate and queue a single absolute MOVJ_ANGLE command."""
        with self._lock:
            if not self._armed or self._pending is not None:
                raise MotionError("Joint move requires an armed, idle queue")
            validate_joints(target, COMMAND_LIMITS, "Target")
            current = self.checked_pose()[4:]
            validate_joints(current, OPERATING_LIMITS, "Starting pose")
            distance = joint_error(current, target)
            if distance <= ARRIVAL_TOLERANCE_DEG:
                return False
            if source_deadline is not None and distance > FOLLOW_STEP_DEG:
                fraction = FOLLOW_STEP_DEG / distance
                # Keep the final step inside the command envelope even if the
                # measured arm started in its narrow tracking margin.
                target = tuple(
                    max(low, min(a + (b - a) * fraction, high))
                    for a, b, (low, high) in zip(current, target, COMMAND_LIMITS)
                )
            validate_joints(target, COMMAND_LIMITS, "Joint command")
            payload = struct.pack("<B4f", PTPMode.MOVJ_ANGLE.value, *target)
            if source_deadline is not None and time.monotonic() >= source_deadline:
                raise MotionError("Leader sample expired before the joint command could be sent")
            try:
                index, = struct.unpack("<Q", self._request(Command.SET_PTP_CMD, 3, payload, size=8))
            except BaseException:
                self._armed = False
                raise
            corridor = tuple(
                (min(a, b) - TRACKING_TOLERANCE_DEG, max(a, b) + TRACKING_TOLERANCE_DEG)
                for a, b in zip(current, target)
            )
            timeout = FOLLOW_TIMEOUT if source_deadline is not None else HOME_TIMEOUT
            self._pending = PendingMove(index, time.monotonic() + timeout, tuple(target), corridor)
            return True

    def poll_motion(self):
        """Return measured pose and whether the current move has settled."""
        with self._lock:
            move = self._pending
            if move is None:
                raise MotionError("No motion to monitor")
            if time.monotonic() >= move.deadline:
                raise TimeoutError("Dobot move did not reach its target before the deadline")
            index, = struct.unpack("<Q", self._request(Command.GET_QUEUED_CMD_CURRENT_INDEX, size=8))
            pose = self.checked_pose()
            validate_joints(pose[4:], OPERATING_LIMITS, "Measured pose")
            validate_joints(pose[4:], move.corridor, "Trajectory deviation")
            if index == move.index and joint_error(pose[4:], move.target) <= ARRIVAL_TOLERANCE_DEG:
                self._pending = None
            return pose, self._pending is None

    def stop(self):
        """Disarm, force-stop execution, and clear the queue."""
        with self._lock:
            self._armed = False
            self._pending = None
            self._stop_needed = True
            try:
                self._request(Command.SET_QUEUED_CMD_FORCE_STOP_EXEC, 1, stopping=True)
            finally:
                self._request(Command.SET_QUEUED_CMD_CLEAR, 1, stopping=True)
            self._stop_needed = False

    def suction(self):
        control, enabled = self._request(Command.SET_GET_END_EFFECTOR_SUCTION_CUP, size=2)
        if control not in (0, 1) or enabled not in (0, 1):
            raise OSError("Invalid Dobot suction state")
        return bool(control and enabled)

    def suck(self, enable):
        self._suction_touched = True
        self._request(Command.SET_GET_END_EFFECTOR_SUCTION_CUP, 1, bytes((1, bool(enable))))
        self._suction_touched = bool(enable)

    def grip(self, enable):
        self._request(Command.SET_GET_END_EFFECTOR_GRIPPER, 1, bytes((1, bool(enable))))

    def get_eio(self, address):
        return self._request(Command.SET_GET_EIO, params=bytes((address,)), size=2)[1]

    def set_eio(self, address, value):
        self._request(Command.SET_GET_EIO, 1, bytes((address, value)))

    def close(self):
        with self._lock:
            try:
                if self._stop_needed:
                    self.stop()
            finally:
                try:
                    if self._suction_touched:
                        self.suck(False)
                finally:
                    self.ser.close()
