import serial
import struct
import time
import threading
import warnings
from math import isfinite

from .message import Message
from .enums import PTPMode
from .enums.CommunicationProtocolIDs import CommunicationProtocolIDs
from .enums.ControlValues import ControlValues

JOINT_LIMITS = ((-90, 90), (0, 85), (-10, 90), (-90, 90))


class Dobot:

    def __init__(self, port, verbose=False, *, read_only=False):
        threading.Thread.__init__(self)

        self._on = True
        self.port = port
        self.verbose = verbose
        self._read_only = read_only
        self.lock = threading.Lock()
        self.ser = serial.Serial(port,
                                 baudrate=115200,
                                 parity=serial.PARITY_NONE,
                                 stopbits=serial.STOPBITS_ONE,
                                 bytesize=serial.EIGHTBITS,
                                 write_timeout=0.8,
                                 exclusive=True)
        is_open = self.ser.isOpen()
        if self.verbose:
            print('pydobot: %s open' % self.ser.name if is_open else 'failed to open serial port')

        try:
            if read_only:
                self.checked_pose()
            else:
                self.stop_motion()
                self.start_motion()
                self._set_ptp_joint_params(200, 200, 200, 200, 200, 200, 200, 200)
                self._set_ptp_coordinate_params(velocity=200, acceleration=200)
                self._set_ptp_jump_params(10, 200)
                self._set_ptp_common_params(velocity=100, acceleration=100)
                self._get_pose()
        except BaseException:
            self.ser.close()
            raise

    """
        Gets the current command index
    """
    def _get_queued_cmd_current_index(self):
        response = self._request(CommunicationProtocolIDs.GET_QUEUED_CMD_CURRENT_INDEX, size=8)
        return struct.unpack('<Q', response)[0]

    """
        Gets the real-time pose of the Dobot
    """
    def _get_pose(self):
        msg = Message()
        msg.id = CommunicationProtocolIDs.GET_POSE
        response = self._send_command(msg)
        self.x = struct.unpack_from('f', response.params, 0)[0]
        self.y = struct.unpack_from('f', response.params, 4)[0]
        self.z = struct.unpack_from('f', response.params, 8)[0]
        self.r = struct.unpack_from('f', response.params, 12)[0]
        self.j1 = struct.unpack_from('f', response.params, 16)[0]
        self.j2 = struct.unpack_from('f', response.params, 20)[0]
        self.j3 = struct.unpack_from('f', response.params, 24)[0]
        self.j4 = struct.unpack_from('f', response.params, 28)[0]

        if self.verbose:
            print("pydobot: x:%03.1f \
                            y:%03.1f \
                            z:%03.1f \
                            r:%03.1f \
                            j1:%03.1f \
                            j2:%03.1f \
                            j3:%03.1f \
                            j4:%03.1f" %
                  (self.x, self.y, self.z, self.r, self.j1, self.j2, self.j3, self.j4))
        return response

    def _read_message(self):
        frame = bytearray()
        for _ in range(40):
            time.sleep(0.02)
            frame.extend(self.ser.read_all())
            if len(frame) < 3:
                continue
            if frame[:2] != b'\xaa\xaa' or frame[2] < 2:
                raise OSError(f'{self.port}: invalid response header')
            size = frame[2] + 4
            if len(frame) < size:
                continue
            if len(frame) != size or sum(frame[3:]) & 0xFF:
                raise OSError(f'{self.port}: invalid response length or checksum')
            msg = Message(bytes(frame))
            if self.verbose:
                print('pydobot: <<', msg)
            return msg
        return None

    def _send_command(self, msg, wait=False):
        control = msg.ctrl.value if isinstance(msg.ctrl, ControlValues) else msg.ctrl
        if self._read_only and control & 1:
            raise RuntimeError(f'{self.port}: external controller owns this arm')
        with self.lock:
            self._send_message(msg)
            response = self._read_message()

        if response is None:
            raise TimeoutError(f'{self.port}: no response from Dobot')

        if not wait:
            return response

        expected_idx = struct.unpack('<Q', response.params)[0]
        if self.verbose:
            print('pydobot: waiting for command', expected_idx)

        while True:
            current_idx = self._get_queued_cmd_current_index()

            if current_idx != expected_idx:
                time.sleep(0.1)
                continue

            if self.verbose:
                print('pydobot: command %d executed' % current_idx)
            break

        return response

    def _send_message(self, msg):
        time.sleep(0.02)
        if self.verbose:
            print('pydobot: >>', msg)
        frame = msg.bytes()
        if self.ser.write(frame) != len(frame):
            raise OSError(f'{self.port}: incomplete serial write')

    """
        Executes the CP Command
    """
    def _set_cp_cmd(self, x, y, z):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_CP_CMD
        msg.ctrl = ControlValues.THREE
        msg.params = bytearray(bytes([0x01]))
        msg.params.extend(bytearray(struct.pack('f', x)))
        msg.params.extend(bytearray(struct.pack('f', y)))
        msg.params.extend(bytearray(struct.pack('f', z)))
        msg.params.append(0x00)
        return self._send_command(msg)

    """
        Sets the status of the gripper
    """
    def _set_end_effector_gripper(self, enable=False):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_GET_END_EFFECTOR_GRIPPER
        msg.ctrl = ControlValues.THREE
        msg.params = bytearray([])
        msg.params.extend(bytearray([0x01]))
        if enable is True:
            msg.params.extend(bytearray([0x01]))
        else:
            msg.params.extend(bytearray([0x00]))
        return self._send_command(msg)

    """
        Sets the status of the suction cup
    """
    def _set_end_effector_suction_cup(self, enable=False):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_GET_END_EFFECTOR_SUCTION_CUP
        msg.ctrl = ControlValues.THREE
        msg.params = bytearray([])
        msg.params.extend(bytearray([0x01]))
        if enable is True:
            msg.params.extend(bytearray([0x01]))
        else:
            msg.params.extend(bytearray([0x00]))
        return self._send_command(msg)

    """
        Sets the velocity ratio and the acceleration ratio in PTP mode
    """
    def _set_ptp_joint_params(self, v_x, v_y, v_z, v_r, a_x, a_y, a_z, a_r):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_GET_PTP_JOINT_PARAMS
        msg.ctrl = ControlValues.THREE
        msg.params = bytearray([])
        msg.params.extend(bytearray(struct.pack('f', v_x)))
        msg.params.extend(bytearray(struct.pack('f', v_y)))
        msg.params.extend(bytearray(struct.pack('f', v_z)))
        msg.params.extend(bytearray(struct.pack('f', v_r)))
        msg.params.extend(bytearray(struct.pack('f', a_x)))
        msg.params.extend(bytearray(struct.pack('f', a_y)))
        msg.params.extend(bytearray(struct.pack('f', a_z)))
        msg.params.extend(bytearray(struct.pack('f', a_r)))
        return self._send_command(msg)

    """
        Sets the velocity and acceleration of the Cartesian coordinate axes in PTP mode
    """
    def _set_ptp_coordinate_params(self, velocity, acceleration):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_GET_PTP_COORDINATE_PARAMS
        msg.ctrl = ControlValues.THREE
        msg.params = bytearray([])
        msg.params.extend(bytearray(struct.pack('f', velocity)))
        msg.params.extend(bytearray(struct.pack('f', velocity)))
        msg.params.extend(bytearray(struct.pack('f', acceleration)))
        msg.params.extend(bytearray(struct.pack('f', acceleration)))
        return self._send_command(msg)

    """
       Sets the lifting height and the maximum lifting height in JUMP mode
    """
    def _set_ptp_jump_params(self, jump, limit):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_GET_PTP_JUMP_PARAMS
        msg.ctrl = ControlValues.THREE
        msg.params = bytearray([])
        msg.params.extend(bytearray(struct.pack('f', jump)))
        msg.params.extend(bytearray(struct.pack('f', limit)))
        return self._send_command(msg)


    """
        Sets the velocity ratio, acceleration ratio in PTP mode
    """
    def _set_ptp_common_params(self, velocity, acceleration):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_GET_PTP_COMMON_PARAMS
        msg.ctrl = ControlValues.THREE
        msg.params = bytearray([])
        msg.params.extend(bytearray(struct.pack('f', velocity)))
        msg.params.extend(bytearray(struct.pack('f', acceleration)))
        return self._send_command(msg)

    """
        Executes PTP command
    """
    def _set_ptp_cmd(self, x, y, z, r, mode, wait):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_PTP_CMD
        msg.ctrl = ControlValues.THREE
        msg.params = bytearray([])
        if mode == 4:
            msg.params.extend(bytearray([mode]))
        else:
            msg.params.extend(bytearray([mode.value]))
        msg.params.extend(bytearray(struct.pack('f', x)))
        msg.params.extend(bytearray(struct.pack('f', y)))
        msg.params.extend(bytearray(struct.pack('f', z)))
        msg.params.extend(bytearray(struct.pack('f', r)))
        return self._send_command(msg, wait)

    """
        Clears command queue
    """
    def _set_queued_cmd_clear(self):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_QUEUED_CMD_CLEAR
        msg.ctrl = ControlValues.ONE
        return self._send_command(msg)

    """
        Start command
    """
    def _set_queued_cmd_start_exec(self):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_QUEUED_CMD_START_EXEC
        msg.ctrl = ControlValues.ONE
        return self._send_command(msg)

    """
        Wait command
    """
    def _set_wait_cmd(self, ms):
        msg = Message()
        msg.id = 110
        msg.ctrl = 0x03
        msg.params = bytearray(struct.pack('I', ms))
        return self._send_command(msg)

    """
        Stop command
    """
    def _set_queued_cmd_stop_exec(self):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_QUEUED_CMD_STOP_EXEC
        msg.ctrl = ControlValues.ONE
        return self._send_command(msg)

    def _get_eio_level(self, address):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_GET_EIO
        msg.ctrl = ControlValues.ZERO
        msg.params = bytearray([])
        msg.params.extend(bytearray([address]))
        return self._send_command(msg)

    def _set_eio_level(self, address, level):
        msg = Message()
        msg.id = CommunicationProtocolIDs.SET_GET_EIO
        msg.ctrl = ControlValues.ONE
        msg.params = bytearray([])
        msg.params.extend(bytearray([address]))
        msg.params.extend(bytearray([level]))
        return self._send_command(msg)

    def get_eio(self, addr):
        return self._get_eio_level(addr)

    def set_eio(self, addr, val):
        return self._set_eio_level(addr, val)

    def close(self):
        self._on = False
        self.lock.acquire()
        self.ser.close()
        if self.verbose:
            print('pydobot: %s closed' % self.ser.name)
        self.lock.release()

    def go(self, x, y, z, r=0.):
        warnings.warn('go() is deprecated, use move_to() instead')
        self.move_to(x, y, z, r)

    def move_to(self, x, y, z, r, wait=False):
        self._set_ptp_cmd(x, y, z, r, mode=PTPMode.MOVL_XYZ, wait=wait)

    def _request(self, command, *, control=0, payload=b'', size=0):
        message = Message()
        message.id = command
        message.ctrl = control
        message.params = payload
        response = self._send_command(message)
        if response.id != command.value or response.ctrl != control or len(response.params) != size:
            raise OSError(f'{self.port}: unexpected {command.name} response')
        return response.params

    def checked_pose(self):
        alarms = self._request(CommunicationProtocolIDs.GET_ALARMS_STATE, size=16)
        if any(alarms):
            raise RuntimeError(f'{self.port}: firmware alarm {alarms.hex()}')
        pose = struct.unpack('<8f', self._request(CommunicationProtocolIDs.GET_POSE, size=32))
        if not all(map(isfinite, pose)):
            raise RuntimeError(f'{self.port}: non-finite pose')
        for axis, (joint, (low, high)) in enumerate(zip(pose[4:], JOINT_LIMITS), 1):
            if not low <= joint <= high:
                raise RuntimeError(f'{self.port}: reported J{axis}={joint:.2f}° outside {low}° to {high}°')
        return pose

    def start_motion(self):
        self._request(CommunicationProtocolIDs.SET_QUEUED_CMD_START_EXEC, control=1)

    def stop_motion(self):
        try:
            self._request(CommunicationProtocolIDs.SET_QUEUED_CMD_FORCE_STOP_EXEC, control=1)
        finally:
            self._request(CommunicationProtocolIDs.SET_QUEUED_CMD_CLEAR, control=1)

    def move_to_joints(self, target, *, tolerance=0.5, timeout=12.0):
        """Return verified joint arrival with a stopped queue."""
        if len(target) != 4 or any(not low <= joint <= high for joint, (low, high) in zip(target, JOINT_LIMITS)):
            raise ValueError(f'{self.port}: invalid joint target {target}')
        self.stop_motion()
        pose = self.checked_pose()
        if max(abs(a - b) for a, b in zip(pose[4:], target)) <= tolerance:
            return pose

        settings = (
            (CommunicationProtocolIDs.SET_GET_PTP_JOINT_PARAMS, struct.pack('<8f', *([15.] * 4 + [30.] * 4))),
            (CommunicationProtocolIDs.SET_GET_PTP_COMMON_PARAMS, struct.pack('<2f', 100., 100.)),
        )
        original = [(command, self._request(command, size=len(payload))) for command, payload in settings]
        try:
            for command, payload in settings:
                self._request(command, control=1, payload=payload)
                if self._request(command, size=len(payload)) != payload:
                    raise RuntimeError(f'{self.port}: homing parameters failed readback')
            self.start_motion()
            payload = struct.pack('<B4f', PTPMode.MOVJ_ANGLE.value, *target)
            index, = struct.unpack('<Q', self._request(CommunicationProtocolIDs.SET_PTP_CMD,
                                                      control=3, payload=payload, size=8))
            deadline = time.monotonic() + timeout
            corridor = tuple((min(a, b) - 1.0, max(a, b) + 1.0) for a, b in zip(pose[4:], target))
            while time.monotonic() < deadline:
                pose = self.checked_pose()
                if any(not low <= joint <= high for joint, (low, high) in zip(pose[4:], corridor)):
                    raise RuntimeError(f'{self.port}: homing deviated from the expected joint path: {pose[4:]}')
                complete = self._get_queued_cmd_current_index() == index
                if complete and max(abs(a - b) for a, b in zip(pose[4:], target)) <= tolerance:
                    return pose
                time.sleep(0.05)
            raise TimeoutError(f'{self.port}: shared home timed out, reported {pose[4:]}, target {target}')
        finally:
            self.stop_motion()
            for command, payload in original:
                self._request(command, control=1, payload=payload)

    def suck(self, enable, *, queued=True):
        if queued:
            self._set_end_effector_suction_cup(enable)
        else:
            self._request(CommunicationProtocolIDs.SET_GET_END_EFFECTOR_SUCTION_CUP,
                          control=1, payload=bytes((1, bool(enable))))

    def grip(self, enable):
        self._set_end_effector_gripper(enable)

    def speed(self, velocity=100., acceleration=100.):
        self._set_ptp_common_params(velocity, acceleration)
        self._set_ptp_coordinate_params(velocity, acceleration)

    def set_cartesian_motion(self, *, velocity, acceleration):
        """Set and verify the XYZ limits while preserving the wrist limits."""
        command = CommunicationProtocolIDs.SET_GET_PTP_COORDINATE_PARAMS
        _, wrist_velocity, _, wrist_acceleration = struct.unpack('<4f', self._request(command, size=16))
        payload = struct.pack('<4f', velocity, wrist_velocity, acceleration, wrist_acceleration)
        self._request(command, control=1, payload=payload)
        if self._request(command, size=len(payload)) != payload:
            raise RuntimeError(f'{self.port}: Cartesian motion settings failed readback')

    def wait(self, ms):
        self._set_wait_cmd(ms)

    def pose(self):
        response = self._get_pose()
        x = struct.unpack_from('f', response.params, 0)[0]
        y = struct.unpack_from('f', response.params, 4)[0]
        z = struct.unpack_from('f', response.params, 8)[0]
        r = struct.unpack_from('f', response.params, 12)[0]
        j1 = struct.unpack_from('f', response.params, 16)[0]
        j2 = struct.unpack_from('f', response.params, 20)[0]
        j3 = struct.unpack_from('f', response.params, 24)[0]
        j4 = struct.unpack_from('f', response.params, 28)[0]
        return x, y, z, r, j1, j2, j3, j4
