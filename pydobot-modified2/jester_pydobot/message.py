"""Dobot Magician wire framing for immediate and queued commands."""

from dataclasses import dataclass


@dataclass(frozen=True)
class Message:
    id: int
    ctrl: int
    params: bytes = b""

    def bytes(self):
        payload = bytes((self.id, self.ctrl)) + self.params
        return b"\xaa\xaa" + bytes((len(payload),)) + payload + bytes((-sum(payload) & 0xff,))

    @classmethod
    def from_bytes(cls, frame):
        if len(frame) < 6 or frame[:2] != b"\xaa\xaa" or frame[2] != len(frame) - 4:
            raise ValueError("Invalid Dobot frame length or header")
        if sum(frame[3:]) & 0xff:
            raise ValueError("Invalid Dobot frame checksum")
        return cls(frame[3], frame[4], bytes(frame[5:-1]))
