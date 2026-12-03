"""StatusFrameCounter: counts RobStride status frames (comm type 2) per motor, from a raw CAN socket."""

import struct

from b601_rs_node.canwatch import StatusFrameCounter, status_frame

EFF = 0x80000000


def ext_id(comm, motor, host, fault=0):
    return EFF | (comm << 24) | (((fault << 8) | motor) << 8) | host


def frame(can_id, data=b"\0" * 8):
    return struct.pack("=IB3x8s", can_id, len(data), data)


class FakeSocket:
    def __init__(self, frames):
        self.frames = list(frames)

    def recv(self, n):
        if not self.frames:
            raise BlockingIOError
        return self.frames.pop(0)

    def close(self):
        pass


def test_status_frame_parsed():
    assert status_frame(ext_id(2, 3, 0xFD), 0xFD) == (3, 0)
    assert status_frame(ext_id(2, 3, 0xFD, fault=0x04), 0xFD) == (3, 0x04)


def test_other_frames_ignored():
    assert status_frame(ext_id(1, 3, 0xFD), 0xFD) is None  # an MIT command (ours)
    assert status_frame(ext_id(4, 3, 0xFD), 0xFD) is None  # a disable (ours)
    assert status_frame((2 << 24) | (3 << 8) | 0xFD, 0xFD) is None  # standard-frame flag missing: not extended
    assert status_frame(ext_id(2, 3, 0x01), 0xFD) is None  # a status frame for another host


def test_drain_counts_per_motor_and_empties():
    sock = FakeSocket([frame(ext_id(2, 1, 0xFD)), frame(ext_id(2, 1, 0xFD)), frame(ext_id(1, 2, 0xFD)),
                       frame(ext_id(2, 3, 0xFD, fault=0x08)), frame(ext_id(2, 4, 0x01))])
    counter = StatusFrameCounter("can0", host_id=0xFD, sock=sock)
    counts = counter.drain()
    assert counts == {1: (2, 0), 3: (1, 0x08)}
    assert counter.drain() == {}
