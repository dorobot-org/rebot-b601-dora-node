"""Count the RobStride status frames each motor sends, from a raw CAN socket of our own.

motorbridge keeps only the last decoded frame per motor, with no timestamp or counter, so "did this motor answer
since the last tick?" cannot be read from it (and a motor holding still repeats frames exactly). A second raw
socket on the same interface receives every frame on the bus, motorbridge's untouched: here each status frame
(comm type 2, addressed to our host ID) is counted per motor, with the fault bits it carries.

Extended ID of a RobStride frame: comm type in bits 24-28, then 16 bits of data (for a status frame: the
motor ID in bits 8-15, fault bits in 16-21, mode in 22-23), then the host ID in bits 0-7.
"""

import socket
import struct
from typing import Dict, Optional, Tuple

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_EFF_MASK = 0x1FFFFFFF
OPERATION_STATUS = 2
_FRAME = struct.Struct("=IB3x8s")


def status_frame(can_id: int, host_id: int) -> Optional[Tuple[int, int]]:
    """(motor ID, fault bits) if `can_id` (as read from a raw socket) is a status frame for `host_id`."""
    if not can_id & CAN_EFF_FLAG or can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG):
        return None
    arb = can_id & CAN_EFF_MASK
    if (arb >> 24) & 0x1F != OPERATION_STATUS or arb & 0xFF != host_id:
        return None
    return (arb >> 8) & 0xFF, (arb >> 16) & 0x3F


class StatusFrameCounter:
    def __init__(self, channel: str, host_id: int, sock=None):
        self.channel, self.host_id = channel, host_id
        self.sock = sock

    def open(self) -> None:
        if self.sock is None:
            s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            s.bind((self.channel,))
            s.setblocking(False)
            self.sock = s

    def drain(self) -> Dict[int, Tuple[int, int]]:
        """{motor ID: (status frames since the last drain, fault bits of the last one)}."""
        counts: Dict[int, Tuple[int, int]] = {}
        while True:
            try:
                raw = self.sock.recv(_FRAME.size)
            except BlockingIOError:
                return counts
            can_id, _dlc, _data = _FRAME.unpack(raw)
            st = status_frame(can_id, self.host_id)
            if st is not None:
                motor, fault = st
                counts[motor] = (counts.get(motor, (0, 0))[0] + 1, fault)

    def close(self) -> None:
        if self.sock is not None:
            self.sock.close()
            self.sock = None
