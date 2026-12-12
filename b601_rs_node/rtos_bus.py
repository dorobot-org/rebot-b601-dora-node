"""OK3588-C FreeRTOS CPU3 AMP CAN Bus driver for ReBot B601-RS (Protocol v2, Safety-Hardened).

Implements the exact 9-method Bus contract of rebot-b601-dora-node/b601_rs_node/bus.py:
  open(), set_mode_mit(), enable_all(), disable_all(), request(joint), request_all(),
  poll(), state(joint) -> Optional[(pos, vel, t_mos, fresh)],
  send_mit(joint, pos, vel, kp, kd, tau), close(disable=True) -> bool

Safety guarantees (enforced in BOTH Linux driver and FreeRTOS CPU3 firmware):
  1. Defaults to READ_ONLY mode (allow_motion=False -> safety_flags=0x0000): only CommType 4
     disable-poll and DISABLE are accepted; firmware hard-rejects SET_MIT / ENABLE / MIT.
  2. Explicit allow_motion=True sends B601_SAFETY_ALLOW_MOTION (0xA55A) plus per-motor hard
     position bounds [pos_min, pos_max], max_kp, max_torque, max_step_rad, and soft_start_ms.
  3. In loopback modes, firmware & rk3588_can.c hardware driver physically block any frame
     outside the non-RobStride diagnostic band (comm=0x1F, node=0xF0..0xF7).
"""

from __future__ import annotations

import mmap
import os
import struct
import time
import zlib
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

State = Tuple[float, float, float, bool]  # (pos, vel, t_mos, fresh)
GRIPPER = "gripper"

# Must match common/b601_amp_proto.h v2 LP64 ABI byte-for-byte
AMP_B601_SHM_OFFSET = 0x00010000
B601_SHM_MAGIC = 0xB601C402
B601_PROTO_VERSION = 2
B601_MAX_MOTORS = 7
RK3588_CAN_NBTP_1M_198M = 0x01020717

B601_CAN_MODE_NORMAL = 0
B601_CAN_MODE_LOOPBACK = 1
B601_CAN_MODE_SIM_LOOPBACK = 2

B601_SAFETY_READ_ONLY = 0x0000
B601_SAFETY_ALLOW_MOTION = 0xA55A

B601_LOOPBACK_COMM_SAFE = 0x1F
B601_LOOPBACK_NODE_BASE = 0xF0

B601_MODEL_RS00 = 0
B601_MODEL_RS06 = 1

B601_MODE_IDLE = 0
B601_MODE_POLL_OFF = 1
B601_MODE_SET_MIT = 2
B601_MODE_ENABLE = 3
B601_MODE_MIT = 4
B601_MODE_HOLD_DAMP = 5
B601_MODE_DISABLE = 6
B601_MODE_LOOPBACK_PING = 7

B601_RTOS_UNCONFIGURED = 0
B601_RTOS_DISABLED = 1
B601_RTOS_ENABLED_MIT = 2
B601_RTOS_HOLD_DAMP = 3
B601_RTOS_WD_DAMPING = 4
B601_RTOS_CAN_BUS_OFF = 5
B601_RTOS_SAFETY_DAMP = 6

RTOS_STATE_NAMES = {
    0: "UNCONFIGURED",
    1: "DISABLED",
    2: "ENABLED_MIT",
    3: "HOLD_DAMP",
    4: "WD_DAMPING",
    5: "CAN_BUS_OFF",
    6: "SAFETY_DAMP",
}

B601_SAFE_OK = 0
B601_SAFE_READ_ONLY_MODE = 1
B601_SAFE_LOOPBACK_FORBIDS_MOTION = 2
B601_SAFE_MOTORS_NOT_POLLED = 3
B601_SAFE_MOTOR_FAULT_BIT = 4
B601_SAFE_NAN_OR_INF = 5
B601_SAFE_POS_STEP_EXCEEDED = 6
B601_SAFE_INVALID_LIMITS = 7
B601_SAFE_HW_LOOPBACK_ID_GUARD = 8
B601_SAFE_PING_ONLY_IN_LOOPBACK = 9

SAFETY_REASON_NAMES = {
    0: "OK",
    1: "READ_ONLY_MODE",
    2: "LOOPBACK_FORBIDS_MOTION",
    3: "MOTORS_NOT_POLLED",
    4: "MOTOR_FAULT_BIT",
    5: "NAN_OR_INF",
    6: "POS_STEP_EXCEEDED",
    7: "INVALID_LIMITS",
    8: "HW_LOOPBACK_ID_GUARD",
    9: "PING_ONLY_IN_LOOPBACK",
}

# Exact struct formats verified via gcc sizeof/offsetof on LP64:
#   b601_shm_block header: 32 bytes (8 x uint32)
#   cfg_buf[2]   @ off 32,  stride 224 (crc16 @ 220)
#   cmd_buf[2]   @ off 480, stride 168 (crc16 @ 160, 4B tail pad)
#   state_buf[2] @ off 816, stride 360 (crc16 @ 352, 4B tail pad)
MOTOR_CFG_FMT = "<BBBBffffff"    # 28 bytes
CFG_HEAD_FMT = "<IIBBHHHHHI"     # 24 bytes
CFG_STRIDE = 224
CFG_CRC_OFF = 220

MOTOR_CMD_FMT = "<5f"            # 20 bytes
CMD_HEAD_FMT = "<IIQBBBB"        # 20 bytes
CMD_STRIDE = 168
CMD_CRC_OFF = 160

CAN_TRACE_FMT = "<IBBBB8s"       # 16 bytes
MOTOR_STATE_FMT = "<ffffQIBBBB"  # 32 bytes
STATE_HEAD_FMT = "<18IQ"         # 80 bytes (18*4 + 8 = 80)
STATE_STRIDE = 360
STATE_CRC_OFF = 352

OFF_CFG_BUF = 32
OFF_CMD_BUF = 480
OFF_STATE_BUF = 816
SHM_MAP_SIZE = 0x00020000        # 128 KB


def crc16_ieee(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFF


@dataclass
class CanTrace:
    can_id: int
    dlc: int
    is_eff: int
    data: bytes


@dataclass
class MotorTelemetry:
    pos: float
    vel: float
    tau: float
    t_mos_c: float
    last_rx_cntvct: int
    rx_count: int
    mode_state: int
    fault_bits: int
    valid: bool


@dataclass
class RtosSnapshot:
    state_seq: int
    ack_cfg_seq: int
    ack_cmd_seq: int
    rtos_state: int
    can_mode_reg: int
    can_nbtp_reg: int
    can_tx_count: int
    can_rx_count: int
    can_rx_overflow: int
    can_err_count: int
    bad_cmd_crc_count: int
    watchdog_trips: int
    last_cycle_us: int
    last_wd_trip_us: int
    safety_reject_count: int
    tx_blocked_safety: int
    last_safety_reason: int
    rtos_cntvct: int
    last_tx: CanTrace
    last_rx: CanTrace
    last_damp_tx: CanTrace
    motors: List[MotorTelemetry]


class RtosBus:
    """Safety-hardened drop-in Bus implementation talking to OK3588-C FreeRTOS CPU3."""

    def __init__(
        self,
        hw,
        gripper: bool = False,
        shm_path: str = "/dev/rk3588_amp_shm",
        can_mode: int = B601_CAN_MODE_NORMAL,
        watchdog_ms: int = 100,
        tx_rate_hz: Optional[int] = None,
        can_nbtp: int = RK3588_CAN_NBTP_1M_198M,
        allow_motion: bool = False,
        soft_start_ms: int = 500,
        default_max_step_rad: float = 0.35,
        joint_limits: Optional[List[Tuple[float, float]]] = None,
    ):
        if gripper and getattr(hw, "gripper", None) is None:
            raise ValueError("gripper requested, but hw config has no gripper section")
        self.hw = hw
        self.has_gripper = gripper
        self.shm_path = shm_path
        self.can_mode = int(can_mode)
        self.watchdog_ms = int(watchdog_ms)
        self.tx_rate_hz = int(tx_rate_hz if tx_rate_hz is not None else getattr(hw, "control_hz", 50))
        self.can_nbtp = int(can_nbtp)
        self.allow_motion = bool(allow_motion)
        self.soft_start_ms = int(soft_start_ms)
        self.default_max_step_rad = float(default_max_step_rad)
        self.joint_limits = joint_limits

        self._fd: Optional[int] = None
        self._mm: Optional[mmap.mmap] = None
        self.enabled = False

        self._joint_order: List[str] = [m.joint for m in hw.motors]
        if gripper:
            self._joint_order.append(GRIPPER)
        self._joint_to_idx: Dict[str, int] = {j: i for i, j in enumerate(self._joint_order)}

        self._cfg_seq = 0
        self._cmd_seq = 0
        self._prev_rx_counts: Dict[str, int] = {j: 0 for j in self._joint_order}
        self._fresh: Dict[str, bool] = {j: False for j in self._joint_order}
        self._snapshot: Optional[RtosSnapshot] = None
        self._staged: Dict[str, Tuple[float, float, float, float, float]] = {}

    def open(self) -> None:
        self._fd = os.open(self.shm_path, os.O_RDWR | os.O_SYNC)
        self._mm = mmap.mmap(
            self._fd, SHM_MAP_SIZE, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=0
        )
        magic, version = struct.unpack_from("<II", self._mm, AMP_B601_SHM_OFFSET)
        if magic != B601_SHM_MAGIC or version != B601_PROTO_VERSION:
            raise RuntimeError(
                f"FreeRTOS B601 SHM mismatch: magic=0x{magic:08x} (expect 0x{B601_SHM_MAGIC:08x}), "
                f"version={version} (expect {B601_PROTO_VERSION}). "
                "Ensure safety-hardened v2 freertos_amp_b601.bin is loaded and started on CPU3."
            )

        prev = self.read_snapshot()
        if prev is not None:
            self._cfg_seq = prev.ack_cfg_seq
            self._cmd_seq = prev.ack_cmd_seq

        self._send_config()
        self.poll()

    def _send_config(self) -> None:
        assert self._mm is not None
        self._cfg_seq += 1
        safety_flags = B601_SAFETY_ALLOW_MOTION if self.allow_motion else B601_SAFETY_READ_ONLY
        body = bytearray()
        body += struct.pack(
            CFG_HEAD_FMT,
            B601_SHM_MAGIC,
            self._cfg_seq,
            len(self._joint_order),
            self.can_mode,
            self.watchdog_ms,
            self.tx_rate_hz,
            safety_flags,
            self.soft_start_ms,
            0,
            self.can_nbtp,
        )
        damp_scale = float(getattr(self.hw, "damp_kd_scale", 1.0))
        for idx in range(B601_MAX_MOTORS):
            if idx < len(self.hw.motors):
                m = self.hw.motors[idx]
                model_t = B601_MODEL_RS06 if str(m.model).lower() == "rs-06" else B601_MODEL_RS00
                max_tau = float(getattr(m, "max_torque", 36.0 if model_t == B601_MODEL_RS06 else 14.0))
                max_kp = float(getattr(m, "max_kp", max(float(m.kp), 50.0)))
                if self.joint_limits is not None and idx < len(self.joint_limits):
                    pos_min, pos_max = float(self.joint_limits[idx][0]), float(self.joint_limits[idx][1])
                else:
                    pos_min = float(getattr(m, "pos_min", -3.1416))
                    pos_max = float(getattr(m, "pos_max", 3.1416))
                max_step = float(getattr(m, "max_step_rad", getattr(self.hw, "max_tracking_error", self.default_max_step_rad)))
                body += struct.pack(
                    MOTOR_CFG_FMT,
                    int(m.can_id),
                    int(m.feedback_id),
                    model_t,
                    0,
                    float(m.kd) * damp_scale,
                    max_tau,
                    max_kp,
                    pos_min,
                    pos_max,
                    max_step,
                )
            elif self.has_gripper and idx == len(self.hw.motors):
                g = self.hw.gripper
                body += struct.pack(
                    MOTOR_CFG_FMT,
                    int(g.can_id),
                    int(g.feedback_id),
                    B601_MODEL_RS00,
                    1,
                    float(g.kd),
                    float(getattr(g, "max_torque", 14.0)),
                    float(getattr(g, "max_kp", 5.0)),
                    float(getattr(g, "pos_min", -0.5)),
                    float(getattr(g, "pos_max", 6.5)),
                    float(getattr(g, "max_step_rad", 4.0)),
                )
            else:
                body += struct.pack(MOTOR_CFG_FMT, 0, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

        assert len(body) == CFG_CRC_OFF, f"cfg body len {len(body)} != {CFG_CRC_OFF}"
        crc = crc16_ieee(bytes(body))
        pkt = bytes(body) + struct.pack("<HH", crc, 0)
        assert len(pkt) == CFG_STRIDE

        cur_idx = struct.unpack_from("<I", self._mm, AMP_B601_SHM_OFFSET + 8)[0] & 1
        nxt_idx = cur_idx ^ 1
        slot_off = AMP_B601_SHM_OFFSET + OFF_CFG_BUF + nxt_idx * CFG_STRIDE
        self._mm[slot_off : slot_off + CFG_STRIDE] = pkt
        struct.pack_into("<I", self._mm, AMP_B601_SHM_OFFSET + 8, nxt_idx)

        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            snap = self.read_snapshot()
            if snap is not None and snap.ack_cfg_seq == self._cfg_seq:
                return
            time.sleep(0.002)
        raise TimeoutError(f"RTOS CPU3 did not acknowledge B601 config seq={self._cfg_seq}")

    def _send_cmd(
        self,
        mode: int,
        motor_mask: int,
        commands: Optional[Dict[str, Tuple[float, float, float, float, float]]] = None,
        wait_ack_s: float = 0.2,
        corrupt_crc: bool = False,
    ) -> Optional[RtosSnapshot]:
        assert self._mm is not None
        self._cmd_seq += 1
        now_ns = time.monotonic_ns()
        body = bytearray()
        body += struct.pack(CMD_HEAD_FMT, self._cmd_seq, int(mode), now_ns, motor_mask & 0xFF, 0, 0, 0)

        cmds = commands or {}
        for idx in range(B601_MAX_MOTORS):
            if idx < len(self._joint_order) and self._joint_order[idx] in cmds:
                pos, vel, kp, kd, tau = cmds[self._joint_order[idx]]
                body += struct.pack(MOTOR_CMD_FMT, float(pos), float(vel), float(kp), float(kd), float(tau))
            else:
                body += struct.pack(MOTOR_CMD_FMT, 0.0, 0.0, 0.0, 0.0, 0.0)

        assert len(body) == CMD_CRC_OFF, f"cmd body len {len(body)} != {CMD_CRC_OFF}"
        crc = crc16_ieee(bytes(body))
        if corrupt_crc:
            crc ^= 0xFFFF
        pkt = bytes(body) + struct.pack("<HHI", crc, 0, 0)
        assert len(pkt) == CMD_STRIDE

        cur_idx = struct.unpack_from("<I", self._mm, AMP_B601_SHM_OFFSET + 12)[0] & 1
        nxt_idx = cur_idx ^ 1
        slot_off = AMP_B601_SHM_OFFSET + OFF_CMD_BUF + nxt_idx * CMD_STRIDE
        self._mm[slot_off : slot_off + CMD_STRIDE] = pkt
        struct.pack_into("<I", self._mm, AMP_B601_SHM_OFFSET + 12, nxt_idx)

        if wait_ack_s <= 0.0:
            return None
        deadline = time.monotonic() + wait_ack_s
        while time.monotonic() < deadline:
            snap = self.read_snapshot()
            if snap is not None and snap.ack_cmd_seq >= self._cmd_seq:
                return snap
            time.sleep(0.001)
        return self.read_snapshot()

    def read_snapshot(self) -> Optional[RtosSnapshot]:
        assert self._mm is not None
        for _ in range(3):
            idx = struct.unpack_from("<I", self._mm, AMP_B601_SHM_OFFSET + 16)[0] & 1
            off = AMP_B601_SHM_OFFSET + OFF_STATE_BUF + idx * STATE_STRIDE
            raw = bytes(self._mm[off : off + STATE_STRIDE])
            rx_crc = struct.unpack_from("<H", raw, STATE_CRC_OFF)[0]
            if crc16_ieee(raw[:STATE_CRC_OFF]) != rx_crc:
                continue
            hdr = struct.unpack_from(STATE_HEAD_FMT, raw, 0)
            traces = []
            for t in range(3):
                cid, dlc, is_eff, _, _, dat = struct.unpack_from(CAN_TRACE_FMT, raw, 80 + t * 16)
                traces.append(CanTrace(cid, dlc, is_eff, dat))
            motors = []
            for i in range(B601_MAX_MOTORS):
                pos, vel, tau, t_mos, rx_cv, rx_cnt, m_st, flt, valid, _ = struct.unpack_from(
                    MOTOR_STATE_FMT, raw, 128 + i * 32
                )
                motors.append(
                    MotorTelemetry(pos, vel, tau, t_mos, rx_cv, rx_cnt, m_st, flt, bool(valid))
                )
            return RtosSnapshot(
                state_seq=hdr[0],
                ack_cfg_seq=hdr[1],
                ack_cmd_seq=hdr[2],
                rtos_state=hdr[3],
                can_mode_reg=hdr[4],
                can_nbtp_reg=hdr[5],
                can_tx_count=hdr[6],
                can_rx_count=hdr[7],
                can_rx_overflow=hdr[8],
                can_err_count=hdr[9],
                bad_cmd_crc_count=hdr[10],
                watchdog_trips=hdr[11],
                last_cycle_us=hdr[12],
                last_wd_trip_us=hdr[13],
                safety_reject_count=hdr[14],
                tx_blocked_safety=hdr[15],
                last_safety_reason=hdr[16],
                rtos_cntvct=hdr[18],
                last_tx=traces[0],
                last_rx=traces[1],
                last_damp_tx=traces[2],
                motors=motors,
            )
        return None

    def loopback_ping(self, motor_mask: Optional[int] = None, wait_ack_s: float = 0.2) -> Optional[RtosSnapshot]:
        """Send harmless non-RobStride diagnostic ping frames (0x1FFFFFF0..0x1FFFFFF6) in LOOPBACK mode."""
        if self.can_mode != B601_CAN_MODE_LOOPBACK:
            raise RuntimeError("loopback_ping() is only allowed in B601_CAN_MODE_LOOPBACK")
        mask = ((1 << len(self._joint_order)) - 1) if motor_mask is None else int(motor_mask)
        return self._send_cmd(B601_MODE_LOOPBACK_PING, mask, wait_ack_s=wait_ack_s)

    # ---------- Standard 9-method b601_rs_node Bus contract ----------

    def set_mode_mit(self) -> None:
        if not self.allow_motion:
            raise PermissionError("RtosBus is in READ_ONLY mode (allow_motion=False)")
        prev = self.read_snapshot()
        prev_rej = prev.safety_reject_count if prev is not None else 0
        mask = (1 << len(self._joint_order)) - 1
        snap = self._send_cmd(B601_MODE_SET_MIT, mask, wait_ack_s=0.5)
        if snap is not None and snap.safety_reject_count > prev_rej:
            raise RuntimeError(
                f"RTOS rejected set_mode_mit: {SAFETY_REASON_NAMES.get(snap.last_safety_reason, snap.last_safety_reason)}"
            )
        self.enabled = False

    def enable_all(self) -> None:
        if not self.allow_motion:
            raise PermissionError("RtosBus is in READ_ONLY mode (allow_motion=False)")
        snap0 = self.read_snapshot()
        if snap0 is not None:
            for j, idx in self._joint_to_idx.items():
                self._prev_rx_counts[j] = snap0.motors[idx].rx_count
        mask = (1 << len(self._joint_order)) - 1
        snap = self._send_cmd(B601_MODE_ENABLE, mask, wait_ack_s=0.5)
        if snap is None or snap.rtos_state != B601_RTOS_ENABLED_MIT:
            reason = SAFETY_REASON_NAMES.get(snap.last_safety_reason, str(snap.last_safety_reason)) if snap else "NO_SNAP"
            raise RuntimeError(f"RTOS refused enable_all(): state={snap.rtos_state if snap else None}, reason={reason}")
        self.enabled = True

    def disable_all(self) -> None:
        if self._mm is not None:
            mask = (1 << len(self._joint_order)) - 1
            self._send_cmd(B601_MODE_DISABLE, mask, wait_ack_s=0.5)
        self.enabled = False

    def request(self, joint: str) -> bool:
        if self.enabled:
            return False
        idx = self._joint_to_idx[joint]
        self._send_cmd(B601_MODE_POLL_OFF, 1 << idx, wait_ack_s=0.2)
        return True

    def request_all(self) -> None:
        if self.enabled:
            return
        mask = (1 << len(self._joint_order)) - 1
        self._send_cmd(B601_MODE_POLL_OFF, mask, wait_ack_s=0.3)

    def poll(self) -> None:
        if self._staged:
            self.flush_mit()
        snap = self.read_snapshot()
        if snap is None:
            return
        self._snapshot = snap
        for j, idx in self._joint_to_idx.items():
            cur = snap.motors[idx].rx_count
            self._fresh[j] = cur > self._prev_rx_counts[j]
            self._prev_rx_counts[j] = cur

    def state(self, joint: str) -> Optional[State]:
        if self._snapshot is None:
            return None
        idx = self._joint_to_idx[joint]
        ms = self._snapshot.motors[idx]
        if not ms.valid:
            return None
        return ms.pos, ms.vel, ms.t_mos_c, self._fresh.get(joint, False)

    def send_mit(self, joint: str, pos: float, vel: float, kp: float, kd: float, tau: float) -> None:
        if not self.allow_motion:
            raise PermissionError("RtosBus is in READ_ONLY mode (allow_motion=False)")
        if joint in self._staged:
            self.flush_mit()
        self._staged[joint] = (pos, vel, kp, kd, tau)
        if len(self._staged) >= len(self._joint_order):
            self.flush_mit()

    def flush_mit(self, wait_ack_s: float = 0.05) -> Optional[RtosSnapshot]:
        if not self._staged:
            return None
        mask = 0
        for j in self._staged:
            mask |= 1 << self._joint_to_idx[j]
        snap = self._send_cmd(B601_MODE_MIT, mask, commands=self._staged, wait_ack_s=wait_ack_s)
        self._staged = {}
        return snap

    def close(self, disable: bool = True) -> bool:
        sent = True
        try:
            if self._mm is not None:
                if self._staged:
                    self.flush_mit()
                mask = (1 << len(self._joint_order)) - 1
                if disable:
                    self._send_cmd(B601_MODE_DISABLE, mask, wait_ack_s=0.5)
                else:
                    self._send_cmd(B601_MODE_HOLD_DAMP, mask, wait_ack_s=0.5)
        except Exception:
            sent = False
        finally:
            self.enabled = False
            if self._mm is not None:
                self._mm.close()
                self._mm = None
            if self._fd is not None:
                os.close(self._fd)
                self._fd = None
        return sent
