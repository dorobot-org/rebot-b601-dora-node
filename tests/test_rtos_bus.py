"""Hardware-free unit tests for B601_BUS=rtos (OK3588-C FreeRTOS CPU3 AMP SHM bus)."""

from __future__ import annotations

import mmap
import os
import struct
import threading
import time
from pathlib import Path

import pytest

from b601_rs_node.hwconfig import load_hw_config
from b601_rs_node.node import REPO, build_controller
from b601_rs_node.rtos_bus import (
    AMP_B601_SHM_OFFSET,
    B601_MAX_MOTORS,
    B601_MODE_DISABLE,
    B601_MODE_ENABLE,
    B601_MODE_HOLD_DAMP,
    B601_MODE_MIT,
    B601_MODE_POLL_OFF,
    B601_MODE_SET_MIT,
    B601_PROTO_VERSION,
    B601_RTOS_DISABLED,
    B601_RTOS_ENABLED_MIT,
    B601_RTOS_HOLD_DAMP,
    B601_SAFE_OK,
    B601_SHM_MAGIC,
    CAN_TRACE_FMT,
    CFG_CRC_OFF,
    CFG_HEAD_FMT,
    CFG_STRIDE,
    CMD_CRC_OFF,
    CMD_HEAD_FMT,
    CMD_STRIDE,
    GRIPPER,
    MOTOR_CMD_FMT,
    MOTOR_STATE_FMT,
    OFF_CFG_BUF,
    OFF_CMD_BUF,
    OFF_STATE_BUF,
    RK3588_CAN_NBTP_1M_198M,
    SHM_MAP_SIZE,
    STATE_CRC_OFF,
    STATE_HEAD_FMT,
    STATE_STRIDE,
    RtosBus,
    crc16_ieee,
)


class FakeRtosCpu3:
    """In-process emulator of OK3588-C FreeRTOS CPU3 B601CanTask v2 over a file-backed SHM mmap."""

    def __init__(self, shm_path: Path):
        self.shm_path = shm_path
        with open(shm_path, "wb") as f:
            f.truncate(SHM_MAP_SIZE)
        self._fd = os.open(str(shm_path), os.O_RDWR)
        self._mm = mmap.mmap(self._fd, SHM_MAP_SIZE, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE)
        self._stop = threading.Event()
        self.seen_modes: list[int] = []
        self.seen_mit_masks: list[int] = []

        self._state_seq = 0
        self._ack_cfg = 0
        self._ack_cmd = 0
        self._rtos_state = B601_RTOS_DISABLED
        self._pos = [0.0] * B601_MAX_MOTORS
        self._pos[6] = 1.85
        self._rx = [0] * B601_MAX_MOTORS
        self._valid = [0] * B601_MAX_MOTORS

        struct.pack_into("<II", self._mm, AMP_B601_SHM_OFFSET, B601_SHM_MAGIC, B601_PROTO_VERSION)
        self._publish()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _publish(self) -> None:
        self._state_seq += 1
        body = bytearray()
        body += struct.pack(
            STATE_HEAD_FMT,
            self._state_seq,
            self._ack_cfg,
            self._ack_cmd,
            self._rtos_state,
            0x00008021,
            RK3588_CAN_NBTP_1M_198M,
            sum(self._rx),
            sum(self._rx),
            0,
            0,
            0,
            0,
            2260,
            0,
            0,
            0,
            B601_SAFE_OK,
            0,
            time.monotonic_ns() // 42,
        )
        for _ in range(3):
            body += struct.pack(CAN_TRACE_FMT, 0, 8, 1, 0, 0, b"\x00" * 8)
        for i in range(B601_MAX_MOTORS):
            body += struct.pack(
                MOTOR_STATE_FMT,
                self._pos[i],
                0.0,
                0.0,
                25.0,
                1000,
                self._rx[i],
                2 if self._rtos_state == B601_RTOS_ENABLED_MIT else 0,
                0,
                self._valid[i],
                0,
            )
        assert len(body) == STATE_CRC_OFF
        pkt = bytes(body) + struct.pack("<HHI", crc16_ieee(bytes(body)), 0, 0)
        assert len(pkt) == STATE_STRIDE
        cur = struct.unpack_from("<I", self._mm, AMP_B601_SHM_OFFSET + 16)[0] & 1
        nxt = cur ^ 1
        off = AMP_B601_SHM_OFFSET + OFF_STATE_BUF + nxt * STATE_STRIDE
        self._mm[off : off + STATE_STRIDE] = pkt
        struct.pack_into("<I", self._mm, AMP_B601_SHM_OFFSET + 16, nxt)

    def _loop(self) -> None:
        while not self._stop.is_set():
            cidx = struct.unpack_from("<I", self._mm, AMP_B601_SHM_OFFSET + 8)[0] & 1
            coff = AMP_B601_SHM_OFFSET + OFF_CFG_BUF + cidx * CFG_STRIDE
            craw = bytes(self._mm[coff : coff + CFG_STRIDE])
            magic, cfg_seq = struct.unpack_from("<II", craw, 0)
            if magic == B601_SHM_MAGIC and cfg_seq != self._ack_cfg and cfg_seq != 0:
                rx_crc = struct.unpack_from("<H", craw, CFG_CRC_OFF)[0]
                if crc16_ieee(craw[:CFG_CRC_OFF]) == rx_crc:
                    self._ack_cfg = cfg_seq
                    self._rtos_state = B601_RTOS_DISABLED
                    self._publish()

            midx = struct.unpack_from("<I", self._mm, AMP_B601_SHM_OFFSET + 12)[0] & 1
            moff = AMP_B601_SHM_OFFSET + OFF_CMD_BUF + midx * CMD_STRIDE
            mraw = bytes(self._mm[moff : moff + CMD_STRIDE])
            seq, mode, _, mask, _, _, _ = struct.unpack_from(CMD_HEAD_FMT, mraw, 0)
            if seq != self._ack_cmd and seq != 0:
                rx_crc = struct.unpack_from("<H", mraw, CMD_CRC_OFF)[0]
                if crc16_ieee(mraw[:CMD_CRC_OFF]) == rx_crc:
                    self._ack_cmd = seq
                    self.seen_modes.append(mode)
                    if mode == B601_MODE_POLL_OFF:
                        for i in range(B601_MAX_MOTORS):
                            if mask & (1 << i):
                                self._rx[i] += 1
                                self._valid[i] = 1
                    elif mode == B601_MODE_SET_MIT:
                        self._rtos_state = B601_RTOS_DISABLED
                    elif mode == B601_MODE_ENABLE:
                        self._rtos_state = B601_RTOS_ENABLED_MIT
                    elif mode == B601_MODE_MIT:
                        self.seen_mit_masks.append(mask)
                        for i in range(B601_MAX_MOTORS):
                            if mask & (1 << i):
                                pos, _, kp, _, _ = struct.unpack_from(MOTOR_CMD_FMT, mraw, 20 + i * 20)
                                if kp > 0:
                                    self._pos[i] = pos
                                self._rx[i] += 1
                                self._valid[i] = 1
                    elif mode == B601_MODE_HOLD_DAMP:
                        self._rtos_state = B601_RTOS_HOLD_DAMP
                    elif mode == B601_MODE_DISABLE:
                        self._rtos_state = B601_RTOS_DISABLED
                    self._publish()
            time.sleep(0.001)

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._mm.close()
        os.close(self._fd)


def test_rtos_bus_read_only_blocks_motion(tmp_path: Path):
    shm = tmp_path / "amp_shm"
    emu = FakeRtosCpu3(shm)
    hw = load_hw_config(REPO / "config" / "b601_rs.hw.yaml")
    bus = RtosBus(hw, gripper=True, shm_path=str(shm), allow_motion=False)
    try:
        bus.open()
        bus.request_all()
        bus.poll()
        st = bus.state("joint1")
        assert st is not None and st[3] is True
        with pytest.raises(PermissionError):
            bus.set_mode_mit()
        with pytest.raises(PermissionError):
            bus.enable_all()
        with pytest.raises(PermissionError):
            bus.send_mit("joint1", 0.0, 0.0, 10.0, 1.0, 0.0)
    finally:
        bus.close(disable=True)
        emu.stop()


def test_rtos_bus_full_lifecycle_and_auto_flush(tmp_path: Path):
    shm = tmp_path / "amp_shm"
    emu = FakeRtosCpu3(shm)
    hw = load_hw_config(REPO / "config" / "b601_rs.hw.yaml")
    bus = RtosBus(hw, gripper=True, shm_path=str(shm), allow_motion=True)
    try:
        bus.open()
        bus.request_all()
        bus.poll()
        bus.set_mode_mit()
        bus.enable_all()

        # Full 7-motor cycle flushes automatically on the 7th motor
        for m in hw.motors:
            bus.send_mit(m.joint, 0.12, 0.0, m.kp, m.kd, 0.0)
        bus.send_mit(GRIPPER, 2.0, 0.0, 1.4, 0.2, 0.0)
        bus.poll()
        assert bus.state("joint1")[0] == pytest.approx(0.12, abs=1e-4)
        assert bus.state(GRIPPER)[0] == pytest.approx(2.0, abs=1e-4)
        assert emu.seen_mit_masks[-1] == 0x7F

        # Partial 6-joint damp batch flushes automatically inside poll()
        for m in hw.motors:
            bus.send_mit(m.joint, 0.0, 0.0, 0.0, m.kd, 0.0)
        bus.poll()
        assert emu.seen_mit_masks[-1] == 0x3F

        # close(disable=False) transitions CPU3 into autonomous HOLD_DAMP
        assert bus.close(disable=False) is True
        assert B601_MODE_HOLD_DAMP in emu.seen_modes
        assert emu._rtos_state == B601_RTOS_HOLD_DAMP
    finally:
        emu.stop()


def test_build_controller_selects_rtos_bus():
    arm, enable = build_controller(
        {
            "B601_BUS": "rtos",
            "B601_ENABLE": "0",
            "B601_GRIPPER": "1",
            "B601_GRAVITY": "0",
            "B601_RTOS_SHM": "/tmp/nonexistent_rtos_shm",
            "B601_RTOS_WATCHDOG_MS": "80",
        }
    )
    assert enable is False
    assert isinstance(arm.bus, RtosBus)
    assert arm.bus.allow_motion is False
    assert arm.bus.shm_path == "/tmp/nonexistent_rtos_shm"
    assert arm.bus.watchdog_ms == 80
    assert arm.bus.joint_limits is not None and len(arm.bus.joint_limits) == 6

    arm_en, enable_en = build_controller({"B601_BUS": "rtos", "B601_ENABLE": "1", "B601_GRAVITY": "0"})
    assert enable_en is True
    assert isinstance(arm_en.bus, RtosBus)
    assert arm_en.bus.allow_motion is True
