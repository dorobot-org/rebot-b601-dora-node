# OK3588-C Mixed Linux (Dora 1.1) + FreeRTOS AMP CAN Bus (`B601_BUS=rtos`)

`b601_rs_node` supports an optional **`B601_BUS=rtos`** backend (`b601_rs_node/rtos_bus.py`) for heterogeneous Linux + FreeRTOS AMP boards such as the **Forlinx OK3588-C** (RK3588), where onboard `CAN1 (0xFEA60000)` is handed off exclusively to an isolated Cortex-A55 FreeRTOS core (`CPU3`, `MPIDR 0x300`) — eliminating the USB-CAN converter and adding a hard real-time 100 ms damping watchdog.

## Architecture Split

- **Linux (`dora-rs 1.1` + `b601_rs_node`):** Keeps `arm_controller_contract 1.2`, `SetpointAdapterCore`, `GripperCore`, joint limits, velocity/acceleration ramps, MuJoCo gravity torque feedforward (`gravity.py`), and Dora Arrow ports (`joint_setpoint`, `arm_joint_state`, `arm_status`) untouched.
- **FreeRTOS CPU3 (`B601CanTask` v2):** Exclusively drives onboard `CAN1 (0xFEA60000)` at 1 Mbps (`CAN_NBTP = 0x01020717` on 198 MHz `baudclk`), handles RobStride 29-bit EFF encode/decode, enforces hardware-level safety interlocks, and runs an autonomous 100 ms watchdog (`WD_DAMPING`) + mid-air `HOLD_DAMP` on `close(disable=False)`.
- **IPC:** Zero-copy double-buffered non-cacheable shared memory (`/dev/rk3588_amp_shm`, offset `0x10000`, IEEE CRC-16).

## Environment Variables

| Variable | Default | Description |
| --- | --- | --- |
| `B601_BUS` | `motorbridge` | Set to `"rtos"` to use `RtosBus` |
| `B601_ENABLE` | `0` | `"0"` locks FreeRTOS firmware in `B601_SAFETY_READ_ONLY` (only `CommType 4` disable-poll); `"1"` arms motion with joint limits, 500 ms `kp` soft-start, step-jump (`max_tracking_error`) & `NaN` → `SAFETY_DAMP`, and 100 ms watchdog |
| `B601_RTOS_SHM` | `/dev/rk3588_amp_shm` | Shared-memory character device exposed by `rk3588_amp_loader.ko` |
| `B601_RTOS_WATCHDOG_MS` | `100` | Autonomous damping watchdog timeout in milliseconds (`20..500`) |

## Verified Real-Hardware Results (Forlinx OK3588-C + ReBot B601-RS, 2026-12-12)

| Verification Stage | Measured Result |
| --- | --- |
| **Stage 1–2 (Safe Silicon Loopback & Interlocks)** | `1,400/1,400` non-RobStride ping frames (`0x1F....F0..F7` wire guard), `OV=0`, `ERR=0`; verified `READ_ONLY`, pre-poll `ENABLE`, soft-start, `NaN` & `pos-step` `SAFETY_DAMP`, `101.1 ms` `WD_DAMPING`, `HOLD_DAMP` |
| **Stage 3A (30 s @ 50 Hz Real Arm, Read-Only)** | **`10,500 / 10,500` frames (`0.000%` loss)**, `1,500/1,500` on all 7 motors, `OV=0`, `ERR=0`, `faults=0`; FreeRTOS 7-motor CAN cycle **P50 `2.26 ms` / P95 `2.33 ms` / P99 `2.78 ms` / max `3.26 ms`** |
| **Stage 3B (Real Arm Pure-Damp `kp=0, tau=0` + Watchdog)** | `2.0 s @ 50 Hz` drift `0.132°`; simulated 350 ms Linux freeze → CPU3 tripped **`WD_DAMPING` in `102.3 ms`** and sent `98/98` autonomous damp frames (`OV=0, ERR=0`); `close(disable=False)` persisted `HOLD_DAMP` (`56` autonomous frames) then cleanly disabled |
| **Stage 4 (Live Dora 1.1 Read-Only)** | `b601_rs_node` (`B601_BUS=rtos, B601_ENABLE=0, B601_GRIPPER=1`) streamed Arrow `arm_joint_state` & `arm_status` to `apps/print_state.py` |
| **Stage 5 (Live Dora 1.1 7-Node Active Motion)** | Official `dora-moveit` `joint_moves` (`APP_SCALE=0.1`, `B601_GRAVITY=1`, `B601_GRIPPER=1`): **`5/5` moves reached** (worst error `0.0115 rad` / `0.66°`), `7,350` live closed-loop MIT CAN frames, `OV=0`, `ERR=0`, `faults=0`, graceful `[b601_rs] motors disabled` |
