# rebot-b601-rs-dora-node

The reBot **B601-RS** arm (six RobStride motors on CAN) as a [dora-moveit](https://github.com/dora-rs/dora-moveit)
robot package: its arm description, a dora node that drives the real arm, a MuJoCo model built from the vendor
URDF, and dataflows that run dora-moveit's own nodes against each of them. dora-moveit itself is not changed.

| | |
|---|---|
| Package manifest | [`dora_moveit_package.yaml`](dora_moveit_package.yaml): needs `arm_description >=1.0,<2`, `port_types >=1.0,<2` |
| Arm description | [`arms/b601_rs.arm.yaml`](arms/b601_rs.arm.yaml), generated from the vendor URDF |
| Hardware config | [`config/b601_rs.hw.yaml`](config/b601_rs.hw.yaml): CAN channel, motor IDs and models, MIT gains, joint directions |
| Node | [`b601_rs_node/`](b601_rs_node/), started by [`nodes/b601_rs.py`](nodes/b601_rs.py) |
| Dataflows | [`dataflows/`](dataflows/): `b601_rs_sim.yml` (MuJoCo), `b601_rs_fake.yml` (the node on an ideal fake arm), `b601_rs_real.yml` (the real arm) |

**Status: runs on the real arm (2026-12-02).** dora-moveit's own nodes drive the B601-RS through this package,
with dora-moveit unchanged. Bring-up P1-P4 below all ran:

| Step | Result |
|---|---|
| P1 read, motors off | all six answer; motor -> joint mapping = the vendor's (directions +1, offsets 0), checked by picture |
| P2 hold | at rest: error 0.0088 rad; lifted (shoulder 0.72, elbow 0.61): 0.021 rad; damped estop sinks ~0.1 rad/s |
| P3 small moves (APP_SCALE 0.1) | 5/5 within 0.02 rad (worst 0.016) |
| P4 full moves (APP_SCALE 1.0) | all five executed, no fault or estop, 35 C max; arrival within **0.04 rad**, lag in the direction of travel (0.02 not met: base and wrist roll at kp 50 stop 0.03-0.04 short; static friction) |

Precision tuning (gains, friction compensation) is open; the P4 dataflow accepts 0.04 rad.

## Setup

Python 3.10+, a dora-moveit checkout whose `contracts/versions.yaml` has `arm_description` 1.0, and a checkout of
the vendor repository [reBotArm_control_py](https://github.com/vectorBH6/reBotArm_control_py) (the URDF and
meshes come from there; they are not copied into this repository).

```bash
python3.11 -m venv .venv && source .venv/bin/activate
pip install -e <dora-moveit>/dora_moveit -e <dora-moveit>/dora-mujoco -e . dora-rs-cli==1.1.0 pytest mujoco pillow
export REBOT_VENDOR=<reBotArm_control_py checkout>      # tests that need the URDF are skipped without it
python tools/build_sim.py $REBOT_VENDOR/urdf/00-arm-rs_asm-v3/urdf/00-arm-rs_asm-v3.urdf   # -> build/b601_rs.xml
pytest
```

The dora CLI must be the same version as the `dora-rs` Python package (1.1.0): an older `dora` earlier on `PATH`
fails with "Could not initiate node from environment variable".

`tools/urdf_to_description.py` regenerates the arm description (`tests/test_description.py` fails when the
committed one is out of date). Joint limits are the URDF's intersected with the vendor's software limits; the
core's forward kinematics is checked against MuJoCo's on the URDF.

## Running

```bash
cd dataflows
MUJOCO_HEADLESS=1 dora run b601_rs_sim.yml --stop-after 60s    # MuJoCo; drop MUJOCO_HEADLESS for the viewer
dora run b601_rs_fake.yml --stop-after 60s                     # the real node's code, on a fake arm
```

Both run `apps/joint_moves.py`: home, three joint targets, home, through dora-moveit's `MoveGroup`, printing
the measured error of each. A target counts as reached only when every joint is measured within 0.02 rad of
it (dora-moveit's executor reports a trajectory complete when its interpolation ends, moved or not). Expected:
`done: 5/5 reached`, worst error under 0.01 rad.

## The node

`b601_rs_node` talks to the motors through [motorbridge](https://github.com/tianrking/motorbridge) (socketcan),
in MIT mode, with the gains and motor IDs of Seeed's LeRobot plugin for this arm.

- **Read only unless told.** The motors are powered only with `B601_ENABLE=1`. Without it the node reads and
  publishes joint positions and ignores commands.
- **Reading with the motors off.** RobStride has no "send me your status" command; a motor answers a disable
  frame with its status. So with the motors off the node reads by sending disable (an off motor stays off).
  With the motors on, every MIT command is answered. Whether a motor answered this tick is counted from a raw
  CAN socket of the node's own (status frames per motor ID): motorbridge keeps only the last frame, and a
  motor holding still repeats its frame exactly (50-90 % of answers in P1), so "the value changed" is no test.
- **Starts where the arm is.** It reads every joint before enabling (any joint missing: it does not enable),
  then holds that position. The first command after start must be within 0.05 rad of where the arm is,
  otherwise it is refused and the arm keeps holding.
- **Limits.** A command within `limit_tolerance` (0.03 rad) outside a joint limit is clipped to the limit:
  joints 2 and 3 rest on hard stops at about -0.022, just below the URDF's lower limit 0, and trajectories
  start where the arm is. Further outside, of the wrong length or not finite: refused (and a fault latches). The command it sends moves toward the target no faster than the description's joint velocity.
- **Gravity feedforward.** Each hold command carries the gravity torque at the measured position, from
  [`arms/b601_rs.dynamics.xml`](arms/b601_rs.dynamics.xml) (the vendor URDF's inertials, no meshes:
  `tools/build_dynamics.py`), clipped per motor to `max_gravity_torque` (10 Nm RS06, 3 Nm RS00). Without it the
  arm sagged in P3 (elbow 0.04-0.054 rad, matching the model's 6.8 Nm at kp 150). `B601_GRAVITY=0` turns it off.
- **Estop** (the `estop` input, missing or stale feedback, a motor above `max_temperature_c` (70 C), or a tracking error over `max_tracking_error` for
  `tracking_breach_ticks` ticks): latched; the motors get damping only (kp 0, no gravity feedforward). **The arm then sinks slowly under
  gravity**: it is not a brake. `release` clears it and holds where the arm is.
- **On exit** it disables the motors. It never zeroes, homes or moves the arm on its own.

Inputs `tick`, `joint_commands`, `estop`, `release`; outputs `joint_positions`, `joint_velocities` (the six arm
joints, float32, description order) and `arm_status` (JSON: enabled, estop, fault, max_temp_c).

## Bring-up on the real arm

Each step is run by hand, with a person at the arm and a hand on the 48 V switch. Start every powered step from
the arm's rest pose (all joints at zero).

The CAN adapter (gs_usb / candleLight) at 1 Mbit/s, the RobStride default:

```bash
sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
```

| Step | Powers motors | Command | Pass when |
|---|---|---|---|
| P1 read | no | `python tools/read_state.py --seconds 60`, then `python tools/pose_check.py` | All six answer; the angles at rest are near 0. Then pose the arm by hand (every joint away from zero; hold it, joints 2 and 3 fall back unpowered) and run `pose_check.py`: the model rendered at the angles read (`build/p1/pose_check.png`) must look like the arm. A joint bent the other way: flip its `direction`. |
| P2 hold | yes | `python tools/hold.py --hold 5 --damp 2` | No motion when enabling; hold error under 0.02 rad; no estop while holding; the damped sink is slow. |
| P3 small moves | yes | `dataflows/b601_rs_real.yml` with `APP_SCALE: "0.1"` | `5/5 reached`, no estop. |
| P4 full moves | yes | `dataflows/b601_rs_real_full.yml` (`APP_SCALE: "1.0"`) | `5/5 reached`, no estop. |


## Known limits

- **Plan in free space only.** dora-moveit's OMPL planner checks collisions with a built-in kinematic model
  that is not this arm's, so the dataflows use `PLANNER_TYPE=simple` (straight lines in joint space, no
  collision checks).
- **The trajectory executor sends the description's `safe` pose on its first tick**, wherever the arm is. This
  description has no `safe` pose, so it is `home`, the rest pose (zeros): start from the rest pose. From anywhere
  else the node refuses that first command (0.05 rad rule) and holds.
- The MuJoCo model has no self-collision (the convex hulls of neighbouring links overlap); the arm collides with
  the floor only.
- The gripper (motor ID 7) is not driven.
- The velocity a RobStride motor reports does not match the derivative of its position in scale or sign (noted
  in the vendor's code). `joint_velocities` passes it through as is; nothing in the node's safety logic uses it.

## Why not Seeed's LeRobot plugin

It runs this arm, but for this use: `disconnect()` moves the arm to zero, `connect()` enables the motors, joint
directions are applied to commands but not to the positions it reads, and a motor that does not answer reads
as 0. The node uses motorbridge directly with the plugin's IDs, models and gains.
