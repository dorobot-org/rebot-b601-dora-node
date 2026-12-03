# rebot-b601-rs-dora-node

The reBot **B601-RS** arm (six RobStride motors on CAN) as a [dora-moveit](https://github.com/dora-rs/dora-moveit)
robot package: its arm description, a dora node that drives the real arm as an adapter of dora-moveit's arm
controller contract 1.0, a MuJoCo model built from the vendor URDF, and dataflows that run dora-moveit's own nodes
against each of them. dora-moveit itself is not changed.

| | |
|---|---|
| Package manifest | [`dora_moveit_package.yaml`](dora_moveit_package.yaml): needs `arm_description >=1.0,<2`, `port_types >=2.0,<3`, `arm_controller_contract >=1.0,<2` |
| Arm description | [`arms/b601_rs.arm.yaml`](arms/b601_rs.arm.yaml), generated from the vendor URDF |
| Hardware config | [`config/b601_rs.hw.yaml`](config/b601_rs.hw.yaml): CAN channel, motor IDs and models, MIT gains, joint directions, fault thresholds |
| Node | [`b601_rs_node/`](b601_rs_node/), started by [`nodes/b601_rs.py`](nodes/b601_rs.py): a setpoint-mode adapter behind dora-moveit's safety gate `arm_gate` |
| Dataflows | [`dataflows/`](dataflows/): `b601_rs_sim.yml` (MuJoCo), `b601_rs_fake.yml` (the node on an ideal fake arm), `b601_rs_read.yml` (the real arm, read only), `b601_rs_real.yml` and `b601_rs_real_full.yml` (the real arm, small and full moves) |

**Status (2026-12-03).**

- On the contract (this version, with dora-moveit 302acb1 and d484024): dora-moveit's L1 conformance checks pass on the fake
  arm started at `home`, on the fake arm started at the real arm's rest reading (joints 2 and 3 at -0.022, on
  their hard stops), and in simulation; the fake dataflow from that rest reading moves 5/5 and passes the stop /
  estop / release probe (see [L1 conformance](#l1-conformance)). On the real arm the contract node has not run
  yet: steps P5-P8 below.
- Before the contract (2026-12-02, the old `joint_commands` / `joint_positions` node): bring-up P1-P4 ran on the
  real arm; P4 executed full moves with arrival within 0.04 rad.

## Setup

Python 3.10+, a dora-moveit checkout at commit **d484024 or later** (arm controller contract 1.0; its executor
plans from the hard-stop rest pose (from 302acb1), its L1 judges an arm resting up to 0.05 rad past a limit, its
L1 runner stops the adapter gracefully on Ctrl-C, SIGTERM or SIGHUP, and `--confirm-each` waits for Enter before
every scenario: needed for the real-arm L1 steps), and a checkout of the vendor repository
[reBotArm_control_py](https://github.com/vectorBH6/reBotArm_control_py) (the URDF and meshes come from there; they
are not copied into this repository).

```bash
python3.11 -m venv .venv && source .venv/bin/activate
pip install -e <dora-moveit>/dora_moveit -e <dora-moveit>/dora-mujoco -e . dora-rs-cli==1.1.0 pytest mujoco pillow
export REBOT_VENDOR=<reBotArm_control_py checkout>      # tests that need the URDF are skipped without it
python tools/build_sim.py $REBOT_VENDOR/urdf/00-arm-rs_asm-v3/urdf/00-arm-rs_asm-v3.urdf   # -> build/b601_rs.xml
pytest
```

The dora CLI must be the same version as the `dora-rs` Python package (1.1.0): an older `dora` earlier on `PATH`
fails with "Could not initiate node from environment variable".

**Every command in this README** runs in a shell prepared like this (a new terminal, no ROS sourced; with ROS
sourced in your shell startup, the `unset` removes it):

```bash
cd <this repository> && source .venv/bin/activate && unset PYTHONPATH AMENT_PREFIX_PATH
env | grep -E '^(APP_|B601_|ARM_|EXEC_|ARRIVAL|SETPOINT|START_LIMIT|ROBOT_)'   # must print nothing
```

dora passes the shell's environment on to every node, so a variable left over from an earlier run (for example
`APP_PROBE=1` or `B601_GRAVITY=0`) would change what the next flow does. Set such a variable only on the command
line of the one run that needs it.

`tools/urdf_to_description.py` regenerates the arm description (`tests/test_description.py` fails when the
committed one is out of date). Joint limits are the URDF's intersected with the vendor's software limits; the
core's forward kinematics is checked against MuJoCo's on the URDF.

## Running

In the prepared shell (see Setup):

```bash
cd dataflows
MUJOCO_HEADLESS=1 dora run b601_rs_sim.yml --stop-after 90s    # MuJoCo; drop MUJOCO_HEADLESS for the viewer
dora run b601_rs_fake.yml --stop-after 90s                     # the real node's code, on a fake arm
APP_PROBE=1 dora run b601_rs_fake.yml --stop-after 90s         # the same, plus the stop / estop / release probe
```

Both run `apps/joint_moves.py`: home, three joint targets, home, through dora-moveit's `MoveGroup`, printing the
measured error of each. The executor reports a motion `succeeded` only after measured arrival within its
`ARRIVAL_TOLERANCE`; the app judges the arrival once more from `arm_joint_state`. Expected: `done: 5/5 reached`,
worst error under 0.01 rad. `APP_PROBE=1` then stops a motion mid-way, estops (a `go` must fail and the arm must
not move), releases and moves again, and prints one `[joint_moves] probe: PASS|FAIL ...` line.

Wiring of every flow: `trajectory_executor/setpoint_out -> arm_gate -> arm/joint_setpoint`, and the app's stop,
estop and release requests through the same gate; the arm's `arm_joint_state` and `arm_status` feed the gate, the
executor, the planning scene, the IK solver and the app. Nothing reaches the arm except through `arm_gate`.

## The node

`b601_rs_node` talks to the motors through [motorbridge](https://github.com/tianrking/motorbridge) (socketcan),
in MIT mode, with the gains and motor IDs of Seeed's LeRobot plugin for this arm. dora-moveit's
`SetpointAdapterCore` decides what the arm does (contract rules); `B601Adapter` (`adapter.py`) carries it out on
the hardware layer `ArmController` (`controller.py`).

Ports (dora-moveit `docs/ARM_CONTROLLER_CONTRACT.md`, setpoint mode):

| | Port | |
|---|---|---|
| in | `tick` | the control cycle: 20 ms in the dataflows (L1 ticks every 10 ms; the node still runs one cycle per 20 ms, `control_hz` 50) |
| in | `joint_setpoint`, `stop`, `estop`, `release` | contract messages from `arm_gate` |
| out | `arm_joint_state` | every control cycle: the measured positions by chain (`main`) and joint name; `velocity` is `null` (a RobStride motor's reported velocity is wrong in scale and sign) |
| out | `arm_status` | at once when it changes, otherwise every 0.1 s: `enabled`, `estop`, `stop`, `release`, `fault` |

What it does:

- **Read only unless told.** The motors are powered only with `B601_ENABLE=1`. Without it the node reads and
  reports (`enabled: false`) and sends nothing to the motors.
- **Starts where the arm is.** It reads every joint before enabling (any joint missing: it does not enable), then
  holds that position. It never zeroes, homes or moves the arm on its own; it moves only toward setpoints.
- **Follows setpoints within the description.** Each cycle the command moves toward the latest setpoint no faster
  than the description's joint velocity (1.0 rad/s joints 1-3, 1.5 rad/s joints 4-6) and with at most its
  acceleration (none in the description: full speed in 0.5 s), over the measured time since the last cycle. A
  setpoint with unknown names, a non-finite value or a value outside the description's limits is refused as a
  whole (`fault: setpoint_refused:<reason>`, not latched) and the arm holds. Every valid setpoint is followed, the first one after start or release too.
- **Setpoint expiry, `stop`, upstream lost.** When the latest setpoint is older than its `expires_in`, on `stop`,
  and when the source of `joint_setpoint` or `estop` ends: hold the measured position (`stop` is answered
  `issued`, then `confirmed` once the arm is still).
- **`estop` holds in place** (decision B1). The contract `estop` latches; the arm holds the position measured when
  it came, with kp as configured and gravity feedforward, and follows no setpoint until `release`. `release`
  holds where the arm is; it does not resume the earlier motion.
- **Hardware faults latch and damp.** No fresh feedback from a motor for 5 reads (`fault: link_lost`), a motor
  above 70 C (`over_temperature:<joint>`), or a tracking error above 0.35 rad for 25 reads
  (`tracking_error:<joint>`) latch an estop with the fault as reason; the motors then get damping only (kp 0, no
  gravity feedforward), because the measurement or the control cannot be trusted. **The arm sinks slowly under
  gravity** (about 0.1 rad/s in P2). Only `release` clears it, and a release while the fault is still there
  latches again at once.
- **Reading with the motors off.** RobStride has no "send me your status" command; a motor answers a disable
  frame with its status. So with the motors off the node reads by sending disable (an off motor stays off). With
  the motors on, every MIT command is answered. Whether a motor answered this cycle is counted from a raw CAN
  socket of the node's own (status frames per motor ID): motorbridge keeps only the last frame, and a motor
  holding still repeats its frame exactly (50-90 % of answers in P1), so "the value changed" is no test.
- **Hard stops.** Joints 2 and 3 rest on hard stops at about -0.022, just below the description's lower limit 0.
  The node holds there without a fault and reports what it measures. dora-moveit's executor (302acb1) clamps a
  trajectory's start, and the planned waypoints of that joint past that limit by at most 0.05 rad, to the limit,
  so moves start from the rest pose.
- **Gravity feedforward.** Each hold or track command carries the gravity torque at the measured position, from
  [`arms/b601_rs.dynamics.xml`](arms/b601_rs.dynamics.xml) (the vendor URDF's inertials, no meshes:
  `tools/build_dynamics.py`), clipped per motor to `max_gravity_torque` (10 Nm RS06, 3 Nm RS00). Without it the
  arm sagged in P3 (elbow 0.04-0.054 rad, matching the model's 6.8 Nm at kp 150). `B601_GRAVITY=0` turns it off.
- **On exit** (dora's STOP) the node damps the arm (kp 0) until it is still (every joint within 0.005 rad for
  0.5 s), then disables the motors (decision B3) and prints `[b601_rs] motors disabled`. **If the arm is still
  sinking after 8 s** (or no feedback came during them) **the motors are not disabled**: they are left with the
  damp frame (a RobStride motor keeps executing its last MIT frame, so it keeps braking; disabling would drop the
  arm), and the node prints `[b601_rs] WARNING: arm still sinking after 8 s; motors left damping (kp 0) — support
  the arm and cut the 48 V once it rests`. Other last lines: `read only: the motors were never enabled`, and
  `WARNING: the disable did not reach the motors ...` (CAN down).

Environment of the node:

| Variable | |
|---|---|
| `B601_ENABLE` | `"1"` powers the motors; anything else reads only (default) |
| `B601_BUS` | `motorbridge` (default, the real arm) or `fake` (an ideal arm, no hardware) |
| `B601_FAKE_START` | fake arm only (ignored with a warning otherwise): its start pose, 6 comma-separated angles in rad (default: `home`, all zeros), e.g. `0,-0.022,-0.022,0,0,0` |
| `B601_HW_CONFIG` | hardware config (default `config/b601_rs.hw.yaml`) |
| `B601_GRAVITY` | `"0"`: no gravity feedforward |
| `ROBOT_DESCRIPTION` | arm description (default `arms/b601_rs.arm.yaml`) |
| `ARM_TRUTH_LOG` | optional: the measured positions of every cycle, for dora-moveit's L1 checks |

## L1 conformance

dora-moveit's L1 checks (`tools/conformance/arm_l1`, its README) run the node in a dataflow next to a probe and
judge what it reports against the measured positions. From the repository root, in the prepared shell (see
Setup), with dora-moveit at `<dora-moveit>`:

```bash
L1="python <dora-moveit>/tools/conformance/arm_l1/run.py"
# fake arm (no hardware; B601_ENABLE=1 powers only the fake arm's motors)
$L1 --adapter nodes/b601_rs.py --mode setpoint --description arms/b601_rs.arm.yaml --work build/l1-fake \
    --env B601_BUS=fake --env B601_ENABLE=1
# fake arm starting at the real arm's rest reading, on the hard stops
$L1 --adapter nodes/b601_rs.py --mode setpoint --description arms/b601_rs.arm.yaml --work build/l1-fake-hardstop \
    --env B601_BUS=fake --env B601_ENABLE=1 --env B601_FAKE_START=0,-0.022,-0.022,0,0,0
# simulation (dora-mujoco in contract mode on build/b601_rs.xml): checks the description and the model
MUJOCO_HEADLESS=1 $L1 --adapter nodes/mujoco_sim.py --mode setpoint --description arms/b601_rs.arm.yaml \
    --work build/l1-sim --env MODEL_NAME=$PWD/build/b601_rs.xml --env SIM_INITIAL_POSE=home
```

Each takes about a minute (eight `dora run`s, one per scenario). The runner prints one line per check and
`level: L1 PASS|FAIL`; the report is `<work>/report.json`, and each scenario's dora output (the node's lines
included) is in `<work>/<scenario>/dora.log`, not on the terminal.

Results (2026-12-03, this package at 7633a35, default tolerances; dora-moveit 302acb1, the fake arm from the hard
stops again on d484024):

| Run | Level | Notes |
|---|---|---|
| fake arm from `home` | **L1 PASS** | every check PASS (`A3.traj_arrival` SKIP: trajectory mode only); A4 moved 0.25 rad toward the step before the expiry stopped it; A7 refused as `setpoint_refused:limits` |
| fake arm from the hard stops | **L1 PASS** (302acb1 and d484024) | as above; A7 "started past a limit (joint2 -0.0220, joint3 -0.0220), judged beyond that reading" (d484024 excuses at most 0.05 rad past a limit) |
| simulation | **L1 PASS** | every check PASS (`A3.traj_arrival` SKIP); `A2.velocity_honest` judged dora-mujoco's reported velocities (893 moving samples within 0.5-2 x truth); A4 moved 0.24 rad toward the step; stop and estop confirmed after 0.03 s |

Also from the hard stops, the fake dataflow with the probe (`APP_PROBE=1 B601_FAKE_START=0,-0.022,-0.022,0,0,0
dora run b601_rs_fake.yml --stop-after 90s` in `dataflows/`): `done: 5/5 reached, worst error 0.0000 rad`,
`probe: PASS`, `back home True`, `motors disabled`.

History: with dora-moveit 7cb5778 the same three runs gave fake PASS, simulation PASS and, from the hard stops,
FAIL on `A7.limits_refused` alone (that A7 counted the rest reading below the limit as a violation), and the fake
dataflow from the hard stops reached 0/5 (`waypoint_out_of_limits`). dora-moveit fixed both (9142b93, 0395f3e).

## Residual risks and operating notes

- **The software estop is not the 48 V switch.** `estop` (from `MoveGroup.estop()` or the gate) holds the arm in
  place with the motors powered. It depends on this node, CAN and the motors working. Keep a hand on the 48 V
  switch for every powered step.
- **A hardware fault damps: the arm sinks** at about 0.1 rad/s (P2) to its hard stops. Support a lifted arm, or
  accept the sink.
- **CAN loss.** The node reports `fault: link_lost`, latches and sends damping, which cannot reach the motors
  while the link is down. What the motors then do is **undecided** (decision B2, the user's call): keep executing
  the last MIT frame (its position target, gains and gravity torque, unsupervised), or a CAN timeout set in the
  motors that disables them, so a lifted arm falls. Until then: on `link_lost`, cut the 48 V. After a CAN drop
  `can0` must be brought up again (`sudo ip link set can0 up`).
- **Exit takes up to 8 s, and may end with the motors left damping.** On exit the node damps until the arm is
  still, at most 8 s, then disables. An arm still sinking after 8 s is left damping, not disabled (see The node):
  support the arm and cut the 48 V once it rests.
- **Ctrl-C under `dora run`** (the dataflows): press Ctrl-C **once** and wait, at most 10 s, for
  `[b601_rs] motors disabled` (or the left-damping warning). dora sends SIGTERM 10 s after its STOP and SIGKILL 5 s
  later. **A second Ctrl-C kills the node at once**: if it was damping, the motors keep the damp frame (enabled,
  kp 0); if the arm was moving, the motors stay enabled holding or tracking the last command, with no temperature,
  feedback or tracking supervision, until the 48 V is cut.
- **Ctrl-C under the L1 runner** (`run.py`; SIGTERM and SIGHUP take the same path): press Ctrl-C once. The runner sends `dora run` one SIGINT (the node
  damps and disables as on any exit), waits up to 15 s, starts no further scenario, writes no report and exits
  with code 130 (`interrupted: no further scenario started, no report written`). Further Ctrl-C presses are
  ignored while it waits; after 15 s it terminates `dora run`. If anything looks wrong, the 48 V switch is the
  stop, not the keyboard.
- **Clean shell.** dora passes the shell's environment to every node (see Setup): `APP_PROBE`, `B601_GRAVITY`,
  `B601_HW_CONFIG`, `ARM_TRUTH_LOG`, `ARRIVAL_TOLERANCE`, ... left in the shell change what a real flow does. Run
  the check command of Setup before every real-arm step. `b601_rs_read.yml` sets `B601_ENABLE: "0"` itself, so
  an exported `B601_ENABLE=1` cannot power the motors there.
- **Arrival tolerance 0.04 rad on the real arm** (P4: base and wrist roll at kp 50 stop 0.03-0.04 short, static
  friction): the real flows set `ARRIVAL_TOLERANCE` and `APP_ARRIVAL_TOLERANCE` to 0.04, and L1 on the real arm
  runs with `--set arrival_tolerance=0.04`. The fake arm and the simulation use the contract's default 0.02.
  Precision tuning (gains, friction compensation) is open.
- **The stop, expiry and estop holds are a step to the position measured** at that moment (contract); on the real
  arm the command then jumps back by the tracking lag of the moment. Watch it in P7.

## Bring-up on the real arm

Rules for every step:

- A person stands at the arm with a hand on the 48 V switch. **Each run starts only when that person says go.**
  The command, what to expect and when to cut the 48 V are agreed before each powered run.
- Start every powered step from the arm's rest pose (all joints at zero; joints 2 and 3 read about -0.022 on
  their hard stops). Run every command in the prepared shell (see Setup; the check command prints nothing), from
  the repository root unless it says `cd dataflows`.
- **Cut the 48 V** at once on: any motion that was not expected (direction, size or speed); the arm dropping or
  sinking while it should hold; a `fault=link_lost`, `fault=over_temperature:...` or `fault=tracking_error:...`
  line; any `[b601_rs] WARNING` or `ERROR` line, including `the disable did not reach the motors`; a Python
  `Traceback`; a node or `dora run` that does not end within 15 s of Ctrl-C; a second Ctrl-C pressed while the arm
  was lifted or moving. After `motors left damping (kp 0)`: support the arm and cut the 48 V once it rests.

The CAN adapter (gs_usb / candleLight) at 1 Mbit/s, the RobStride default:

```bash
sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
```

P1-P4 ran on 2026-12-02. The P1 and P2 tools use the hardware layer directly and still work as written (`hold.py`
now also leaves an arm that is still sinking after 8 s damping, like the node). P3 and P4 ran on the node before
the contract (ports `joint_commands` / `joint_positions`); their dataflows now run the contract node. Of the two,
only `b601_rs_real_full.yml` (P4's) is run again, in P8.

| Step | Powers motors | Command | Pass when | Result |
|---|---|---|---|---|
| P1 read | no | `python tools/read_state.py --seconds 60`, then `python tools/pose_check.py` | All six answer; the angles at rest are near 0. Then pose the arm by hand (every joint away from zero; hold it, joints 2 and 3 fall back unpowered) and run `pose_check.py`: the model rendered at the angles read (`build/p1/pose_check.png`) must look like the arm. A joint bent the other way: flip its `direction` | all six answer; motor -> joint mapping = the vendor's (directions +1, offsets 0), checked by picture |
| P2 hold | yes | `python tools/hold.py --hold 5 --damp 2` (lifted: add `--min-lift 0.3 --wait-lift 60`) | No motion when enabling; hold error under 0.02 rad; no fault while holding; the damped sink is slow | at rest: error 0.0088 rad; lifted (shoulder 0.72, elbow 0.61): 0.021 rad; damped sink ~0.1 rad/s |
| P3 small moves | yes | `cd dataflows && dora run b601_rs_real.yml` (`APP_SCALE` 0.1) | `5/5 reached`, no estop | pre-contract node: 5/5 within 0.02 rad (worst 0.016) |
| P4 full moves | yes | `cd dataflows && dora run b601_rs_real_full.yml` (`APP_SCALE` 1.0) | `5/5 reached`, no estop | pre-contract node: all five executed, no fault or estop, 35 C max; arrival within **0.04 rad**, lag in the direction of travel (0.02 not met: base and wrist roll at kp 50 stop 0.03-0.04 short) |

### P5-P8: the contract node on the real arm

L1 on the real arm uses the real bus, the motors on, the real arm's arrival tolerance and `--confirm-each` (`$L1`
as in [L1 conformance](#l1-conformance)):

```bash
L1="python <dora-moveit>/tools/conformance/arm_l1/run.py"
REAL="--adapter nodes/b601_rs.py --mode setpoint --description arms/b601_rs.arm.yaml --env B601_BUS=motorbridge --env B601_ENABLE=1 --set arrival_tolerance=0.04 --confirm-each"
```

**`--confirm-each`: one Enter per scenario.** Before each scenario the runner prints
`[l1] [i/N] <scenario>: <what it does>` and waits for Enter. Before pressing Enter:

1. The person at the arm confirms that the arm rests on its stops (the previous scenario's exit damping has
   ended; a node may still be damping the motors) and says go.
2. The scenario logs so far are clean: in another terminal (prepared shell, repository root) this prints nothing:

   ```bash
   grep -hE 'fault=(link_lost|over_temperature|tracking_error)|WARNING|ERROR|did not reach the motors|left damping|Traceback' \
       build/real/<step>/*/dora.log
   ```

`q` + Enter, Ctrl-D or Ctrl-C stops the run: no further scenario, no report, exit 130. The prompt is written to
stderr and needs the terminal on stdin: do not redirect or pipe the runner's output (no `2>&1`, no `| tee`);
without a terminal the runner refuses the flag (exit 2).

During every L1 run the node's lines go to the scenario logs, not to the terminal. **Follow them in a second
terminal** (same prepared shell, repository root), started before the run, with `<step>` the run's `--work`
directory name:

```bash
tail -F build/real/<step>/{boot,follow,expiry,stop,estop,estop_bad,limits,upstream}/dora.log 2>/dev/null \
    | grep --line-buffered -E '\[b601_rs\]|Traceback|ERROR'
```

and **after each run** check that this prints nothing:

```bash
grep -hE 'fault=(link_lost|over_temperature|tracking_error)|WARNING|ERROR|did not reach the motors|left damping|Traceback' \
    build/real/<step>/*/dora.log
```

(dora's own `WARN ... dropping event` lines are expected and not matched.) A partial run prints its level with
the selection, for example `level: L1 PASS (overridden: arrival_tolerance=0.04) (partial: --only A1)`.

What L1 does with this arm (from the description and dora-moveit's `tools/conformance/arm_l1/scenarios.py`): it
starts at the measured position, moved 0.01 rad inside the limits (joints 2 and 3: 0.01), and moves every joint
20 % of its range toward the middle: joint 1 to about **+1.01 rad (58 deg)**, joints 2 and 3 to about **+0.60 and
+0.64** (the arm lifts), joints 4 and 5 to about +0.59 and +0.63, joint 6 to about +0.91, along one minimum-jerk
ramp of 2.37 s. The ramp is timed by joint 1, whose peak speed is 0.8 of its description velocity: **0.8 rad/s**;
the others peak lower (joints 2-5 about 0.47-0.50 rad/s, joint 6 about 0.72 rad/s). `stop`, `estop`, `estop_bad`
and `upstream` interrupt the ramp at its middle, at that peak speed, about half-way (joint 1 about +0.51, joints
2 and 3 about +0.31).

| Step | Powers motors | Command | Pass when |
|---|---|---|---|
| P5 read through the node | no | `cd dataflows && dora run b601_rs_read.yml --stop-after 10s` | `[print_state]` lines with all six joints, near 0 at rest (joints 2 and 3 about -0.022), `enabled=False`, no fault; at the end `read only: the motors were never enabled` |
| P6 L1, powered, no motion | yes | Three runs, each its own go: `$L1 $REAL --work build/real/p6-a1 --only A1`, `$L1 $REAL --work build/real/p6-a2-state --only A2.state_rate`, `$L1 $REAL --work build/real/p6-a2-status --only A2.status_rate` (each runs only the 3 s `boot` scenario; `--only A2` would run every scenario) | Each `level: L1 PASS (overridden: arrival_tolerance=0.04) (partial: --only ...)`; the arm does not move; each ends with `[b601_rs] motors disabled` in the log; the grep prints nothing |
| P7 L1, motion | yes | One at a time, each its own go: `$L1 $REAL --work build/real/p7-<x> --only <x>` for `A3`, `A4`, `A5`, `A6`, `A7`, `A8`; once all pass, the whole L1 in one run: `$L1 $REAL --work build/real/p7-all` (with `--confirm-each`, from `$REAL`: this full run is the real-arm L1 record) | Each PASS and the grep prints nothing. See below for what each does |
| P8 moves through the gate | yes | `cd dataflows && dora run b601_rs_real_full.yml` (`APP_SCALE` 1.0, arrival 0.04), then, its own go, `APP_PROBE=1 dora run b601_rs_real_full.yml` | First: `done: 5/5 reached`. With the probe: `probe: PASS` (stop True; go while estopped False with the arm not moving; release True; go after release True), then `back home True`. Each run: the app finishes and the arm holds at home; press Ctrl-C **once** and wait for `[b601_rs] motors disabled` (or the left-damping warning) |

P7, run by run:

| Run | Scenarios | What the arm does |
|---|---|---|
| `--only A3` | follow | The full ramp to the target above (lifts to joints 2/3 about +0.6), holds 1.2 s, then the exit damping lowers it slowly (B3: about 0.1 rad/s, a few seconds) |
| `--only A4` | expiry | A step toward the same target, streamed 0.3 s: the command accelerates (2 rad/s^2 joints 1-3, 3 rad/s^2 joints 4-6) for about 0.4 s and stops when the last setpoint expires (on the fake arm 0.17 rad on joints 1-3, 0.25 rad on joints 4-6) |
| `--only A5` | stop | The ramp, stopped at its middle at peak speed; holds 1.2 s; exit damping |
| `--only A6` | estop, estop_bad | **Two scenarios, two lifts and two exit dampings** (each scenario after its own Enter). estop: the ramp, estop at its middle (the arm stops in place, B1, and stays while 1 s of further commands are dropped), release, then a 0.1 rad move of every joint toward the middle of its range, held 1.2 s. estop_bad: the same up to the estop (sent as bytes that are not JSON), ends 0.2 s after it is confirmed |
| `--only A7` | limits | One setpoint stream with joint 2 at -0.1 (0.1 past its lower limit), the others where they are: refused as a whole (`setpoint_refused:limits`), **no motion** |
| `--only A8` | upstream | The ramp; at its middle the probe exits: the node stops the arm (`upstream_lost`) and holds until the run ends a few seconds later; exit damping |
| full run | all 8 | The eight scenarios one after the other, all powered, each started by Enter (about 1-2 minutes of motion, plus the pauses). Before each Enter: the arm rests on its stops and the grep is clean (see `--confirm-each` above). A scenario that ended with `motors left damping` leaves the motors on: wait until the arm rests before Enter, because the next scenario's start reads the motors by sending disable, which switches them off. This run's `report.json` (with `"confirm_each": true`) is the real-arm L1 record |

Records of the real-arm steps go to `build/real/<step>/` (`build/` is not in git) and into this README.

## Known limits

- **Plan in free space only.** dora-moveit's OMPL planner checks collisions with a built-in kinematic model
  that is not this arm's, so the dataflows use `PLANNER_TYPE=simple` (straight lines in joint space, no
  collision checks).
- The MuJoCo model has no self-collision (the convex hulls of neighbouring links overlap); the arm collides with
  the floor only.
- The gripper (motor ID 7) is not driven.
- The velocity a RobStride motor reports does not match the derivative of its position in scale or sign (noted
  in the vendor's code). `arm_joint_state` reports `velocity: null`; stillness is judged from positions.
- `release` while a hardware fault is still present is answered `done` with the estop still set (the latch is
  applied again at once); the contract would also allow `refused`.

## Why not Seeed's LeRobot plugin

It runs this arm, but for this use: `disconnect()` moves the arm to zero, `connect()` enables the motors, joint
directions are applied to commands but not to the positions it reads, and a motor that does not answer reads
as 0. The node uses motorbridge directly with the plugin's IDs, models and gains.
