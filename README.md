# rebot-b601-rs-dora-node

The reBot **B601-RS** arm (six RobStride motors on CAN, and a seventh for the gripper) as a
[dora-moveit](https://github.com/dora-rs/dora-moveit) robot package: its arm description, a dora node that drives the
real arm as an adapter of dora-moveit's arm controller contract 1.2 (stamped outputs; the gripper as its end effector: on the fake arm
now, on the real arm from bring-up [P9](#p9-p12-the-gripper-and-the-command-flow-on-the-real-arm)), a MuJoCo model
built from the vendor URDF, and the declarations (package manifest 1.2) from which dora-moveit's renderer builds the
dataflows that run dora-moveit's own nodes against each of them. dora-moveit itself is not changed.

| | |
|---|---|
| Package manifest | [`dora_moveit_package.yaml`](dora_moveit_package.yaml) (manifest 1.2): needs `arm_description >=1.0,<2`, `port_types >=2.3,<3`, `arm_controller_contract >=1.2,<2`, `package_manifest >=1.2,<2`; declares the adapters, apps and flows below |
| Arm description | [`arms/b601_rs.arm.yaml`](arms/b601_rs.arm.yaml), generated from the vendor URDF; named poses `home` and `ready` (the start pose for relative moves, see [arm_api](#commanding-the-arm-through-arm_api-fake-arm-and-mujoco)) |
| Hardware config | [`config/b601_rs.hw.yaml`](config/b601_rs.hw.yaml): CAN channel, motor IDs and models, MIT gains, joint directions, fault thresholds; the gripper (motor 7): its open and closed motor positions, gains and force bounds (calibrated on the real arm in bring-up P9.1, 2026-12-07) |
| Node | [`b601_rs_node/`](b601_rs_node/), started by [`nodes/b601_rs.py`](nodes/b601_rs.py): a setpoint-mode adapter behind dora-moveit's safety gate `arm_gate`; with `B601_GRIPPER=1` it drives the gripper as the contract's end effector ([The gripper](#the-gripper)) |
| Dataflows | rendered, not hand-written (see [Running](#running)): the manifest's flows `b601_rs_sim` (MuJoCo), `b601_rs_fake` (the node on an ideal fake arm), `b601_rs_read` (the real arm, read only), `b601_rs_real` and `b601_rs_real_full` (the real arm, small and full moves). [`docs/render-comparison.md`](docs/render-comparison.md): the rendered flows against the hand-written ones they replace |
| Adapters | `b601_rs_real`, `b601_rs_fake`, `b601_rs_read`: [`nodes/b601_rs.py`](nodes/b601_rs.py) with the bus, power and gripper pinned in the manifest (`B601_GRIPPER`: `"1"` and `end_effector: {kind: gripper}` on `b601_rs_fake` and, since bring-up P9, on `b601_rs_real`; `"0"` on `b601_rs_read`, motors off); `b601_rs_sim`: dora-mujoco (`python -m dora_mujoco.main`) on `build/b601_rs.xml`, no gripper |
| Tools | [`tools/read_state.py`](tools/read_state.py) (the joints, with `--gripper` motor 7 and with `--fk` the tool point (x, y, z), read with the motors off: P1, P9), [`tools/gripper_check.py`](tools/gripper_check.py) (P9: small gripper moves at low force, motor 7 alone powered), [`tools/run_real.sh`](tools/run_real.sh) (the first Ctrl-C as one SIGINT to `dora run`, later ones ignored), [`tools/hold.py`](tools/hold.py) (P2) |
| Apps | [`apps/joint_moves.py`](apps/joint_moves.py) (MoveGroup: home, three targets, home; `APP_SCALE`, `APP_ARRIVAL_TOLERANCE`, `APP_PROBE`), [`apps/print_state.py`](apps/print_state.py) (read only) |

**Status (2026-12-08).**

- On the contract (this version, with dora-moveit 302acb1 and d484024): dora-moveit's L1 conformance checks pass on
  the fake arm started at `home`, on the fake arm started at the real arm's rest reading (joints 2 and 3 at -0.022, on
  their hard stops), and in simulation; the fake dataflow from that rest reading moves 5/5 and passes the stop / estop
  / release probe (see [L1 conformance](#l1-conformance)). On the real arm (2026-12-03, node `99e470e`, dora-moveit
  `d484024`): **L1 PASS** with arrival tolerance 0.04 (`--set arrival_tolerance=0.04`), all eight scenarios in one
  run; full-size moves through the gate 5/5 within 0.0104 rad and the stop / estop / release probe PASS (P5-P8,
  [results](#p5-p8-results-2026-12-03)).
- Manifest 1.1 (2026-12-04, dora-moveit `95d2aab`, in master since PR #9 `c3190f6`): the flows are rendered from the manifest (the hand-written ones
  they replace are compared in [`docs/render-comparison.md`](docs/render-comparison.md)); dora-moveit's
  conformance check reaches **L2** (L0 static, L1 on the fake arm, L2 end to end in MuJoCo; see
  [Conformance check](#conformance-check-l0-l2-manifest-11)). On the real arm the rendered flows passed a smoke
  run: read, small moves, full moves 5/5 and the stop / estop / release probe ([results](#rendered-flows-on-the-real-arm-2026-12-04)).
- Core from git (2026-12-05, dora-moveit `8af0f50` installed by `pyproject.toml`, no checkout; see
  [Core version](#core-version)): without hardware the 230 tests pass, the conformance check reaches **L2** again,
  L1 at arrival 0.04 passes, and so does the fake arm from the hard stops. Not yet run on the real arm with this core.
- Contract 1.2 stamps (2026-12-06, on the fake bus only; contract 1.2 is in dora-moveit since `15402df`, the pin was
  then `aaa8af1`; for the pin now see [Core version](#core-version)): the node reports `contract: "1.2"`. `arm_joint_state` carries `seq`, `stamp_mono_ns`
  (the frame time of the oldest motor feedback frame that makes up the positions; a stale motor keeps its old
  time), `stamp_uncertainty_ns` (that frame's), `source_instance` and `boot_id`. A motor answers each request (an
  MIT command; with the motors off, the read's disable) with one status frame, and a fresh frame is taken as the
  answer to the motor's latest request: its frame time is the `CLOCK_MONOTONIC` ns just before that request went out
  (the position is measured at or after it, so the stamp is never later than the reading), and its uncertainty runs
  from there to the end of the poll that received it (about one control period with the motors on). This holds
  while a motor answers before its next request (20 ms); a later answer would be stamped up to one period late. The
  status frames are counted and the positions read in one step (count, read, count again until nothing new came
  in), so a motor counted fresh is read from its newest frame. `arm_status` carries the same group stamped with the
  newest such read time and its uncertainty (with the gripper: motor 7's frame time, taken the same way: when
  `end_effector.position` was read), and `stop.stamp_mono_ns` at the first report of each stop id and state.
  Stamps are taken only for a message that is sent. Until every motor has answered once, no joint state is
  published and a status is stamped with the node's start time. On the real arm since bring-up P10
  (`A9.source_stamps` PASS, [results](#p10-results-2026-12-07)).
- Core 1.1 (2026-12-06, dora-moveit `20c51e6`: arm controller contract 1.1, arm_api 1.0): the node keeps contract
  1.1 without a gripper and reports `contract: "1.1"` (one test pinned "1.0"); without hardware the 230 tests pass,
  the conformance check reaches **L2** and L1 at arrival 0.04 passes. Neither the fake arm from the hard stops nor the
  real arm has run on this core.
- arm_api (2026-12-06, the same core): the named pose `ready` (the start pose for relative moves; at `home` joints 2
  and 3 are on their lower limits), with the 231 tests and the conformance check at **L2** (its reach now includes
  `ready`); dora-moveit's `builtin:arm_command` drives the fake arm and MuJoCo through arm_api, directly and through
  moveit-arm-dora-node 0.2.0 ([arm_api](#commanding-the-arm-through-arm_api-fake-arm-and-mujoco)). On the real arm
  since bring-up P11, with `dora-moveit-arm` ([results](#p11-results-2026-12-07)), and through
  moveit-arm-dora-node 0.2.0 from Octos in P12b (one move, [results](#p12b-results-2026-12-07)).
- The gripper (2026-12-07, the same core; manifest 1.2, contract 1.1 with an end effector): with `B601_GRIPPER=1`
  the node drives motor 7 as the contract's gripper ([The gripper](#the-gripper)); the fake adapter declares it.
  Without hardware the 417 tests pass, L1 with `--end-effector gripper` passes on the fake arm (E1-E4, also with an
  object in the gripper's way), the conformance check reaches **L2** with E1-E4 PASS, and the command flow with a
  workspace box drives the fake arm and its gripper through arm_api and moveit-arm-dora-node 0.2.0 (one step of the
  demo did not give the expected result: [results](#commanding-the-arm-through-arm_api-fake-arm-and-mujoco)). On the
  real arm the gripper stayed off (`B601_GRIPPER: "0"` pinned) until bring-up
  [P9](#p9-p12-the-gripper-and-the-command-flow-on-the-real-arm).
- Contract 1.2 with the gripper (2026-12-07, dora-moveit `aaa8af1`, the pin; the gripper and ready-pose work merged
  with the contract 1.2 stamps): with the gripper, `arm_status` is stamped with motor 7's frame time (when
  `end_effector.position` was read), `arm_joint_state` with the joints'. Without hardware the 438 tests pass,
  `dora-moveit-check check --level 2` reaches **L2** (L1 on the fake arm with E1-E4 and `A9.source_stamps` PASS, L2
  6/6 in MuJoCo; [Conformance check](#conformance-check-l0-l2-manifest-11)), and `dora-moveit-check arm-exec`
  (arm-exec/2 through `builtin:arm_command` on the fake arm and its gripper, synthetic TTLs) passes 14/14: `plan_only`
  and `move_measured` on `ready`, the gripper's close measured from a stamped `arm_status`. The real arm ran none of
  this then; since, the stamps and the gripper ran on it in bring-up P10 and the command flow in P11. arm-exec/2 ran on
  the real arm in bring-up P12a ([results](#p12a-results-2026-12-07)).
- Bring-up P9 (2026-12-07, tools at `0c48129`, node code unchanged; [results](#p9-results-2026-12-07)): the gripper
  calibrated on the real arm (a stroke of 5.928 rad, 7.55 times the 0.785 rad assumed before), its gains tuned on
  that stroke with motor 7 alone powered (`tools/gripper_check.py`: the full stroke at effort 0.5, 8/8 reached, no
  overshoot), and the workspace floor measured with the gripper tip on the table. `b601_rs_real` and
  `b601_rs_real_full` now drive the gripper (`B601_GRIPPER: "1"`, `end_effector: {kind: gripper}`), and the real
  command flow has the measured box ([The command flow on the real arm](#the-command-flow-on-the-real-arm)).
- Bring-up P10 and P11 (2026-12-07, this package at `b042173`, dora-moveit `aaa8af1`): L1 with the gripper on the
  real arm, `--confirm-each`: **L1 PASS (overridden: arrival_tolerance=0.04)** with E1-E4 and `A9.source_stamps` PASS
  ([results](#p10-results-2026-12-07), with the measured stamp intervals); the real command flow driven with
  `dora-moveit-arm`: 16 of 16 steps as expected (`home`, `ready`, 5 cm left / right / up / down and back, the gripper
  closed and opened, the box's refusal with `--plan-only`), one Ctrl-C: `motors disabled`
  ([results](#p11-results-2026-12-07)). arm-exec/2 (the Open Robot SDK) ran on the real arm since, in P12a (next),
  and Octos in P12b. Without hardware the 487 tests pass.
- Bring-up P12a (2026-12-07, this package at `7b171b0`, dora-moveit `aaa8af1`, the Open Robot SDK at
  open-robot-stack `bba4d77`): the real arm and its gripper driven through the SDK's robot-exec/2 gateway and
  arm-exec/2 to dora-moveit's `builtin:arm_command` in managed mode (`b601_rs_sdk_real`), one confirm gate per
  step: **36/36 PASS** in the second run ([results](#p12a-results-2026-12-07)): `home`, `ready`, 5 cm left /
  right / up / down and back, the box's refusal, a plan-only move, the gripper closed and opened, a scoped stop in
  mid-move, and the exit (the SDK's stop, then one SIGINT: `motors disabled`). The first run stopped at its sixth
  step on the test's own tool check, which was tighter than the arm's arrival tolerance.
- Bring-up P12b (2026-12-07, this package at `a36b235`, dora-moveit `aaa8af1`, moveit-arm-dora-node `143230a`
  (0.2.0), Octos `be97072` with the model `claude-opus-5-5`): Octos drove the real arm through the octos-robot-skills
  bridge (`2ac146e`), moveit-arm-dora-node and arm_api on P11's command flow, with a gate at the arm that executes a
  move only on Enter there. In the second run one move, 3 cm up, was approved at the gate and executed (`SUCCEEDED`,
  the tool 26.5 mm up), then one Ctrl-C: `motors disabled` ([results](#p12b-results-2026-12-07)). The user ended the
  bring-up there and counted it as passed; the other P11 steps ran through the skill and its gate on the fake arm
  only.
- Bring-up P12c (2026-12-08, this package at `0da6fb5`, dora-moveit `aaa8af1`, the Open Robot SDK at
  open-robot-stack `6118f2b`): Octos (the model `claude-opus-5-5`) drove the real arm through the SDK's MCP adapter,
  its robot-exec/2 gateway and arm-exec/2 to `builtin:arm_command` in managed mode (P12a's flow `b601_rs_sdk_real`),
  with a gate at the arm for every rearm and every executed motion. In the second run the status, a plan-only
  `home` (after a rearm approved at the gate) and an executed `home` (every joint within 0.008 rad) passed; `ready`
  was refused at the gate without an answer and not repeated; each exit: one Ctrl-C, `motors disabled`
  ([results](#p12c-results-2026-12-08)). R5-R9 (the 5 cm steps, the gripper, the box's refusal, a refusal at the
  gate, a stop in mid-move) ran on the fake arm only.
- Core `bb1b6e5` (2026-12-08, dora-moveit master after PR #24: `arm_command`'s `max_pending` evicts the oldest record
  whatever its kind, so a long session no longer loses its retires; no change to the contract, arm_api or the
  arm-exec/2 wire): without hardware the 487 tests pass, the conformance check reaches **L2**, and
  `dora-moveit-check arm-exec` passes 14/14 on the fake arm and its gripper
  ([Conformance check](#conformance-check-l0-l2-manifest-11)). Not yet run on the real arm with this core: every
  real-arm result above ran on `aaa8af1`.
- Core `442ff01` (2026-12-08, dora-moveit master after PR #26, the settle stop: a `retire` of an executed motion that
  has ended sends a fence stop when no motion of its stop domain is ACTIVE, so the gateway gets positive stop evidence
  after a success with no revoke, latch or rearm; `arm_exec` stays 2.0, no change to the contract, arm_api or the
  arm-exec/2 wire): without hardware the 487 tests pass, the conformance check reaches **L2**, and
  `dora-moveit-check arm-exec` passes 15/15 on the fake arm and its gripper (the new step `settle_after_success`:
  evidence positive after the retire's settle stop, no revoke). The P12c kit's scripted fake-arm run (36 checks, see
  [P12c](#p12c-results-2026-12-08); the Open Robot SDK at `6118f2b`, unchanged, drives `b601_rs_fake` through its
  gateway) passed 36/36 twice. The kit pins B601 main `0da6fb5` (the same node code as this version) and its venv;
  `442ff01`'s `dora_moveit` was bind-mounted over that venv's in the run's own mount namespace. After each of its 10
  executed successes the arm was usable again 0.44-0.62 s after `SUCCEEDED` (positive stop evidence, nothing to
  rearm; median 0.57 and 0.56 s), against 2.10 s median before the settle stop (one run on `de8231a`, the same
  `arm_exec` code as `bb1b6e5`: evidence after 1.24 s, then a revoke and a rearm). No `NO_FENCE_STOP`, revoke or
  rearm followed a success; the stop, estop and kill checks keep their own revokes and rearms. On the real arm since
  bring-up P12d (next); every real-arm result above ran on `aaa8af1`.
- Bring-up P12d (2026-12-09, this package at `fce7907`, dora-moveit `442ff01`, the Open Robot SDK at
  open-robot-stack `7422409`, the gateway side of the settle stop): a quick check of the settle stop on the real arm
  through P12c's Octos chat (the model `claude-opus-5-5`), MCP proxy and gate. The status, then `ready` executed after
  a rearm approved at the gate; the arm was usable again **0.565 s** after `SUCCEEDED` (positive stop evidence after
  the retire's settle stop; no revoke, no rearm), against 2.10 s for P12c's executed `home` on `aaa8af1` (evidence
  after 1.28 s, then a revoke and a rearm); one Ctrl-C, `motors disabled` ([results](#p12d-results-2026-12-09)).
- Before the contract (2026-12-02, the old `joint_commands` / `joint_positions` node): bring-up P1-P4 ran on the
  real arm; P4 executed full moves with arrival within 0.04 rad.

## Setup

Python 3.11+ (dora-moveit needs it) and a checkout of the vendor repository
[reBotArm_control_py](https://github.com/vectorBH6/reBotArm_control_py) (the URDF and meshes come from there; they
are not copied into this repository). No checkout of dora-moveit: `pip install -e ".[dev]"` installs dora-moveit and
dora-mujoco from the dora-moveit repository at the commit named under [Core version](#core-version), with dora 1.1.0
(the Python package and the CLI) and the test tools.

```bash
python3.11 -m venv .venv          # or, with uv: uv venv --python 3.11 --seed .venv
source .venv/bin/activate
pip install -e ".[dev]"
export REBOT_VENDOR=<reBotArm_control_py checkout>      # tests that need the URDF are skipped without it
python tools/build_sim.py $REBOT_VENDOR/urdf/00-arm-rs_asm-v3/urdf/00-arm-rs_asm-v3.urdf   # -> build/b601_rs.xml
pytest
```

CI ([`.github/workflows/ci.yml`](.github/workflows/ci.yml), on every pull request and push to `main`) does the same
on `ubuntu-latest` with Python 3.11 and the vendor repository at a fixed commit, then runs the
[conformance check](#conformance-check-l0-l2-manifest-11) to `--level 2` (L1 on the fake arm, L2 in MuJoCo) and
`dora-moveit-check arm-exec` on the fake arm. No hardware: it never runs a real flow.

The dora CLI must be the same version as the `dora-rs` Python package (1.1.0): an older `dora` earlier on `PATH`
fails with "Could not initiate node from environment variable".

**Every command in this README** runs in a shell prepared like this (a new terminal, no ROS sourced; with ROS
sourced in your shell startup, the `unset` removes it):

```bash
cd <this repository> && source .venv/bin/activate && unset PYTHONPATH AMENT_PREFIX_PATH
env | grep -E '^(APP_|B601_|ARM_|EXEC_|ARRIVAL|SETPOINT|START_LIMIT|ROBOT_|IK_SOLVER_TYPE|PLANNER_TYPE|DORA_MOVEIT_)'   # must print nothing
```

dora passes the shell's environment on to every node, so a variable left over from an earlier run (for example
`B601_FAKE_START`, or `B601_GRAVITY=0` in a fake flow) would change what the next flow does. Set such a variable
only on the command line of the one run that needs it. The rendered flows write every variable the manifest and
dora-moveit declare (`B601_BUS`, `B601_ENABLE`, `B601_GRIPPER`, `APP_SCALE`, `APP_ARRIVAL_TOLERANCE`, `APP_PROBE`,
the executor's tolerances and scales, ...) into the node's env, and those win over the shell's: change them with
`--set` when rendering, not by exporting them. The real and read flows also write `B601_HW_CONFIG`
(`config/b601_rs.hw.yaml`) and `B601_GRAVITY` (`"1"`), the node's own defaults, so the shell cannot change the
hardware config or turn the gravity feedforward off on the real arm.

`tools/urdf_to_description.py` regenerates the arm description (`tests/test_description.py` fails when the
committed one is out of date). Joint limits are the URDF's intersected with the vendor's software limits; the
core's forward kinematics is checked against MuJoCo's on the URDF.

### Core version

`pyproject.toml` installs dora-moveit (a dependency of the node) and dora-mujoco (the `dev` extra: the simulation
flow, L1 in simulation and L2) from [dora-rs/dora-moveit](https://github.com/dora-rs/dora-moveit) at commit
`442ff01450cb46327ac443fc915ea18f465f3e00` (master after PR #22, contract 1.2, PR #23, arm-exec/2, PR #24,
`arm_command`'s `max_pending` eviction of the oldest record whatever its kind, and PR #26, the settle stop after a
success; P10-P12c ran on `aaa8af1`, before PR #24, P12d on this commit). That commit has
everything this package uses: arm controller contract 1.2 with its source stamps (`SourceStamper`; the node reports
`contract: "1.2"`) and contract 1.1's end effector (`GripperCore`; `end_effector` in `arm_status` only with
`B601_GRIPPER=1`), port types 2.3, package manifest 1.2 and its renderer (`dora-moveit-render`; an app reads the arm's
streams with a queue of 100), arm_api 1.0 (the `builtin:arm_command` app and the `dora-moveit-arm` CLI) and arm-exec/2
(`builtin:arm_command` in managed mode), the conformance checks (`dora-moveit-check`, with `A9.source_stamps` and
`dora-moveit-check arm-exec`), and the L1 runner (`python -m dora_moveit.conformance.arm_l1.run`) with
`--end-effector gripper`, `--confirm-each`, its graceful stop of the adapter on Ctrl-C, SIGTERM or SIGHUP, and exactly
one SIGINT to `dora run` even when the runner itself is killed (see
[Residual risks](#residual-risks-and-operating-notes)). `dora-moveit-check` runs L1 (on the fake adapter only) with a
lossless probe; the runner's own `--lossless-probe` is off by default and refused together with `--confirm-each`: a
stalled probe could then hold the adapter's `send_output`, so it is never used on the real arm. To move to a newer
core, change the commit in both lines of `pyproject.toml` and in this section, run `pip install -e ".[dev]"` again,
and re-run the tests and the fake-arm checks before any real-arm step.

To try a dora-moveit checkout instead, install it over the pinned one
(`pip install -e <checkout>/dora_moveit -e <checkout>/dora-mujoco`). Each `render.json` and each `dora-moveit-check`
report records which core it ran with (version, commit and where the commit came from); the L1 runner's own
`report.json` does not.

## Running

In the prepared shell (see Setup):

```bash
# MuJoCo; drop MUJOCO_HEADLESS for the viewer
dora-moveit-render --package . --workspace build/ws --flow b601_rs_sim
MUJOCO_HEADLESS=1 dora run build/ws/flows/b601_rs_sim/b601_rs_sim.gen.yml --stop-after 90s
# the real node's code, on a fake arm
dora-moveit-render --package . --workspace build/ws --flow b601_rs_fake
dora run build/ws/flows/b601_rs_fake/b601_rs_fake.gen.yml --stop-after 90s
# the same, plus the stop / estop / release probe (its own workspace, so build/ws keeps the flow without it)
dora-moveit-render --package . --workspace build/ws-probe --flow b601_rs_fake --set APP_PROBE=1
dora run build/ws-probe/flows/b601_rs_fake/b601_rs_fake.gen.yml --stop-after 90s
```

**On the real arm (P3-P5, P8) start the flow with `tools/run_real.sh <flow>.gen.yml [dora run options]`
instead of `dora run`**: it runs `dora run` in its own session and passes it exactly one SIGINT however many the
terminal sends for one Ctrl-C press (see [Residual risks](#residual-risks-and-operating-notes)); `--log FILE` keeps
a copy of the output (do not pipe it into `tee`).

Every flow is rendered first, then run: `dora-moveit-render` (dora-moveit's `docs/RENDER.md`) builds
`<workspace>/flows/<flow>/<flow>.gen.yml` from this package's manifest and dora-moveit's own backbone, with absolute
paths (it runs from any directory) and `# render id: <16 hex digits>` on its first line (`render.json` next to it
records the dora-moveit and package commits). Render again after changing the manifest or updating dora-moveit;
`build/` is not in git. `--set NAME=VALUE` sets an app variable the manifest declares (`APP_SCALE`,
`APP_ARRIVAL_TOLERANCE`, `APP_PROBE`); anything else is refused.

Both run `apps/joint_moves.py`: home, three joint targets, home, through dora-moveit's `MoveGroup`, printing the
measured error of each. The executor reports a motion `succeeded` only after measured arrival within its
`ARRIVAL_TOLERANCE`; the app judges the arrival once more from `arm_joint_state`. Expected: `done: 5/5 reached`,
worst error under 0.01 rad. `APP_PROBE=1` then stops a motion mid-way, estops (a `go` must fail and the arm must
not move), releases and moves again, and prints one `[joint_moves] probe: PASS|FAIL ...` line. The probe releases
only its own estop: it runs only after `done: 5/5 reached` with the gate not latched (else `probe: NOT RUN (...)`),
and before its release it checks that the gate's latch reason and the adapter's estop reason are both `app_probe`
and the adapter reports no fault (else `probe: ABORTED (...)`, no release sent, the arm stays latched: a latch from
a hardware fault damps until the operator releases it).

Wiring of every flow: `trajectory_executor/setpoint_out -> arm_gate -> arm/joint_setpoint`, and the app's stop,
estop and release requests through the same gate; the arm's `arm_joint_state` and `arm_status` feed the gate, the
executor, the planning scene, the IK solver and the app. Nothing reaches the arm except through `arm_gate`.

### Commanding the arm through arm_api (fake arm and MuJoCo)

dora-moveit's `builtin:arm_command` app serves the arm command interface, arm_api 1.0 (dora-moveit's
`docs/ARM_API.md`), on two loopback UDP ports: the app port for programs (the `dora-moveit-arm` CLI, or
moveit-arm-dora-node, the SPEC node an Octos bridge talks to) and the operator port for the people at the robot (the
only port that can release an emergency stop). The app is not part of this package, so it is added when rendering;
a flow preset of this manifest can name only this package's apps:

```bash
# the fake arm with its gripper and a stand-in workspace box (below); for MuJoCo (no gripper): --adapter b601_rs_sim
# --name b601_rs_command_sim, and MUJOCO_HEADLESS=1 on dora run
dora-moveit-render --package . --package builtin:arm_command --workspace build/ws \
    --adapter b601_rs_fake --app arm_command --name b601_rs_command_fake \
    --set ARM_API_OPERATOR_PORT=19988 --set ARM_API_APP_PORT=19989 \
    --set ARM_COMMAND_WORKSPACE=0.15,-0.35,0.20,0.55,0.35,0.60
dora run build/ws/flows/b601_rs_command_fake/b601_rs_command_fake.gen.yml
#   (B601_FAKE_GRIPPER_OBJECT=0.4 dora run ...: an object in the fake gripper's way at opening 0.4)
# in another shell of the same venv
dora-moveit-arm --port 19989 capabilities                        # end_effector {"kind": "gripper"}, limits.workspace
dora-moveit-arm --port 19989 move_named ready --wait 30
dora-moveit-arm --port 19989 move_relative 0 0.05 0 --wait 30    # DX DY DZ (m), base frame: 5 cm left
dora-moveit-arm --port 19989 gripper_close --wait 10             # result reached, or blocked on an object
dora-moveit-arm --port 19989 gripper_open --wait 10
dora-moveit-arm --port 19989 gripper 0.5 --effort 0.3 --wait 10  # opening 0..1 (1 open); effort 0..1
dora-moveit-arm --port 19989 estop --reason test
dora-moveit-arm --port 19988 release                             # the operator port only
dora-moveit-arm --port 19989 move_named home --wait 30
```

The fake and MuJoCo flows use ports 19988 and 19989, so a program aimed at arm_api's default ports (9988 and 9989)
never reaches a simulated arm by mistake, nor a program meant for a simulated arm the real one.

**Start relative moves at `ready`, not at `home`.** At `home` (all joints 0: the arm folded, the tool level and
pointing forward, about 0.30 m forward and 0.22 m up in the base frame) joints 2 and 3 sit on their lower limits, so
a move down or back has no solution (`ik_limits`). `ready` (joints 0, 0.52, 0.36, 0.16, 0, 0: `home` moved 4 cm
forward and 8 cm up, the tool still level) has room for 5 cm in every direction; from it 10 cm left, right, up and
forward plan too, 10 cm down or back do not. arm_api refuses a single relative move longer than 0.10 m
(`step_too_long`). Base frame: +x forward, +y left, +z up. Each relative move starts from the measured pose, so a
long series drifts by a millimetre or two; `move_named ready` starts again from the pose itself.
`tests/test_description.py` checks `ready` with dora-moveit's IK: 5 cm in each of the six directions, the tool
orientation kept within 0.5°, no joint changing by more than 0.4 rad.

**The workspace box.** `ARM_COMMAND_WORKSPACE=xmin,ymin,zmin,xmax,ymax,zmax` (metres, base frame) is arm_api's box
for the tool point: every planned path is checked against it before anything is sent, and a path that leaves it
ends the motion `ABORTED` with reason `workspace`, the arm not moved (`capabilities` shows it as
`limits.workspace`; empty: no box). The box above is a stand-in for the fake arm: its floor, 0.20 m, sits just below
`home`'s tool height (0.218 m), so `home` and `ready` (0.298 m) are inside (tool heights by the description's
forward kinematics). It is not the real arm's: that one's, measured on the arm in bring-up P9.2, is in
[The command flow on the real arm](#the-command-flow-on-the-real-arm). A path is
planned before it is checked, so a move the IK cannot reach is refused for that first (`ik_limits`), whatever the
box says.

**The gripper through arm_api** (flows with a gripper: here `b601_rs_fake`). `gripper_open`, `gripper_close` and
`gripper POSITION [--effort E]` (the opening, 1 fully open, 0 closed; the effort 0..1, none: the node's default) go
through `arm_gate` to the node's `end_effector` input ([The gripper](#the-gripper)). A gripper motion ends
`SUCCEEDED` with `result` `reached` (within 0.02 of the target) or `blocked` (stopped on something short of it; the
node then holds it with a small squeeze); `ABORTED` with `failed` (the gripper failed, e.g. a fault) or
`refused:<reason>` (the node refused the command).
`stop` and `estop` end the gripper's motion too (`CANCELED`), and the gripper holds where it is, it never opens.
The arm and the gripper are separate resources: a gripper command while the arm moves is taken, a second gripper
command while one runs is refused `busy`, and during an estop every motion and gripper command is refused
`estop_active`. Without a gripper (MuJoCo) every gripper command is refused `no_end_effector`.

Results (2026-12-06, dora-moveit `20c51e6`, no hardware): on the fake arm and in MuJoCo, `home`, `ready`, then
5 cm out and back in each of the six directions and `home` again all ended `SUCCEEDED`, each move within 0.5 mm of
its target, the largest joint change 0.35 rad. Through moveit-arm-dora-node 0.2.0's SPEC verbs on the fake arm:
`home`, `ready`, 5 cm left, 10 cm right, 5 cm left, 5 cm up, 10 cm down, 5 cm up, a `dry_run` that does not move,
a 20 cm move refused (`step_too_long`), the gripper refused (`no_end_effector`: the fake adapter then declared no
gripper), `motion.stop` mid-move (the move ends canceled), `robot.estop` (the next move is refused) and the release
on the operator port.

Results with the gripper and the box (2026-12-07, dora-moveit `20c51e6`, this package at `51c3617` (node code), no
hardware; the fake command flow above with `B601_FAKE_GRIPPER_OBJECT=0.4`, render id `8c0301b87774737f`; one
`dora run`, 30 of 31 steps as expected, one of them an extra step):

| Step | Result |
|---|---|
| `capabilities` | `end_effector {"kind": "gripper"}`, resources `arm`, `gripper`; `limits.workspace` the box; ports 19988 / 19989 |
| `move_named ready`; `move_relative` 5 cm out and back along +x, -x, +y, -y, +z, -z | all 13 `SUCCEEDED`; each relative move within 0.37 mm of its target, the largest joint change 0.347 rad |
| `gripper_open`, `gripper_close`, `gripper_open` (object at 0.4) | `reached` (1.0); `blocked` at 0.400 (target 0); `reached` (1.0): the open after `blocked` lets go |
| `move_relative 0 0 -0.10` from `ready` | **not as expected**: `ABORTED` `ik_limits` (not executed), not `workspace`; the arm did not move (0.000000 rad). Why: see below the table |
| `move_joints 0 0 0 -0.3 0 0` from `ready` (an extra step: a joint move whose path leaves the box, see below) | `ABORTED` `workspace` (not executed); the arm did not move (0.000000 rad) |
| `stop` 0.4 s into `move_named home` | `CANCELED` (`user`); the arm then still, 0.375 rad short of `home` |
| `estop`; `move_named ready`; `release` on 19989; `release` on 19988 | gate latched; the move refused `estop_active`, the arm not moved; `not_allowed` (operator port only), still latched; `ok`, unlatched |
| `move_named home`, at once `move_named ready` | the second refused `busy` (the first's motion active); the first `SUCCEEDED` |
| moveit-arm-dora-node 0.2.0's runtime (as its `tests/test_sim_smoke.py`), `gripper.close`, `gripper.open` | both `ok`: `SUCCEEDED`, `blocked` and `reached` |
| the same runtime, no heartbeats during `move_to_named ready` (deadman 300 ms) | the move ends stopped: `motion canceled: heartbeat_timeout` (`CANCELED`), answered 0.45 s after the request |
| one SIGINT to `dora run` | exit 0; the node's last line `[b601_rs] motors disabled` |

Computed offline, not in the run's logs (dora-moveit's `ForwardKinematics` and `DLSIKSolver` on
`arms/b601_rs.arm.yaml`, as `tests/test_description.py` uses them): straight down from `ready` the IK solves 8 cm
(joint 3 then at 0.026 rad, its lower limit 0) but not 9 or 10 cm (`ik_limits`), so `move_relative 0 0 -0.10` ends
`ik_limits` before the box is checked; at joints `0 0 0 -0.3 0 0` the tool point is at z 0.132 m, below the stand-in
box's floor (0.20 m), so that joint move's path leaves the box.

### The command flow on the real arm

The same app on `b601_rs_real`, which **powers the motors, the gripper included** (since bring-up P9), with the
workspace box measured on the arm and arm_api's default ports, 9988 (operator) and 9989 (app): the real arm's, so a
program aimed at the default ports reaches this arm and no simulated one. Render it and check it at any time; run it
only as a bring-up step with its go (P11, P12b, under the rules of
[Bring-up on the real arm](#bring-up-on-the-real-arm)). P11 ran it on 2026-12-07 ([results](#p11-results-2026-12-07)):

```bash
dora-moveit-render --package . --package builtin:arm_command --workspace build/ws \
    --adapter b601_rs_real --app arm_command --name b601_rs_command_real \
    --set ARM_COMMAND_WORKSPACE=0.15,-0.25,0.032,0.50,0.25,0.50
F=build/ws/flows/b601_rs_command_real/b601_rs_command_real.gen.yml
grep -nE 'B601_(GRIPPER|BUS|ENABLE)|ARM_COMMAND_WORKSPACE|ARM_API_(APP|OPERATOR)_PORT|end_effector' $F
# expect: B601_BUS motorbridge, B601_ENABLE "1", B601_GRIPPER "1", the box above, ports 9988 / 9989, and the arm's
# input end_effector: arm_gate/end_effector
ss -uanp | grep -E ':(9988|9989)\b'      # must print nothing: no other program on the real arm's ports
tools/run_real.sh $F                     # only with a bring-up go; Ctrl-C once, then wait for motors disabled
# in another shell of the same venv: the commands of the fake flow above, on the default ports
dora-moveit-arm --port 9989 capabilities  # limits.workspace: the box; end_effector {"kind": "gripper"}
```

**The box**, `0.15,-0.25,0.032,0.50,0.25,0.50` (metres, base frame): the floor 0.032 m is the table, measured at
z +0.0017 m with the gripper tip on it (P9.2, `tools/read_state.py --fk`, 30 of 30 reads), plus 3 cm; forward
0.15-0.50 m, 0.25 m to each side, the ceiling 0.50 m. The rest pose (tool point z 0.213 m), `home` (0.218 m) and
`ready` (0.298 m) are inside it (the description's forward kinematics), and at the arm `ready` was checked clear of
the table and the mount by eye. The box bounds the tool point, the fingertip plane (the URDF's `gripper_end`), not
the gripper's body or the links: at `ready` the gripper's body reaches about 4 cm below the tool point. A move whose
planned path would take the fingertips within 3 cm of the table ends `ABORTED` `workspace` before anything is sent
to the arm. `tests/test_dataflows.py` renders this flow and checks the values the grep shows.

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
| in | `end_effector` | a gripper command from `arm_gate` (contract 1.1): `{"id": str, "position": 0..1 (1 open, 0 closed), "effort": 0..1 or null}`; only with `B601_GRIPPER=1`, otherwise ignored (one message). [The gripper](#the-gripper) |
| out | `arm_joint_state` | every control cycle: the measured positions by chain (`main`) and joint name; `velocity` is `null` (a RobStride motor's reported velocity is wrong in scale and sign) |
| out | `arm_status` | at once when it changes, otherwise every 0.1 s: `enabled`, `estop`, `stop`, `release`, `fault`; with the gripper also `end_effector`: `{"kind": "gripper", "position", "target", "id", "state": idle / moving / reached / blocked / failed, "fault"}` (a change of the measured `position` alone is sent with the next 0.1 s status, not at once) |

What it does:

- **Read only unless told.** The motors are powered only with `B601_ENABLE=1`. Without it the node reads and
  reports (`enabled: false`) and sends nothing to the motors.
- **Starts where the arm is.** It reads every joint before enabling (any joint missing: it does not enable), then
  holds that position. It never zeroes, homes or moves the arm on its own; it moves only toward setpoints. With
  the gripper, motor 7 too: it is held at its reading, even one outside 0..1 (jaws past a calibrated end), and
  moves only toward gripper commands. On the real bus a reading more than 0.15 outside 0..1 refuses the enable (no
  motor on): the config's `open_pos` / `closed_pos` no longer match the gripper, recalibrate in P9.
- **Follows setpoints within the description.** Each cycle the command moves toward the latest setpoint no faster
  than the description's joint velocity (1.0 rad/s joints 1-3, 1.5 rad/s joints 4-6) and with at most its
  acceleration (none in the description: full speed in 0.5 s), over the measured time since the last cycle. A
  setpoint with unknown names, a non-finite value or a value outside the description's limits is refused as a
  whole (`fault: setpoint_refused:<reason>`, not latched) and the arm holds. Every valid setpoint is followed, the
  first one after start or release too.
- **Setpoint expiry, `stop`, upstream lost.** When the latest setpoint is older than its `expires_in`, on `stop`,
  and when the source of `joint_setpoint` or `estop` ends: hold the measured position (`stop` is answered
  `issued`, then `confirmed` once the arm is still).
- **`estop` holds in place** (decision B1). The contract `estop` latches; the arm holds the position measured when
  it came, with kp as configured and gravity feedforward, and follows no setpoint until `release`. `release`
  holds where the arm is; it does not resume the earlier motion. The motors keep the command they held the
  estop with (P7 A6, 2026-12-03: stepping it to the reading moved the arm by its holding error, 0.0023 rad), if
  it is within 0.05 rad of the reading at the release, until the next setpoint, stop, estop, lost upstream or
  hardware fault. The release of a hardware fault holds at the reading.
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
  **None from enable until the first motion:** it ramps in over 0.3 s from the first tracked setpoint and stays
  on (holds after motion, stop and estop included) until the motors are disabled. At rest the hard stops and
  friction hold the arm; with the full feedforward from enable the resting arm rose 0.006-0.008 rad (P6 A1,
  2026-12-03: elbow off its stop, joint 4 too; the model over-estimates gravity at the rest pose), and the
  contract wants no motion at start. An arm enabled while lifted therefore sags under kp alone until the first
  motion (elbow about 0.05 rad): start from rest. `tools/hold.py` ramps it in at once (it holds a lifted arm).
- **On exit** (dora's STOP, or the node's inputs ending), **if nothing is latched** (no estop, no hardware fault),
  the node first **brings joints 2, 3 and 4 under power to rest**: joints 2 and 3 down onto their stops, joint 4
  (wrist pitch) to 0, where it hangs with the arm folded: `[b601_rs] lowering the arm onto its
  stops (joint2 +0.600, joint3 +0.640, 4.0 s)`, a straight line in joint space to the lower limit 0, minimum-jerk,
  **at most 0.3 rad/s**, at most 6 s with the settling (`exit_lower_*` in the hardware config). A motion in
  progress is stopped first (the command stops where it is, as for a contract stop: no overshoot, no coming back);
  joints 1, 5 and 6 then hold there, joints 2 and 3 never go up, and joint 4 starts from where it is. A lift of more than 0.8 rad (P8 at full scale,
  a Ctrl-C mid-move) is lowered 0.8 rad only (`..., only 0.80 rad of it: the arm stays lifted`) and then left
  damping, lifted. The lowering stops at once, and the arm is damped, on a hardware fault, on a bus error, and when
  the arm does not follow (any joint 0.08 rad from its command for 0.2 s: **something, or a hand, is under it**):
  `WARNING: lowering on exit stopped: ...`. **Hands off the arm while `lowering the arm onto its stops` is
  shown: it pushes down under power.** The event loop has ended, so the software estop does nothing during the
  exit; the 48 V switch does, and cutting it while the arm is up drops the arm from there. There is no lowering
  after an estop or a hardware fault (the arm may be blocked, or the control is not to be trusted), nor when the
  node left its loop by an error. Then the node damps the arm (kp 0) until it is still (every
  joint within 0.005 rad for 0.5 s), and **disables the motors only if joints 2, 3 and 4 are at rest** (joint 4 within 0.05 rad of 0; joints 2/3 at most
  0.05 rad above their lower limit), printing `[b601_rs] motors disabled`. **Still is not at rest:** in P7 A3
  (2026-12-03, before the lowering existed) friction held the damped arm at shoulder 0.60 / elbow 0.64, it counted
  as still, the disable removed the damping and **the arm dropped**. Now a still arm that is not at rest is left
  damping: `[b601_rs] WARNING: arm still but not at rest on its stops (joint2 ..., joint3 ...); motors left
  damping (kp 0), not disabled`, last line `[b601_rs] WARNING: arm not at rest on its stops: motors left damping
  (kp 0), not disabled — support the arm, lower it onto its stops, then cut the 48 V`
  (lower it by hand: joints 2 and 3 onto their stops, and turn the wrist pitch, joint 4, down to about 0). **If the arm is still
  sinking after 8 s** (or no feedback came during them) **the motors are not disabled**: they are left with the
  damp frame (a RobStride motor keeps executing its last MIT frame, so it keeps braking; disabling would drop the
  arm), and the node prints `[b601_rs] WARNING: arm still sinking after 8 s; motors left damping (kp 0) — support
  the arm and cut the 48 V once it rests`, then as its last line `[b601_rs] WARNING: motors left damping (kp 0),
  not disabled: support the arm and cut the 48 V once it rests`. **A bus error while damping** (sending the damp
  frame or reading fails, e.g. ENOBUFS on gs_usb, or the CAN interface is down) is reported once
  (`[b601_rs] WARNING: bus error while damping on exit: ...`); damping goes on and stillness counts again only
  from error-free readings. Still afterwards: disabled as usual. Not still within the 8 s, or the bus still failing:
  **never disabled** (a bus that failed once may carry the disable and drop a lifted arm; a dead one carries
  neither): the damp frame is sent once more and the last line is `[b601_rs] WARNING: damping on exit failed (bus
  error): motors not disabled, left on the last frame that reached them — support the arm and cut the 48 V once it
  rests`. The other last lines: `[b601_rs] read only: the motors were never enabled`, and `[b601_rs] WARNING: the
  disable did not reach the motors: they may still be enabled (cut the 48 V)` (the arm was still, but the
  disable failed). The exit lines cannot raise (a broken pipe after `dora run` died drops them). With the gripper,
  motor 7 holds where it is through all of this and is disabled with the arm, only at rest, and the left-damping
  lines say `joints left damping (kp 0), gripper holding` (or `gripper damping`): see [The gripper](#the-gripper).

Environment of the node:

| Variable | |
|---|---|
| `B601_ENABLE` | `"1"` powers the motors; anything else reads only (default) |
| `B601_BUS` | `motorbridge` (default, the real arm) or `fake` (an ideal arm, no hardware) |
| `B601_FAKE_START` | fake arm only (ignored with a warning otherwise): its start pose, 6 comma-separated angles in rad (default: `home`, all zeros), e.g. `0,-0.022,-0.022,0,0,0` |
| `B601_HW_CONFIG` | hardware config (default `config/b601_rs.hw.yaml`; the real and read flows write the default) |
| `B601_GRAVITY` | `"0"`: no gravity feedforward (the real and read flows write `"1"`, the default) |
| `B601_GRIPPER` | `"1"`: drive the gripper (motor 7, the hardware config's `gripper` section); on the real bus only once the config says `calibrated: true` (P9), else the node refuses to start, and only with motor 7 reading within 0.15 of 0..1 at the enable, else no motor is enabled; anything else: no gripper (default). Pinned by every flow: `"1"` on the fake arm and (since bring-up P9) the real one, `"0"` on the read flow (motors off) |
| `B601_FAKE_GRIPPER_OBJECT` | fake gripper only (ignored with a warning otherwise): an opening in (0, 1) where an object stops the gripper closing, e.g. `0.4` (default: none; the fake gripper starts fully open). Not written by any flow: set it on the `dora run` line |
| `ROBOT_DESCRIPTION` | arm description (default `arms/b601_rs.arm.yaml`) |
| `ARM_TRUTH_LOG` | optional: the measured positions of every cycle (with the gripper its opening too), for dora-moveit's L1 checks |

## The gripper

Motor 7 (a RobStride RS00, CAN ID 0x07) closes the gripper. With `B601_GRIPPER=1` the node drives it as the
contract's end effector (arm controller contract 1.1, `kind: gripper`): it reads it with the joints, holds it from
enable on, takes commands on `end_effector` and reports it in `arm_status.end_effector`. dora-moveit's `GripperCore`
decides (it refuses a malformed command, one out of range or one sent while the estop is latched:
`end_effector_refused:<reason>`); the node carries it out on the motor. **On the fake arm, and on the real
arm since bring-up [P9](#p9-p12-the-gripper-and-the-command-flow-on-the-real-arm) calibrated it** (2026-12-07): the
real flows pin `B601_GRIPPER: "1"`, the read flow `"0"`; the node refuses `B601_GRIPPER=1` on the real bus while a
config says `calibrated: false`.
Once it is calibrated, the node still refuses to enable on the real bus when motor 7 reads more than 0.15 outside
0..1 (`GRIPPER_START_TOL`): the calibration does not match the gripper, and a hold at the reported (clipped)
opening would move the jaws there in one frame. No motor is enabled, and the error gives the reading and the config's ends and says to
recalibrate in P9 (`tools/read_state.py --gripper`, motors off). The fake bus has no such check.

- **Opening 0..1.** `position` is the opening, 1 fully open, 0 closed, mapped linearly onto the motor between the
  config's `open_pos` and `closed_pos` (motor rad; +5.9112 and -0.0169, measured in P9.1: a stroke of 5.928 rad).
  `arm_status.end_effector.position` is the measured opening, `target` the command's, `state` `idle`, `moving`,
  `reached` (within 0.02 of the target), `blocked` (the opening moved less than 0.005 for 0.3 s short of the target:
  something is in the way) or `failed` (ended by a stop, an estop, a fault or a refusal; `fault` says why).
- **Effort 0..1** (`null`: `default_effort`, 0.5) sets the stiffness: kp from `kp_min` 0.8 at effort 0 to `kp_max`
  2.0 at effort 1 (kd 0.2; tuned on the real gripper in P9.3). The command moves toward the target at most 0.8
  opening per second (`max_speed`; a full close takes about 1.25 s) and never leads the measured opening by more than
  0.2 (`max_lead`). The lowest effort that passed on the real gripper with these gains is 0.5, the default; at
  effort 0 the jaws may stop on their static friction short of the target (`blocked`), as they did at a lower kp.
- **Force bounds** (motor torque, from kp x opening x the 5.928 rad stroke): while closing on an object the force
  is bounded by kp x `max_lead`: 2.37 Nm at effort 1 (below the 3 Nm bound set in P9 for the RS00), 1.66 Nm at the
  default effort, 0.95 Nm at effort 0. After `blocked` the node holds a small squeeze, 0.05 (`squeeze`) past the
  measured contact toward the target and never past the target: 0.41 Nm at the default effort, 0.59 Nm at effort 1.
- **A new command after `blocked`** (for example `gripper_open` to let go) starts from the measured opening, not
  from the squeezed command, so the gripper opens at once. A command refused while the gripper is not moving (a
  malformed one, or any one during an estop) keeps the hold it had: what it holds is not let go.
- **`stop` and `estop` hold, never open.** A stop or an estop (and the end of the `joint_setpoint` or `estop`
  source) ends a gripper motion `failed` and the gripper holds where it is measured then; a gripper command never
  clears a stop or an estop. A hold is fixed (at the target after `reached`, at the squeeze after `blocked`, at the
  measured opening after a stop, an estop or an arm fault): it resists an outside push. **Jaws pushed by hand more
  than 0.3 away from their hold (`max_tracking_error`; for example pried open) for about 0.5 s (25 reads) are a
  fault, `tracking_error:gripper`, and by rule 2 below the whole arm damps** (keep this in mind at the arm in P9:
  open the jaws with a command, not by hand, while the motors are on).

The fault and exit rules:

1. **A fault of joints 1-6** (`link_lost`, `over_temperature:<joint>`, `tracking_error:<joint>`): the arm damps and
   sinks as without a gripper; the gripper keeps holding its position (it does not open), and its motion ends
   `failed` (`estop`).
2. **A fault of the gripper itself** (`link_lost`, `over_temperature:gripper` above 70 C, `tracking_error:gripper`):
   the whole arm latches an estop with that reason and damps, and the gripper damps too (kp 0), **so what it holds
   can fall**. The node's fault line names the gripper (`... fault=over_temperature:gripper ... gripper_temp_c=...`).
   A gripper `link_lost` shows as `fault=link_lost`, like the arm's: the detail at the end of the fault line says
   whose, `(no feedback from gripper)` or `(no fresh feedback from gripper for 5 reads)` for the gripper, the
   joints' names for the arm (both, joined by `;`, when both were lost in one read). Only `release` clears it; a
   release while the gripper's fault is still read latches again at once.
3. **After `blocked` the holding force is lowered** to the squeeze above, so the stall current stays low and the
   motor does not heat toward the 70 C fault.
4. **At exit the gripper is disabled only after the arm is at rest**, with the joints: a held object is let go at the
   rest pose. **Take the object out of the gripper before stopping the flow.** If the exit cannot bring the arm to
   rest, the gripper is left enabled, holding (damping after its own fault; see [Known limits](#known-limits)).

`B601_FAKE_GRIPPER_OBJECT=<opening>` puts an object in the fake gripper's way: a close stops there and ends
`blocked`, an open is not hindered. The fake gripper starts fully open.

## L1 conformance

dora-moveit's L1 checks (its `docs/CONFORMANCE_L1.md`) run the node in a dataflow next to a probe and
judge what it reports against the measured positions. From the repository root, in the prepared shell (see
Setup):

```bash
L1="python -m dora_moveit.conformance.arm_l1.run"
# fake arm (no hardware; B601_ENABLE=1 powers only the fake arm's motors)
$L1 --adapter nodes/b601_rs.py --mode setpoint --description arms/b601_rs.arm.yaml --work build/l1-fake \
    --env B601_BUS=fake --env B601_ENABLE=1
# fake arm starting at the real arm's rest reading, on the hard stops
$L1 --adapter nodes/b601_rs.py --mode setpoint --description arms/b601_rs.arm.yaml --work build/l1-fake-hardstop \
    --env B601_BUS=fake --env B601_ENABLE=1 --env B601_FAKE_START=0,-0.022,-0.022,0,0,0
# fake arm with its gripper: also the end-effector checks E1-E4
$L1 --adapter nodes/b601_rs.py --mode setpoint --description arms/b601_rs.arm.yaml --work build/l1-fake-gripper \
    --env B601_BUS=fake --env B601_ENABLE=1 --env B601_GRIPPER=1 --end-effector gripper
# the same with an object in the gripper's way at opening 0.4 (E1's close then ends blocked)
$L1 --adapter nodes/b601_rs.py --mode setpoint --description arms/b601_rs.arm.yaml --work build/l1-fake-object \
    --env B601_BUS=fake --env B601_ENABLE=1 --env B601_GRIPPER=1 --env B601_FAKE_GRIPPER_OBJECT=0.4 \
    --end-effector gripper
# simulation (dora-mujoco in contract mode on build/b601_rs.xml): checks the description and the model
MUJOCO_HEADLESS=1 $L1 --adapter "python -m dora_mujoco.main" --mode setpoint --description arms/b601_rs.arm.yaml \
    --work build/l1-sim --env MODEL_NAME=$PWD/build/b601_rs.xml --env SIM_INITIAL_POSE=home
```

Each takes about a minute (eight `dora run`s, one per scenario; twelve with `--end-effector gripper`, whose four
gripper scenarios `ee_move`, `ee_estop`, `ee_bad`, `ee_stop` feed E1-E4). The runner prints one line per check and
`level: L1 PASS|FAIL`; the report is `<work>/report.json`, and each scenario's dora output (the node's lines
included) is in `<work>/<scenario>/dora.log`, not on the terminal.

Results (2026-12-03, this package at 7633a35, default tolerances; dora-moveit 302acb1, the fake arm from the hard
stops again on d484024):

| Run | Level | Notes |
|---|---|---|
| fake arm from `home` | **L1 PASS** | every check PASS (`A3.traj_arrival` SKIP: trajectory mode only); A4 moved 0.25 rad toward the step before the expiry stopped it; A7 refused as `setpoint_refused:limits` |
| fake arm from the hard stops | **L1 PASS** (302acb1 and d484024) | as above; A7 "started past a limit (joint2 -0.0220, joint3 -0.0220), judged beyond that reading" (d484024 excuses at most 0.05 rad past a limit) |
| simulation | **L1 PASS** | every check PASS (`A3.traj_arrival` SKIP); `A2.velocity_honest` judged dora-mujoco's reported velocities (893 moving samples within 0.5-2 x truth); A4 moved 0.24 rad toward the step; stop and estop confirmed after 0.03 s |

Also from the hard stops, the fake dataflow with the probe (then hand-written: `APP_PROBE=1
B601_FAKE_START=0,-0.022,-0.022,0,0,0 dora run b601_rs_fake.yml --stop-after 90s`; now render it with
`--set APP_PROBE=1` as in [Running](#running) and run it with `B601_FAKE_START=...` on the command line):
`done: 5/5 reached, worst error 0.0000 rad`,
`probe: PASS`, `back home True`, `motors disabled`.

History: with dora-moveit 7cb5778 the same three runs gave fake PASS, simulation PASS and, from the hard stops,
FAIL on `A7.limits_refused` alone (that A7 counted the rest reading below the limit as a violation), and the fake
dataflow from the hard stops reached 0/5 (`waypoint_out_of_limits`). dora-moveit fixed both (9142b93, 0395f3e).

With the gripper (2026-12-07, dora-moveit `20c51e6`, no hardware; the node code committed as `943f3f9`, the
runner's report records no commit):

| Run | Level | Notes |
|---|---|---|
| fake arm with its gripper (`--end-effector gripper`) | **L1 PASS** | every A check as above; E1 open `reached` at +0.02 s, close `reached` at +1.00 s (truth 0.020, target 0); E2 the close ended `failed` (`estop`), never opened after it (0.880 then, highest after 0.860), a command during the estop refused `estop_latched`; E3 five malformed commands refused (e.g. `out_of_range`, `not_finite`), the gripper did not move; E4 the close ended `failed` (`stopped`), never opened after it |
| the same, object at 0.4 | **L1 PASS** | as above, but E1's close `blocked` at +0.94 s at 0.400 |
| fake arm without `B601_GRIPPER` | **L1 PASS** | as before; E1-E4 SKIP (no end effector declared) |

### Conformance check, L0-L2 (manifest 1.1)

dora-moveit's `dora-moveit-check check` (its `docs/CONFORMANCE.md`) checks the package as declared in the manifest:
L0 static (manifest, description, adapters, apps, every flow rendered and its safety wiring, ports, the pinned
`B601_BUS` / `B601_ENABLE` / `B601_GRIPPER` written into every flow), L1 as above on the manifest's `kind: fake`
adapter (`b601_rs_fake`: `B601_BUS=fake`; it declares the gripper, so E1-E4 run too), L2 end to end in MuJoCo on
the `kind: sim` adapter (`b601_rs_sim`) with dora-moveit's own L2 app. It runs neither real flow. Needs
`build/b601_rs.xml` (Setup).

```bash
CHECK="dora-moveit-check check --package . --arm b601_rs --workspace build/ws"
MUJOCO_HEADLESS=1 $CHECK --level 2 --work build/conformance/default
# L1 with the real arm's arrival tolerance (the real adapter's `tolerances`; the judges use only --set)
$CHECK --level 1 --set arrival_tolerance=0.04 --work build/conformance/l1-0.04
```

Results (2026-12-04, dora 1.1.0, no hardware). The table is from this package at `2a6f3a3`, dora-moveit `dd41976`;
re-run at this package `bd9fde2`, dora-moveit `95d2aab` (both A3 fix waves; in master since PR #9 `c3190f6`) with
defaults, `--level 2`: **L2** again, every L0, L1 and L2 check as in the first row (L2: stop confirmed in 0.04 s,
then 0.0001 rad; dataflow exit 0).

| Run | Level | Notes |
|---|---|---|
| defaults, `--level 2` | **L2** | L0: all nine PASS (`static.core_untouched` PASS over the whole run). L1 on `b601_rs_fake`: **L1 PASS** (contract defaults, arrival 0.02): every check PASS, `A3.traj_arrival` SKIP (trajectory mode only). L2 on `b601_rs_sim`: all six PASS (no `--set`): boot still 0.0000 rad; home, safe and an offset reached within 0.0000 rad; stop confirmed in 0.04 s, then 0.0001 rad; estop refuses `go()`; release; dataflow exit 0, 18 s. Render ids: `b601_rs_real` e0b22428203b4d72, `b601_rs_real_full` e9839dcdbe772452, `b601_rs_fake` 927a5fc9bf19821b, `b601_rs_sim` 2226315f189f0731, `b601_rs_read` bd354a037963517f, `l2_b601_rs` 925969ddd6757934 |
| `--set arrival_tolerance=0.04`, `--level 1` | **L1** | **L1 PASS (overridden: arrival_tolerance=0.04)**: every check PASS (`A3.follow` and `A6.release_explicit` judged at 0.04), `A3.traj_arrival` SKIP; L0 as above (the fake and sim renders take the 0.04: `b601_rs_fake` 68490f8cfb5dbcfb, `b601_rs_sim` 432b3721eaa58de8) |

Re-run 2026-12-05 with dora-moveit installed from git at `8af0f50` (no checkout; the report records
`core_commit_source: direct_url`), dora 1.1.0, no hardware. Defaults, `--level 2`: **L2**, every L0, L1 and L2 check
as in the first row (`static.core_untouched` PASS on the installed core; L2 stop confirmed in 0.04 s, then
0.0001 rad; dataflow exit 0, 15 s). `--set arrival_tolerance=0.04`, `--level 1`: **L1 PASS (overridden:
arrival_tolerance=0.04)**. The fake arm from the hard stops (`$L1` as in [L1 conformance](#l1-conformance), with
`--env B601_FAKE_START=0,-0.022,-0.022,0,0,0`): **L1 PASS**, A7 judged beyond the rest reading as before.

Re-run 2026-12-06 with dora-moveit installed from git at `20c51e6` (`core_commit_source: direct_url`), dora 1.1.0, no
hardware. Defaults, `--level 2`: **L2**, every L0, L1 and L2 check as in the first row; the four gripper checks
`E1`-`E4` SKIP (the node declares no end effector); L2 stop confirmed in 0.04 s, then 0.0001 rad; dataflow exit 0,
15 s. `--set arrival_tolerance=0.04`, `--level 1`: **L1 PASS (overridden: arrival_tolerance=0.04)**. The fake arm
from the hard stops was not re-run on this core.

Re-run 2026-12-07 with manifest 1.2 (dora-moveit `20c51e6`, no hardware; run on the manifest 1.2 change before its
commit `51c3617`, so the report records the parent `58add04`), defaults, `--level 2`: **L2**. L0 all nine PASS
(manifest 1.2; four adapters; 18 pinned variables written in the five flows; `static.core_untouched` PASS). L1 on
`b601_rs_fake`, now with its gripper: **L1 PASS**, every A check as in the first row and E1-E4 PASS (E1's close
`reached` at +1.02 s). L2 on `b601_rs_sim`: all six PASS (stop confirmed in 0.04 s, then 0.0001 rad; dataflow exit
0, 19 s).

Re-run 2026-12-07 with contract 1.2 and the gripper (dora-moveit installed from git at `aaa8af1`,
`core_commit_source: direct_url`; node code `4882c23`, run on the pin change before its commit), dora 1.1.0, no
hardware, every command inside a network namespace with loopback only, `B601_BUS=fake`. Defaults, `--level 2`:
**L2**. L0 all nine PASS (manifest 1.2, requires contract >=1.2 and port types >=2.3 satisfied; 18 pinned variables
written in the five flows; `static.core_untouched` PASS). L1 on `b601_rs_fake` with its gripper: **L1 PASS**, every A
check as in the first row, E1-E4 PASS (E1's close `reached` at +1.02 s) and `A9.source_stamps` PASS (12 scenarios:
1227 `arm_joint_state` and 254 `arm_status` stamped, `seq` +1, stamps never backwards, one source instance, this
host's boot id). L2 on `b601_rs_sim`: all six PASS (reach includes `ready`, largest error 0.0000 rad; stop confirmed in
0.04 s, then 0.0000 rad; dataflow exit 0). `dora-moveit-check arm-exec --port 19990 --operator-port 19988
--health-ttl-ns 1000000000 --lease-ttl-ns 2000000000` (adapter `b601_rs_fake`): 14/14 PASS, `dora run` ended by one
interrupt, exit 0, no traceback.

Re-run 2026-12-08 with dora-moveit installed from git at `bb1b6e5` (`core_commit_source: direct_url`; node code
`0da6fb5`, run on the pin change before its commit), dora 1.1.0, no hardware, every command inside a network
namespace with loopback only, `B601_BUS=fake`. Defaults, `--level 2`: **L2**, every L0, L1 and L2 check as on
`aaa8af1` (L1 on `b601_rs_fake` with its gripper: E1-E4 and `A9.source_stamps` PASS, 1238 `arm_joint_state` and
256 `arm_status` stamped; L2 stop confirmed in 0.04 s, then 0.0000 rad; dataflow exit 0). `dora-moveit-check
arm-exec`, the same arguments: 14/14 PASS (`plan_only` and `move_measured` on `ready`, the gripper's close measured
from a stamped `arm_status`), no traceback. The unit tests: 487 passed.

Re-run 2026-12-08 with dora-moveit installed from git at `442ff01` (`core_commit_source: direct_url`; node code
`0da6fb5`, unchanged since; run on the pin change before its commit), dora 1.1.0, no hardware, every command inside a
network namespace with loopback only, `B601_BUS=fake`. Defaults, `--level 2`: **L2**, every L0, L1 and L2 check as
before (L1 on `b601_rs_fake` with its gripper: E1-E4 and `A9.source_stamps` PASS, 1238 `arm_joint_state` and 258
`arm_status` stamped; L2 reach includes `ready`, largest error 0.0000 rad; stop confirmed in 0.04 s, then 0.0001 rad;
dataflow exit 0). `dora-moveit-check arm-exec`, the same arguments: 15/15 PASS (the core now has 15 steps:
`settle_after_success` retires the executed `ready` move and reads positive evidence after its settle stop, with no
revoke). The unit tests: 487 passed (with `REBOT_VENDOR` set; without it 480 pass and the 7 that need the vendor URDF
skip). `build/b601_rs.xml` was built with `tools/build_sim.py` first (git-ignored; byte-identical to the main
checkout's).

Render ids depend on the absolute paths and the interpreter of the machine that renders, so they identify these
runs, not a flow in general (`render.json` next to each `.gen.yml`).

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
- **Exit takes at most 8 s, and may end with the motors left damping.** On exit the node lowers the arm onto
  its stops (nothing latched, at most 6 s), damps until still (8 s in all, at least 2 s of damping) and disables
  only at rest (joints 2, 3 and 4: in the P7 A3 rerun joint 4, held at 0.57 by friction while damped, swung down
  to 0.01 after the disable; joints 5 and 6 stayed). An arm not at rest (after an estop, a hardware fault, a lowering that stopped), still sinking, or
  a bus error during the damping, leaves the motors damping (or on their last frame), not disabled (see The node):
  support the arm, lower it onto its stops by hand, and cut the 48 V.
- **Ctrl-C under `tools/run_real.sh`** (the real-arm dataflows; SIGTERM and SIGHUP take the same path): press
  Ctrl-C once and wait, at most 10 s, for `[b601_rs] motors disabled`. The script forwards the first signal to
  `dora run` as one SIGINT and prints and ignores every later one (`[run_real] SIGINT #2 ignored ...`); it never
  escalates. Some terminals send one press as several SIGINTs about 0.2 s apart (seen 2026-12-04, see
  [Rendered flows on the real arm](#rendered-flows-on-the-real-arm-2026-12-04)): under plain `dora run` that is a
  second Ctrl-C.
- **Ctrl-C under plain `dora run`**: press Ctrl-C **once** and wait, at most 10 s, for
  `[b601_rs] motors disabled` (or the left-damping warning). dora sends SIGTERM 10 s after its STOP and SIGKILL 5 s
  later. **A second Ctrl-C kills the node at once**: if it was lowering the arm, the motors keep the last lowering
  frame (enabled, kp, holding there); if it was damping, the motors keep the damp frame (enabled,
  kp 0); if the arm was moving, the motors stay enabled holding or tracking the last command, with no temperature,
  feedback or tracking supervision, until the 48 V is cut.
- **Ctrl-C under the L1 runner** (`$L1`; SIGTERM and SIGHUP take the same path): press Ctrl-C once. The runner
  sends `dora run` one SIGINT (the node exits as always: lower, damp, disable only at rest), waits up to 15 s, starts no
  further scenario, writes no report and exits with code 130 (`interrupted: no further scenario started, no report
  written`). Further Ctrl-C presses are ignored while it waits; after 15 s it terminates `dora run`. The runner
  starts `dora run` behind a small guard process that passes on exactly one SIGINT, so a runner that is itself
  killed (`kill -9`, the out-of-memory killer) also gives `dora run` one SIGINT and the node its normal exit (before
  that guard, such a kill could deliver two). If anything looks wrong, the 48 V switch is the stop, not the keyboard.
- **What Ctrl-C does when** (dora 1.1, measured on the fake bus, 2026-12-03, before the exit lowering existed: the
  lowering adds up to 6 s before the damping, within the same 8 s). dora counts only the SIGINTs that
  `dora run` itself receives; the end of a scenario (`--stop-after`, or `--exit-when-nodes-finish` when the probe
  finishes) is a STOP but not a Ctrl-C. Every node runs in its own process group (pgid = its pid), so a terminal's
  Ctrl-C reaches `dora run` only, never the node directly.

  | When | What happens |
  |---|---|
  | `dora run` (P5, P8), the app finished, the arm holding; Ctrl-C once | dora: `received ctrlc signal -> stopping all dataflows`; the node damps, `motors disabled` 0.5 s later (arm at rest); `dora run` exits 0 |
  | `dora run`, a second Ctrl-C | `received second ctrlc signal -> exit immediately`: the node is killed wherever it is (see above) |
  | `tools/run_real.sh`, one press sent as three SIGINTs 0.25 s apart (fake bus, 2026-12-04) | `dora run` gets one SIGINT: `received ctrlc signal`, `motors disabled`, exit 0; the script prints `SIGINT #2 ignored`, `SIGINT #3 ignored` |
  | L1 runner, Ctrl-C during the exit damping after a scenario ended (0.05 s and 1 s into it) | the runner forwards one SIGINT; dora logs the *first* Ctrl-C line, the damping runs to its end (all 8 s on an arm still sinking, then the left-damping warnings), the node exits normally, the runner exits 130, no report |
  | L1 runner, Ctrl-C while a scenario runs, its `--stop-after` then due during the damping (A8) | the same: the later STOP does not count as a second Ctrl-C, the damping is not cut short |
  | L1 runner, more Ctrl-C presses | ignored by the runner; `dora run` still has had one SIGINT only |
  | L1 runner killed with `kill -9` while a scenario runs (fake bus, 2026-12-05, with the exit lowering) | `dora run` gets one SIGINT from the guard: one `received ctrlc signal` line, no second; the node lowers the arm (3.2 s) and disables the motors; every process has ended within 4 s |

  So under the L1 runner one Ctrl-C at any moment, the post-scenario damping included, never cuts the exit damping
  short, and neither does killing the runner. Under plain `dora run` only the second Ctrl-C does;
  `tools/run_real.sh` gives the same one-SIGINT guarantee as the L1 runner for the dataflows.
- **Clean shell.** dora passes the shell's environment to every node (see Setup): a variable left in the shell
  that a flow does not write changes what it does (the check pattern covers every variable this package and
  dora-moveit's nodes in these flows read, other than dora's own). Run the check command of Setup before every
  real-arm step. The rendered flows write the ones the manifest and dora-moveit declare: `B601_BUS`,
  `B601_ENABLE` and `B601_GRIPPER` on every B601 adapter (`b601_rs_read` writes `B601_ENABLE: "0"`, so an exported
  `B601_ENABLE=1` cannot power the motors there; the read flow writes `B601_GRIPPER: "0"`, the real ones `"1"`),
  `B601_HW_CONFIG` and `B601_GRAVITY` on the real and read adapters, the app's variables and the executor's
  tolerances and scales. Variables no flow writes (`ARM_TRUTH_LOG`, `B601_FAKE_START`, `B601_FAKE_GRIPPER_OBJECT`,
  ...) still pass from the shell.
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
- Start every powered step with joints 2 and 3 resting on their hard stops (about -0.022) and joint 4 within
  0.05 rad of 0 (where it hangs; the exit turns it to 0 under power otherwise, even in P6 and A7). Joint 1 and the wrist
  (joints 4-6) may be wherever the previous step left them (see P7). Run every command in the prepared shell (see
  Setup; the check command prints nothing), from the repository root.
- **Cut the 48 V at once** on:
  - motion larger than described for the step: a joint travelling clearly more than the magnitudes in the P7
    table, or any motion in P5, P6 or A7;
  - a joint heading into a hard stop, the table, a cable or a person;
  - the arm falling (dropping fast, not the slow damped sink of about 0.1 rad/s, nor the powered lowering of at
    most 0.3 rad/s that follows `lowering the arm onto its stops`);
  - a burning smell, grinding or a new loud noise;
  - a `fault=link_lost`, `fault=over_temperature:...` or `fault=tracking_error:...` line, an `ERROR` line,
    `WARNING: the disable did not reach the motors`, or a Python `Traceback`;
  - `WARNING: no feedback for the 8 s of damping on exit`: the CAN link was lost during the exit damping, and this
    line is the only sign of it (no `fault=` line follows; the node has stopped). Nothing is known about the arm;
  - `WARNING: interrupted while damping on exit` (it comes with the `ERROR: closing the arm failed` line);
  - `WARNING: bus error while damping on exit` (the CAN bus failed; if the arm came to rest afterwards the node
    still ends with `motors disabled`) or `WARNING: damping on exit failed (bus error)` (the motors were not
    disabled and may hold their last frame: damp, or hold/track if no damp frame got through). **Support the arm,
    cut the 48 V once it rests**, and stop the run;
  - a node or `dora run` that does not end within 15 s of Ctrl-C, or a second Ctrl-C pressed while the arm was
    lifted or moving.

  **The direction alone is not a reason**: in L1, joint 1 and the wrist move toward the middle of their range from
  wherever they start, which can be either way (see P7).
- **Not a cut-at-once: `arm still sinking after 8 s`** (after a lowering the damping is shorter, the line then
  says `after 2 s` or so: the same case). The node prints `[b601_rs] WARNING: arm still sinking after 8 s;
  motors left damping (kp 0) — support the arm and cut the 48 V once it rests` and then `[b601_rs] WARNING: motors
  left damping (kp 0), not disabled: support the arm and cut the 48 V once it rests`. The motors are still on,
  braking the slow sink. Support the arm (or let it settle onto its stops), cut the 48 V once it rests, switch the
  48 V on again, and only then go on (the next run or Enter). If the next start reports no feedback, bring `can0`
  up again.
- **Not a cut-at-once: `WARNING: lowering on exit stopped: ...` / `lowering on exit ended with the arm not at
  rest`.** The arm is still up; the node now damps it. **Do not cut the 48 V yet** (that drops it): support the
  arm, lower it onto its stops by hand, then cut the 48 V (if the damping brought it to rest the node ends with
  `motors disabled` instead). Then find out why (`the arm does not follow`: something under it). Stop the run.
- **Not a cut-at-once: `arm still but not at rest` / `arm not at rest on its stops`** after a run that ended
  latched (A6 `estop_bad` ends with the estop latched; an app that ends estopped; a lift over 0.8 rad): there is no lowering after an
  estop, so the damped arm stays lifted (friction) or sinks slowly. The motors are on, damping. **Support the arm,
  lower it onto its stops by hand, cut the 48 V**, switch it on again, and only then go on. Never expect the
  disable to happen with the arm lifted.

The CAN adapter (gs_usb / candleLight) at 1 Mbit/s, the RobStride default:

```bash
sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
```

P1-P4 ran on 2026-12-02. The P1 and P2 tools use the hardware layer directly and still work as written (`hold.py`
now also leaves an arm that is still sinking after 8 s damping, like the node). P3 and P4 ran on the node before
the contract (ports `joint_commands` / `joint_positions`); their dataflows now run the contract node. Of the two,
only `b601_rs_real_full` (P4's) is run again, in P8. The commands render the flow, then run it (see
[Running](#running)); P1-P8 ran the hand-written flows this package had then, which render the same
([`docs/render-comparison.md`](docs/render-comparison.md)).

| Step | Powers motors | Command | Pass when | Result |
|---|---|---|---|---|
| P1 read | no | `python tools/read_state.py --seconds 60`, then `python tools/pose_check.py` | All six answer; the angles at rest are near 0. Then pose the arm by hand (every joint away from zero; hold it, joints 2 and 3 fall back unpowered) and run `pose_check.py`: the model rendered at the angles read (`build/p1/pose_check.png`) must look like the arm. A joint bent the other way: flip its `direction` | all six answer; motor -> joint mapping = the vendor's (directions +1, offsets 0), checked by picture |
| P2 hold | yes | `python tools/hold.py --hold 5 --damp 2` (lifted: add `--min-lift 0.3 --wait-lift 60`) | No motion when enabling; hold error under 0.02 rad; no fault while holding; the damped sink is slow | at rest: error 0.0088 rad; lifted (shoulder 0.72, elbow 0.61): 0.021 rad; damped sink ~0.1 rad/s. Since bc51fc4 `hold.py` disables only at rest: a lifted run ends `arm not at rest on its stops` (support, lower by hand, cut the 48 V) |
| P3 small moves | yes | `dora-moveit-render --package . --workspace build/ws --flow b601_rs_real && tools/run_real.sh build/ws/flows/b601_rs_real/b601_rs_real.gen.yml` (`APP_SCALE` 0.1) | `5/5 reached`, no estop | pre-contract node: 5/5 within 0.02 rad (worst 0.016) |
| P4 full moves | yes | `dora-moveit-render --package . --workspace build/ws --flow b601_rs_real_full && tools/run_real.sh build/ws/flows/b601_rs_real_full/b601_rs_real_full.gen.yml` (`APP_SCALE` 1.0) | `5/5 reached`, no estop | pre-contract node: all five executed, no fault or estop, 35 C max; arrival within **0.04 rad**, lag in the direction of travel (0.02 not met: base and wrist roll at kp 50 stop 0.03-0.04 short) |

### P5-P8: the contract node on the real arm

**Run P5-P8 inside `tmux` (or `screen`)**, also at the arm's own keyboard: `tmux new -s b601`, with the follow
and grep terminals below as further tmux windows (Ctrl-b c). A closed terminal or a dropped SSH session under plain
`dora run` is not covered (the L1 runner and `tools/run_real.sh` forward a SIGHUP as one SIGINT, but `dora run`'s
output then goes nowhere); inside tmux the run goes on and you reattach
with `tmux attach -t b601` (`screen`: `screen -S b601`, reattach `screen -r b601`). Lost a terminal anyway, outside
tmux: handle it like a second Ctrl-C (support the arm, cut the 48 V).

L1 on the real arm uses the real bus, the motors on, the real arm's arrival tolerance and `--confirm-each` (`$L1`
as in [L1 conformance](#l1-conformance)):

```bash
L1="python -m dora_moveit.conformance.arm_l1.run"
REAL="--adapter nodes/b601_rs.py --mode setpoint --description arms/b601_rs.arm.yaml --env B601_BUS=motorbridge --env B601_ENABLE=1 --set arrival_tolerance=0.04 --confirm-each"
```

**A fresh work directory for every attempt.** Each L1 command below is preceded by
`W=build/real/<step>-$(date +%Y%m%d-%H%M%S); mkdir -p $W`, so the logs checked are this attempt's only. The other
terminals pick up the newest directory with `W=$(ls -dt build/real/*/ | head -1); echo $W` (check that it shows the
same name).

**Follow the node in a second terminal.** During every L1 run the node's lines go to the scenario logs, not to the
terminal. Start this (prepared shell, repository root) after `mkdir`, before the run:

```bash
W=$(ls -dt build/real/*/ | head -1); echo $W
tail -F $W/{boot,follow,expiry,stop,estop,estop_bad,limits,upstream,ee_move,ee_estop,ee_bad,ee_stop}/dora.log \
    2>/dev/null | grep --line-buffered -E '\[b601_rs\]|Traceback|ERROR'
```

(The last four, `ee_*`, are the gripper scenarios of a run with `--end-effector gripper` (P10); without it their
logs never appear and `tail` waits on them silently.)

**The failure grep**, in a third terminal (same `W`). It must print nothing:

```bash
grep -hE 'fault=(link_lost|over_temperature|tracking_error)|WARNING|ERROR|did not reach the motors|Traceback' \
    $W/*/dora.log \
    | grep -vE 'arm still sinking after|(motors|joints) left damping \(kp 0\)(, gripper holding)?, not disabled'
```

(Only the `motors left damping (kp 0), not disabled` lines of an arm still sinking after 8 s or not at rest after a
latched end are excluded: they are handled as in the rules above, not as failures. With the gripper
(`B601_GRIPPER=1`, P10) the node says `joints left damping (kp 0), gripper holding, not disabled` instead, which is
excluded too; `joints left damping (kp 0), gripper damping` comes only after a gripper fault and is not excluded. A
not-at-rest end in a scenario that was not latched is a failure, and it always comes with its own `WARNING: lowering
on exit ...` line, which is not excluded. The other exit warnings stay visible: `no feedback for the 8 s of damping
on exit` and `interrupted while damping on exit` are cut-at-once cases, and `bus error while damping on exit` /
`damping on exit failed (bus error)` mean support the arm and cut once it rests. dora's own `WARN ... dropping
event` lines are expected and not matched.)

**`--confirm-each`: one Enter per scenario.** Before each scenario the runner prints
`[l1] [i/N] <scenario>: <what it does>` and waits for Enter. Before pressing Enter:

1. The person at the arm confirms that joints 2 and 3 rest on their stops, and says go; in a run with the gripper
   (P10), also that nothing and no hand is between the jaws (the `ee_*` scenarios open and close the gripper, the
   arm does not move in them). After the previous scenario, its last line in the second terminal is `[b601_rs]
   motors disabled`. If it was `motors left damping` (with the gripper: `joints left damping (kp 0), gripper
   holding`) after `arm still sinking after 8 s`, the motors still hold the damp frame (kp 0): handle it as in the
   rules (rest, cut the 48 V, 48 V on) first; the same after `arm not at rest on its stops` (support, lower it by
   hand, cut the 48 V, 48 V on). After `no feedback for the 8 s of damping on exit` or `interrupted while damping on
   exit`: cut the 48 V at once and stop the run. After `bus error while damping on exit` or `damping on exit failed
   (bus error)`: support the arm, cut the 48 V once it rests, and stop the run.
2. From the second prompt on: the failure grep prints nothing. At the first prompt there are no logs yet.

`q` + Enter, Ctrl-D or Ctrl-C stops the run: no further scenario, no report, exit 130. The prompt is written to
stderr and needs the terminal on stdin: do not redirect or pipe the runner's output (no `2>&1`, no `| tee`);
without a terminal the runner refuses the flag (exit 2). After the run, the failure grep once more. A partial run
prints its level with the selection, for example
`level: L1 PASS (overridden: arrival_tolerance=0.04) (partial: --only A1)`.

| Step | Powers motors | Command | Pass when |
|---|---|---|---|
| P5 read through the node | no | `dora-moveit-render --package . --workspace build/ws --flow b601_rs_read && tools/run_real.sh build/ws/flows/b601_rs_read/b601_rs_read.gen.yml --stop-after 10s` | `[print_state]` lines with all six joints, near 0 at rest (joints 2 and 3 about -0.022), `enabled=False`, no fault; at the end `read only: the motors were never enabled` |
| P6 L1, powered, no motion | yes | Three runs, each its own go, each with `W=build/real/<name>-$(date +%Y%m%d-%H%M%S); mkdir -p $W` first: `$L1 $REAL --work $W --only A1` (name `p6-a1`), `$L1 $REAL --work $W --only A2.state_rate` (`p6-a2-state`), `$L1 $REAL --work $W --only A2.status_rate` (`p6-a2-status`). Each runs only the 3 s `boot` scenario; `--only A2` would run every scenario | Each `level: L1 PASS (overridden: arrival_tolerance=0.04) (partial: --only ...)`; the arm does not move; each ends with `[b601_rs] motors disabled`; the failure grep prints nothing; `wall_s` within `length_s` + 3 s (see below) |
| P7 L1, motion | yes | One at a time, each its own go, each in a fresh `W` (`p7-a3`, ...): `$L1 $REAL --work $W --only <x>` for `A3`, `A4`, `A5`, `A6`, `A7`, `A8`. Once all pass, the whole L1 in one run (`W=build/real/p7-all-...`): `$L1 $REAL --work $W`. This full run, with `--confirm-each` from `$REAL`, is the real-arm L1 record | Each PASS and the failure grep prints nothing. See below for what each does |
| P8 moves through the gate | yes | `dora-moveit-render --package . --workspace build/ws --flow b601_rs_real_full && tools/run_real.sh build/ws/flows/b601_rs_real_full/b601_rs_real_full.gen.yml` (`APP_SCALE` 1.0, arrival 0.04), then, its own go, `dora-moveit-render --package . --workspace build/ws-probe --flow b601_rs_real_full --set APP_PROBE=1 && tools/run_real.sh build/ws-probe/flows/b601_rs_real_full/b601_rs_real_full.gen.yml` | First: `done: 5/5 reached` (its first move goes to home, all zeros, from wherever P7 left joint 1 and the wrist). With the probe: `probe: PASS` (stop True; go while estopped False with the arm not moving; release True; go after release True), then `back home True`. `probe: NOT RUN (...)` or `probe: ABORTED (...)` is a fail: the arm stays latched (holding for the probe's estop, damping for a hardware fault: support a lifted arm); Ctrl-C once as below and report. Each run: the app finishes and the arm holds at home; press Ctrl-C **once** and wait for `[b601_rs] motors disabled` (or the left-damping warnings: see the rules) |

**After each P6 run: the start time.** The L1 runner gives each scenario `--stop-after` of `length_s` + 3 s; a slow
start of the real node (gravity model, motorbridge, reading, `ensure_mode`, enable) eats that margin, and dora's
STOP would then cut the scenario's end and start the exit damping early (in P7 possibly mid-motion). Compare the
two per scenario in `report.json`:

```bash
python -c "import json,sys; [print(f'{k}: length_s {v[\"length_s\"]} wall_s {v[\"wall_s\"]} excess {v[\"wall_s\"]-v[\"length_s\"]:.2f} s') for k,v in json.load(open(sys.argv[1]))['scenarios'].items()]" $W/report.json
# or: jq -r '.scenarios|to_entries[]|"\(.key): length_s \(.value.length_s) wall_s \(.value.wall_s) excess \(.value.wall_s-.value.length_s)"' $W/report.json
```

The fake arm gives `boot: length_s 3.0 wall_s 4.48 excess 1.48 s` (start plus the 0.5 s exit damping). **If
`wall_s` reaches `length_s` + 3 s (excess 3 s or more), stop and report before P7**: the margin
(`STARTUP_MARGIN_S` in dora-moveit's `dora_moveit/conformance/arm_l1/run.py`) must grow first. The time from `dora run` to `ENABLED (holding)` in `dora.log`
shows where the start went.

#### What L1 does with this arm (P7)

This follows from the description and dora-moveit's `dora_moveit/conformance/arm_l1/scenarios.py` (dora-moveit
`b5c59d0` and later; the 2026-12-03 runs below used `d484024`, whose moves were the uncapped 20 % of each range,
up to 1.01 rad, on a 2.37 s ramp).

- **The rule.** Each scenario starts from the joints as measured, moved 0.01 rad inside the limits (joints 2 and 3
  on their stops: 0.01). Each joint moves **20 % of its range toward the middle of its range, but at most
  0.5 rad** (`OFFSET_CAP_RAD`). On this arm every joint's 20 % is above 0.5, so **every joint moves 0.5 rad**:

  | Joint | 1 | 2 | 3 | 4 | 5 | 6 |
  |---|---|---|---|---|---|---|
  | Move (rad) | 0.5 (29 deg) | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 |
  | Middle of the range | 0 | 1.48 | 1.57 | 0.09 | 0 | 0 |
  | Direction from the rest pose | toward 0 (either way) | up | up | toward 0.09 | toward 0 (either way) | toward 0 (either way) |

  The direction follows the reading. Joints 1, 5 and 6 have their middle at 0, so a reading a little above 0 moves
  them the negative way: from a start of +0.01 joint 1 goes to about -0.49, from -0.16 to about +0.34.
- **How much of that move each scenario makes.** The scenarios share one minimum-jerk ramp of 1.2 s
  (`RAMP_MIN_S`; 0.5 rad at 0.8 of joint 1's 1 rad/s would need 1.17 s). **Every joint peaks at about 0.78
  rad/s**: joints 2 and 3 lift faster than with the 2.37 s ramp (about 0.5 rad/s then).

  | Scenarios | Share of the 0.5 rad move |
  |---|---|
  | `follow` | all of it |
  | `stop`, `estop`, `estop_bad`, `upstream` | half, interrupted at peak speed |
  | `expiry` | a step toward a farther target (0.65 rad on joints 1-3, 0.9 rad on joints 4-6: velocity x (0.3 s stream + 0.2 s expiry + 0.1 s) + 0.15 rad), stopped by the expiry after about 0.4 s: about 0.16-0.18 rad on joints 1-3 and 0.18-0.24 rad on joints 4-6 |
  | `boot`, `limits` | none |

  `estop` then makes one 0.1 rad move of every joint toward the middle, after the release.
- **Nothing returns the arm to zero between scenarios.** The exit brings joints 2 and 3 onto their stops and joint 4 to 0
  (under power; after `estop_bad` by hand, see the rules). Joint 1 (a vertical axis, no gravity load), joints 5 and 6 stay where the scenario left them, and the
  next scenario plans from there.

  In the full run joint 1 therefore swings both ways, by at most 0.5 rad per scenario: from a start within
  -0.5..+0.5 it stays within -0.5..+0.5 (the 0.1 rad move after the release in `estop` included).

- **Leave joint 1 and the wrist where they are; do not turn them back by hand between scenarios.**
  - Every move goes toward the middle by at most 0.5 rad, so from a start near 0 joints 1, 5 and 6 stay within
    -0.5..+0.5; joint 4 is back at 0 after every exit (it moves within about -0.5..+0.5 in a scenario). Joint 5 can
    also sag a little under gravity while damped.
  - Turning them to "near 0" would not make the direction predictable: the sign of a reading a few hundredths from
    0 decides it.
  - Turning them would put hands in the arm's reach between powered runs.
  - **Keep the space free** for joint 1 to swing 0.5 rad (29 deg) either side of 0, with the arm lifted, and for
    the wrist ranges above.

P7, run by run:

| Run | Scenarios | What the arm does (from where it starts) |
|---|---|---|
| `--only A3` | follow | The full move (every joint 0.5 rad: joints 2 and 3 lift 0.5 rad, joint 1 turns 0.5 rad toward 0) in 1.2 s, holds 1.2 s, then the exit brings joints 2 and 3 onto their stops and joint 4 to 0 under power (about 3 s, peak 0.3 rad/s; joints 1, 5 and 6 stay), damps briefly and disables. Real arm 2026-12-04: lowered in 3.2 s, no drop |
| `--only A4` | expiry | A step toward a farther target (0.65 / 0.9 rad), streamed 0.3 s: the command accelerates (2 rad/s^2 joints 1-3, 3 rad/s^2 joints 4-6) for about 0.4 s and stops when the last setpoint expires: about 0.16-0.18 rad on joints 1-3, 0.18-0.24 rad on joints 4-6 (real arm 2026-12-04: 0.181 rad on joint 6) |
| `--only A5` | stop | Half the move, stopped at peak speed; holds 1.2 s; exit: lowered onto the stops, then disabled |
| `--only A6` | estop, estop_bad | **Two scenarios, two lifts and two exits** (estop: lowered; estop_bad: left damping, see its end), each scenario after its own Enter. estop: half the move, estop at peak speed (the arm stops in place, B1, and stays while 1 s of further commands are dropped), release, then a 0.1 rad move of every joint toward its middle, held 1.2 s. estop_bad: the same up to the estop (sent as bytes that are not JSON), ends 0.2 s after it is confirmed, **still latched: no lowering**: the damped arm stays lifted (`arm not at rest on its stops`: support the arm, lower it by hand, cut the 48 V, switch it on again) or, if it sinks, ends `arm still sinking after 8 s` or, on its stops, `motors disabled` |
| `--only A7` | limits | One setpoint stream with joint 2 at -0.1 (0.1 past its lower limit), the others where they are: refused as a whole (`setpoint_refused:limits`), **no motion** |
| `--only A8` | upstream | Half the move; at peak speed the probe exits: the node stops the arm (`upstream_lost`) and holds until the run ends a few seconds later; exit: lowered onto the stops (a stop is not a latch), then disabled |
| full run | all 8 | The eight scenarios one after the other, all powered, each started by Enter (about 1-2 minutes of motion, plus the pauses), each from where the previous one left joint 1 and the wrist. Before each Enter: the checks of `--confirm-each` above. The next scenario's start reads the motors by sending disable, which switches off motors that were left damping: that is why the arm must rest, and the 48 V must have been cycled, before Enter. This run's `report.json` (with `"confirm_each": true`) is the real-arm L1 record |

Records of the real-arm steps go to `build/real/<step>/` (`build/` is not in git) and into this README.

#### P5-P8 results (2026-12-03)

All on the real B601-RS, dora-moveit `d484024` (20 % moves of up to 1.01 rad on a 2.37 s ramp; for the re-run with
the 0.5 rad moves see [L1 re-run](#l1-re-run-on-dora-moveit-b5c59d0-2026-12-04)). The node code of each row is named; the L1 record is the full run.
Every powered run ended with the arm lowered onto its stops (or already there) and `motors disabled`, unless the
row says otherwise; no `WARNING` line and no traceback in any of them.

| Step | Node code | Result |
|---|---|---|
| P5 read | `fb74385` | PASS: six joints, rest j2 -0.0226 / j3 0.0000, `enabled=False`, no fault, 28 C |
| P6 A1 | `fb74385`, then `2462c73` | First FAIL: 0.0077 rad (joint 4) in 3 s, the enable settle under full gravity feedforward (0.0008 with feedforward off). Fixed: feedforward ramps in from the first motion. Then PASS 0.0008 |
| P6 A2 | `2462c73` | PASS: `arm_joint_state` p95 21.0 ms (limit 70), `arm_status` longest 112 ms (limit 300) |
| P7 A3 | `2462c73`, `22e2f4a`, then `95f0a48` | First run PASS but the exit **dropped the arm** (damped, then disabled while lifted: friction held it "still"). Fixed: powered lowering onto the stops, disable only at rest; then joint 4 fell 0.555 rad after disable, fixed by `rest_pose` joint4 0. Then PASS 0.0113, lowered in 4.0 s, nothing moved after disable |
| P7 A4, A5 | `95f0a48` | PASS: expiry 0.159 toward the target, 0.0391 after it; stop confirmed +0.473, holds 0.0004 |
| P7 A6 | `95f0a48`, then `1586e60` | First 3/4: release stepped the command to the reading, 0.0023 rad (limit 0.002). Fixed: the release keeps the held command. Then 4/4; estop_bad's damped exit sank slowly onto the stops (observed) |
| P7 A7, A8 | `99e470e` | PASS: limits refused, worst +0.0000 rad; upstream lost, at rest +0.34 s |
| **P7 full L1** | `99e470e` | **L1 PASS (overridden: arrival_tolerance=0.04)**, 15 checks: A1 0.0008; state p95 20.6 ms; status 112 ms; A3 0.0148; A4 0.159 then 0.0276, at rest +0.43 s; A5 holds 0.0004; A6 latched 0.0008, release held still; A7 refused; A8 at rest +0.30 s. Exits lowered in 1.0-4.0 s, closest to a block limit 0.027 of 0.08 rad |
| P8 moves | `99e470e` | PASS: `done: 5/5 reached`, worst 0.0104 rad (P4, before the contract: 0.026-0.040); 29 C; Ctrl-C once: `motors disabled` |
| P8 probe | `99e470e` | PASS: 5/5 (worst 0.0100); `probe: PASS` (stop True; go while estopped False, moved 0.0023; release True; go after release True); `back home True`; 32 C. The exit got a **second Ctrl-C 0.17 s after the first**: dora killed the node before `motors disabled` (motors left in their last frame, the arm at home on its stops); the 48 V was cut by hand |

#### Rendered flows on the real arm (2026-12-04)

The flows rendered from manifest 1.1 (dora-moveit `c3190f6`, master after PR #9; this package `5ddcf0c`, node
code unchanged since `99e470e`), run with `dora run <flow>.gen.yml` as in [Running](#running), dora 1.1.0. Each
step had its own go.

| Step | Flow (render id) | Result |
|---|---|---|
| Read | `b601_rs_read` (`50cd800b86c33075`) | PASS: six joints, rest j2 -0.0211 / j3 -0.0008, `enabled=False`, no fault, 24 C; `read only: the motors were never enabled` |
| Small moves | `b601_rs_real` (`15c4f1b2b555ec4e`, `APP_SCALE` 0.1) | PASS: `done: 5/5 reached`, worst 0.0135 rad, no fault or estop. The exit did not lower: a second SIGINT 0.21 s after the first made dora kill the node before it lowered and disabled (the arm held at home; the 48 V was cut). See below |
| Full moves + probe | `b601_rs_real_full` with `--set APP_PROBE=1` (`bc9320b21efabcbb`) | PASS: `done: 5/5 reached`, worst 0.0119 rad (P8: 0.0104); `probe: PASS` (stop True; go while estopped False, moved 0.0019 rad; release True; go after release True); `back home True`; one Ctrl-C: `motors disabled`, exit 0, 32 C. An earlier attempt was stopped by a Ctrl-C at the last home, before the probe: `probe: ABORTED (the gate is not latched)`, no release sent, `motors disabled` |

#### L1 re-run on dora-moveit `b5c59d0` (2026-12-04)

dora-moveit `b5c59d0` caps the L1 moves at 0.5 rad on a 1.2 s ramp and sizes the expiry step from the velocity
limits (see [What L1 does](#what-l1-does-with-this-arm-p7)). Re-run on the real B601-RS with this package at
`526d099` (node code unchanged since `99e470e`), dora 1.1.0, `tools/run_real.sh` for P5 and P8, each step its own go.
Every powered run ended with the arm lowered onto its stops (or already there) and `motors disabled`; the failure
grep printed nothing in any of them.

| Step | Result |
|---|---|
| P5 read (`b601_rs_read`, render id `067d02f3ea3e8b8d`) | PASS: six joints, rest j2 -0.0199 / j3 -0.0004, `enabled=False`, no fault, 28 C; `read only: the motors were never enabled` |
| P7 A3 | PASS: 0.0080 rad from the target (joint 1); joints 2-4 lifted to about +0.5; lowered in 3.2 s, closest to a block limit 0.026 of 0.08 rad |
| P7 A4 | PASS: 0.181 toward the target (joint 6), then 0.0268 after it (limit 0.05), at rest +0.35 s; lowered in 1.0 s |
| **P7 full L1** | **L1 PASS (overridden: arrival_tolerance=0.04)**, `--confirm-each`, 15 checks: A1 0.0004; state p95 20.7 ms (max 21.4); status 112 ms; velocity null in all 46 moving states; A3 0.0118; A4 0.179 then 0.0276, at rest +0.37 s; A5 confirmed +0.513 s, holds 0.0008; A6 confirmed +0.512 s, latched 0.0008, release held still, then 0.0087; malformed estop confirmed +0.492 s; A7 refused, worst +0.0004; A8 at rest +0.30 s. Exits lowered in 1.0-3.2 s, closest to a block limit 0.026 of 0.08 rad; `estop_bad` sank onto its stops and disabled. Boot `wall_s` 4.73 s for `length_s` 3.0 (start margin as before) |
| P8 moves (`b601_rs_real_full`, render id `9035f803f7795ff8`) | PASS: `done: 5/5 reached`, worst 0.0119 rad; the flow now also wires `cartesian_trajectory` (unused by `joint_moves`); one Ctrl-C: `motors disabled`, exit 0, 28 C |
| P8 probe (`--set APP_PROBE=1`, render id `db048ec290a2915f`) | PASS: 5/5 (worst 0.0115); `probe: PASS` (stop True; go while estopped False, moved 0.0015 rad; release True; go after release True); `back home True`; one Ctrl-C: `motors disabled`, exit 0, 31 C |

**One Ctrl-C press can arrive as several SIGINTs.** The operator's terminal (a terminal emulator with tmux inside)
sent three SIGINTs about 0.25 s apart for one press in a test, which matches the second Ctrl-C of P8 (+0.17 s) and
of the small-move run (+0.21 s). dora exits at once on the second and kills the nodes, so the arm node never lowers
and disables: support the arm and cut the 48 V, as for any second Ctrl-C. The full-move runs above started dora in
its own session behind a small shell wrapper that forwards only the first SIGINT and ignores the rest; with it, one
press ended both runs cleanly. That wrapper is now `tools/run_real.sh`, and P3-P5 and P8 use it.

dora drops at most a few `tick` inputs of `arm` while the node enables (start-up only) and `robot_state` inputs of
`planning_scene` (it reads once a second): queue-size warnings in the log, not faults.

### P9-P12: the gripper and the command flow on the real arm

P9, P10, P11 and P12a passed (2026-12-07: [P9](#p9-results-2026-12-07), [P10](#p10-results-2026-12-07),
[P11](#p11-results-2026-12-07), [P12a](#p12a-results-2026-12-07)); P12b ran in part: one move through Octos,
counted as passed by the user ([P12b](#p12b-results-2026-12-07)); P12c (2026-12-08) ran in part: the status, a
plan and one executed move through Octos and the SDK's MCP adapter ([P12c](#p12c-results-2026-12-08)); P12d
(2026-12-09) checked the settle stop the same way: the status and one executed move
([P12d](#p12d-results-2026-12-09)). These steps
are the user's,
**each with its own go**, under the rules of
[Bring-up on the real arm](#bring-up-on-the-real-arm) (a person at the arm with a hand on the 48 V switch; the
command, what to expect and when to cut the 48 V agreed before each powered run). Run them inside tmux
(`tmux new -s b601`, reattach with `tmux attach -t b601`), start every powered dataflow with `tools/run_real.sh
<flow>.gen.yml` (not plain `dora run`; the L1 runner has its own one-SIGINT guard), and stop it with **Ctrl-C once**,
then wait for `[b601_rs] motors disabled`. **Take any object out of the gripper before stopping a flow**: the gripper
lets go at the rest pose (rule 4 of [The gripper](#the-gripper)). While the motors are on, do not push the jaws by
hand: a jaw pushed open more than 0.3 for about 0.5 s is `tracking_error:gripper`, and the whole arm then damps
(rule 2).

| Step | Powers motors | What | Pass when |
|---|---|---|---|
| P9 calibration, floor and the first gripper moves | no, then motor 7 only | P9.1, motors off: `python tools/read_state.py --gripper --seconds 60` with the gripper opened fully and closed by hand: the summary line `gripper  motor [min, max] rad ...` gives `open_pos` (the open end) and `closed_pos` (the closed end) for `config/b601_rs.hw.yaml`; then `calibrated: true`, and a second read. P9.2, motors off: the workspace floor: `python tools/read_state.py --fk --seconds 30` with the gripper tip on the table by hand, pointing down: the `tool` rows' z is the table's height in the base frame, the floor that z plus 3 cm; then the arm posed near `ready` by hand and read the same way, for its clearance of the table and the mount. P9.3, powered, motor 7 alone (the arm's motors are not on the bus): `python tools/gripper_check.py` from fully open (openings 0.9, 0.8, 0.9, 1.0 at effort 0, the lowest force; each step 0.05 to 0.25, refused otherwise; judged reached or blocked by GripperCore, as the node judges a gripper command). P9.4, a commit with the user's go: `b601_rs_real` gets `B601_GRIPPER: "1"` and `end_effector: {kind: gripper}`, and this README gets the real command flow with the measured box and a check that `ready` is clear of the table | motor 7 answers every read (no `NO ANSWER`); the second read shows opening 1.0 open and 0.0 closed; `gripper_check: PASS` with the jaws closing on the lower openings, no fault |
| P10 L1 with the gripper | yes | L1 on the real adapter with `--confirm-each` (in `$REAL`) and the gripper: `$L1 $REAL --env B601_GRIPPER=1 --end-effector gripper --work $W` (a fresh `W`, the follow terminal and the failure grep as in P5-P8: both cover the twelve scenarios, the four `ee_*` included, and the gripper's wording of the exit lines) | `level: L1 PASS (overridden: arrival_tolerance=0.04)` with E1-E4 PASS; the failure grep prints nothing |
| P11 the command flow with the CLI | yes | the real command flow ([The command flow on the real arm](#the-command-flow-on-the-real-arm), with the box measured in P9.2) and `dora-moveit-arm`: `home`, `ready`, 5 cm left / right / up / down from `ready` and back, `gripper_open` / `gripper_close` | every move `SUCCEEDED`; the gripper `reached` (or `blocked` on an object); the move chosen for P12's refusal (below) ends `ABORTED` `workspace` with `--plan-only`, the arm not moved; one Ctrl-C: `motors disabled` |
| P12a the same through the Open Robot SDK | yes | the steps of P11 through the Open Robot SDK: its robot-exec/2 gateway in process, its ArmProvider sending arm-exec/2 over UDP to `builtin:arm_command` in managed mode (the flow `b601_rs_sdk_real`: arm-exec port 9990, operator port 9988, the app port off), driven by a test driver outside this repository with one confirm gate per step (S0-S13, [results](#p12a-results-2026-12-07)); the token only in memory and in a tmpfs file (0600) removed once `arm_command` is ready | every executed move `succeeded` with its measured joints within 0.04 rad of the plan's end, each 5 cm move within 0.015 m at the tool; the box's move refused `workspace`, not executed; after each task the stop proven and the arm rearmed; a scoped stop in mid-move holds the arm; the SDK's stop, then one SIGINT: `motors disabled`, exit 0; the token in no file |
| P12b the same through Octos | yes | the steps of P11 from Octos (bridge -> moveit-arm-dora-node 0.2.0 -> arm_api), its shell tools denied, and one move the box refuses (checked in P11 with `--plan-only`, below). Needs an Octos skill for this arm and a gate at the arm (a separate plan; a kit outside this repository, [results](#p12b-results-2026-12-07)) | as P11; the box's move refused `workspace`, the arm not moved |

**P12's refused move must be checked against the measured box, never the fake flow's stand-in box.** A move picked
because it leaves the stand-in box (floor 0.20 m) can lie inside a measured box with a lower floor, and would then
run on the real arm. Pick a move whose path leaves the box away from the table: through a side wall (`ymin`,
`ymax`), the far wall (`xmax`) or the ceiling (`zmax`), never down toward the floor; for example a `move_joints`
that turns joint 1 (the base) until the tool, at its own height, passes a side wall. Check it in P11, on the real
command flow with the measured box, from the pose P12 starts at, with `--plan-only` (`dora-moveit-arm
--port <app port> move_joints <six joints> --plan-only --wait 30`): arm_api plans the path and checks it against the
box and sends nothing to the arm, so the arm does not move. It must end `ABORTED` with reason `workspace`; anything
else (`SUCCEEDED`: the move is inside the box; `ik_limits`: the IK cannot reach it and the box was never checked, as
`move_relative 0 0 -0.10` from `ready` on the fake arm) means pick another move. The same check on the fake arm (no
hardware) is a useful rehearsal only when the fake flow is rendered with the measured `ARM_COMMAND_WORKSPACE`; it
does not replace the check on the real flow. The move P11 checked this way, from `ready`: `move_joints -0.95 0.52
0.36 0.16 0 0` (joint 1 alone, to -0.95 rad: by the forward kinematics the tool, at z 0.298 m, passes the side wall
`ymax` 0.25 m at joint 1 about -0.82 and ends at y 0.278 m), `ABORTED` `workspace`, `executed: false`.

#### P9 results (2026-12-07)

On the real B601-RS, the tools at `0c48129`, the user at the arm with a hand on the 48 V switch. The node itself did
not run: P9.1 and P9.2 read with the motors off, P9.3 powered motor 7 alone (the arm's motors not on the bus).

| Step | Result |
|---|---|
| P9.1 calibration (motors off) | `read_state.py --gripper`, the gripper opened and closed by hand: `open_pos` +5.9112 rad, `closed_pos` -0.0169 rad, a stroke of 5.928 rad (7.55 times the 0.785 rad the Seeed plugin's range gave). The second read, with `calibrated: true`: closed [-0.0001, +0.0000] (20 of 20 reads answered), fully open [+0.9952, +0.9953] (20 of 20); 26 C |
| P9.2 floor and `ready` (motors off) | `read_state.py --fk` with the gripper tip on the table: tool z +0.0017 m (30 of 30 reads), the floor 0.032 m; the box `0.15,-0.25,0.032,0.50,0.25,0.50`: the rest pose, `home` and `ready` inside it (forward kinematics, offline); `ready` clear of the table and the mount (by eye) |
| P9.3 first gripper moves (motor 7 alone) | first gains (the earlier ones scaled down by the stroke ratio): at effort 0 (kp 0.4) the jaws stopped on static friction, `blocked` at 0.954 (0.13 Nm), closing the right way; at effort 0.5 (kp 1.0, kd 0.1) the default steps 4/4 PASS (26 C), and the full stroke overshot by 0.001 (kd 0.1 underdamped). With the gains now in the config (kp 0.8-2.0, kd 0.2, `max_speed` 0.8): the full stroke from 0.579 to 0.4, 0.2, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0 (`--effort 0.5 --pause 0.5`) 8/8 PASS, no overshoot (settled 0.002-0.005 from each target), peak 1.15-1.26 Nm, 26.0 C, `motor 7 disabled` |
| P9.4 (no hardware) | the calibration and gains in `config/b601_rs.hw.yaml`; `b601_rs_real` drives the gripper (`B601_GRIPPER: "1"`, `end_effector`); [the real command flow](#the-command-flow-on-the-real-arm) with this box, rendered and checked, not run; 487 tests |

Not run: effort 0 with the gains now in the config (kp 0.8).

#### P10 results (2026-12-07)

On the real B601-RS, this package at `b042173`, dora-moveit `aaa8af1`, dora 1.1.0, the user at the arm with a hand
on the 48 V switch: `$L1 $REAL --env B601_GRIPPER=1 --end-effector gripper --work $W` with `--confirm-each` (each of
the twelve scenarios started at the arm), the follow terminal and the failure grep as in P5-P8.
**`level: L1 PASS (overridden: arrival_tolerance=0.04)`**: 20 checks PASS, `A3.traj_arrival` SKIP (setpoint mode).
Every scenario ended `motors disabled`; the failure grep printed nothing; no fault, no `WARNING` line.

| Check | Result |
|---|---|
| A1 | moved 0.0008 rad in 3.00 s with no command |
| A2 | `arm_joint_state` p95 20.8 ms, max 21.1 ms over 151 messages; `arm_status` longest 112 ms over 29; velocity null in all 45 moving states |
| A3 | 0.0076 rad from the target (joint 1) 1.0 s after the last setpoint |
| A4 | 0.179 rad toward the target, then 0.0276 after it; at rest +0.45 s |
| A5 | confirmed +0.501 s; holds 0.0008 |
| A6 | confirmed +0.493 s; latched 0.0008 (51 commands sent while latched); after the release 0.0091 from the new target; the malformed estop confirmed +0.543 s |
| A7 | refused `setpoint_refused:limits`, worst +0.0008 rad |
| A8 | at rest +0.32 s after the probe's last message |
| A9 | 1375 `arm_joint_state` and 280 `arm_status` stamped over the twelve scenarios: seq +1, stamps never backwards, one source instance, this host's boot id, each stamp within 1.0 s before receipt; stop stamps constant per stop state |
| E1 | open `reached` at +0.02 s (0.994), close `reached` at +1.46 s (0.014) |
| E2 | an estop during a close: `failed` (estop), never opened after it (0.985 then, at most 0.979 after), range 0.0001 over 0.78 s; a command while latched refused `estop_latched` |
| E3 | 5 malformed commands refused (`out_of_range`, `not_finite`), the gripper still within 0.0002 |
| E4 | a stop during a close: `failed` (stopped), never opened after it (0.975 then, at most 0.970 after), range 0.0001 |

From start to `ENABLED` about 1 s in every scenario. `wall_s` minus `length_s` was 5.21 s (`follow`) and 5.16 s
(`upstream`), the exit's lowering included, as on 2026-12-04 (5.17 and 5.12 s).

**The stamp intervals on the real arm** (from the run's records, ms, p50 / p95 / max). `source`: between the
`stamp_mono_ns` of consecutive messages; `received`: between their receipt by the probe; `transport`: receipt
minus the time the message was sent; `uncertainty`: `stamp_uncertainty_ns`.

| Port | source | received | transport | uncertainty |
|---|---|---|---|---|
| `arm_joint_state` | 20.0 / 20.8 / 24.9 | 20.0 / 20.9 / 22.7 | 0.5 / 0.8 / 3.1 | 19.6 / 20.4 / 24.4 |
| `arm_status` | 100.1 / 120.5 / 121.2 | 100.8 / 112.1 / 113.3 | 0.4 / 1.4 / 3.7 | 18.6 / 19.4 / 19.6 |

For arm-exec/2 (the Open Robot SDK), these give: the arm's stop evidence at a rearm about 307 ms old (the
fake-arm loopback's 250-302 ms, plus the real arm's excess in uncertainty, interval and transport), so
`stop_evidence.max_age_ns` 500 ms; `max_gap_ns` 100 ms (the longest joint interval is 24.9 ms); `stillness_rad`
0.01; the gripper's evidence, from `arm_status`, at most 125 ms old at receipt. `window_ns` 250 ms: the SDK takes
both stamps' uncertainty (about 2 x 20.4 ms here) off a window's span, while arm_command answers once the raw span
reaches the same `window_ns`, so a first answer can be refused and read again (a delay, never a weaker check). The
TTLs as in the loopback: the gateway's health and lease 1 s / 1 s, renewed every 250 ms; arm_command's maxima
2 s / 2 s. These are the values chosen (2026-12-07) for the first SDK run on this arm, which has not run yet.

#### P11 results (2026-12-07)

On the real B601-RS, the real command flow (`b601_rs_command_real`, render id `1b29907c948f07a1`, the box
`0.15,-0.25,0.032,0.50,0.25,0.50`), this package at `b042173`, started with `tools/run_real.sh`; the user at the arm
with a hand on the 48 V switch, each `dora-moveit-arm --port 9989` command agreed at the arm before it was sent.
Enabled at 26 C (the gripper 26 C). Times are the final reply's `age_s`.

| # | Command | Result |
|---|---|---|
| 1 | `capabilities` | ok: `limits.workspace` the box, `max_relative_step_m` 0.1, `end_effector` `{"kind": "gripper"}` |
| 2 | `move_named home` | `SUCCEEDED`, 1.05 s |
| 3 | `move_named ready` | `SUCCEEDED`, 2.05 s |
| 4 | `move_joints -0.95 0.52 0.36 0.16 0 0 --plan-only` | `ABORTED` `workspace`, `executed: false`, 0.3 s; the arm did not move (the move for P12's refusal, [above](#p9-p12-the-gripper-and-the-command-flow-on-the-real-arm)) |
| 5-8 | `move_relative 0 0.05 0`, back, `0 -0.05 0`, back (left, right) | `SUCCEEDED` each, 1.8-2.0 s |
| 9-12 | `move_relative 0 0 0.05`, back, `0 0 -0.05`, back (up, down) | `SUCCEEDED` each, 1.3-1.55 s |
| 13 | `move_named ready` | `SUCCEEDED`, 1.05 s |
| 14 | `gripper_close` | `SUCCEEDED`, `reached`, 1.5 s |
| 15 | `gripper_open` | `SUCCEEDED`, `reached`, 1.55 s |
| 16 | `move_named home` | `SUCCEEDED`, 2.05 s |

The exit: one Ctrl-C (`run_real.sh` forwarded one SIGINT), `[b601_rs] motors disabled`, `dora run` exited 0. No
fault or estop; the failure grep printed nothing. The gripper closed with nothing between the jaws.

#### P12a results (2026-12-07)

On the real B601-RS, the managed flow `b601_rs_sdk_real` (render id `36807926803477c9`), this package at `7b171b0`
(the node unchanged since `b042173`), dora-moveit `aaa8af1`, the Open Robot SDK at open-robot-stack `bba4d77`:

```bash
dora-moveit-render --package . --package builtin:arm_command --workspace build/ws \
    --adapter b601_rs_real --app arm_command --name b601_rs_sdk_real \
    --set ARM_COMMAND_WORKSPACE=0.15,-0.25,0.032,0.50,0.25,0.50 \
    --set ARM_API_APP_PORT=off --set ARM_API_OPERATOR_PORT=9988 \
    --set ARM_EXEC_CONFIG=/run/user/1000/b601-sdk/arm_exec_config.json
```

The SDK's robot-exec/2 gateway ran in the test driver's process; its ArmProvider sent arm-exec/2 over UDP to
`arm_command` on port 9990. The config file with the token was written to a new directory in the user's tmpfs (0600)
just before the flow started and removed once `arm_command` was ready; dora's environment did not carry the token.
The driver waited before every step until the user, at the arm with a hand on the 48 V switch, pressed Enter alone
after the step's prompt; any other key, Ctrl-C or the end of input stopped the run the same way: the SDK's stop of
the whole robot, then one SIGINT to `dora run`. Stop evidence: `max_age` 500 ms, window 250 ms, gap 100 ms,
stillness 0.01 rad; health and lease TTL 1 s, renewed every 250 ms. Enabled at 27 C.

**Run 1** (`build/real/p12a-sdk-20261207-161357`): S1-S5 passed. S6a, `arm_relative` dy +0.05, succeeded with the
joints within 0.0088 rad of the plan's end, but the tool moved `[0.0002, 0.0481, -0.0056]` m: 0.6 mm outside the
driver's own check of ±0.005 m, set from the fake arm's precision. The driver stopped as on any failure: the SDK's
stop, one SIGINT, the arm lowered onto its stops in 3.7 s, `motors disabled`, exit 0. Under gravity joints 3 and 4
end about 0.006 rad low, inside the arrival tolerance (0.04 rad); at the tool that is a few millimetres (by the
forward kinematics, -3.1 and -1.6 mm in z at S6a). The check was widened to ±0.015 m on the real arm (the fake arm
keeps ±0.005 m): it is there to catch a wrong frame, sign or size, not the arm's tracking.

**Run 2** (`build/real/p12a-sdk-20261207-162856`): **36/36 PASS**. Times are the task's, from its submit to its end.

| Step | What | Result |
|---|---|---|
| S0 | the checks before power: the reviewed render, the ports free, no token directory, a terminal | pass |
| S1 | start the flow: the motors enabled at rest | `arm_command` ready in 1.7 s, latched, epoch 1; `enabled=True`, no fault; the config file removed |
| S2 | describe | an arm and gripper robot; its capabilities equal the offline pin (`359a8cac8f91`) and the backend's |
| S3 | the startup's revoke, evidence and rearm | armed in 0.53 s; the arm moved 0.0004 rad |
| S4, S5 | `arm_named` `home`, `ready` | `succeeded`, 1.79 / 2.09 s; joints within 0.0081 / 0.0100 rad |
| S6a-d | `arm_relative` 5 cm left, back, right, back (frame `b601_base`) | `succeeded`, 1.89-2.00 s; joints within 0.0084-0.0137 rad; the tool moved 45.2-47.8 mm along y, up to 6.0 mm in z |
| S7a-d | 5 cm up, back, down, back | `succeeded`, 1.38-1.74 s; joints within 0.0046-0.0117 rad; the tool moved 45.8-54.1 mm along z, under 1 mm across |
| S8 | `plan_only` `arm_joints` `-0.95 0.52 0.36 0.16 0 0` (P11's refused move) | `failed`: backend `ABORTED` `workspace`, `executed: false`, 0.31 s; the arm did not move |
| S9 | `plan_only` `arm_named home` | `succeeded`, not executed; the arm did not move |
| S10a, b | the gripper to 0.0, then 1.0, nothing between the jaws | `succeeded`, `reached` at 0.017 / 0.980, 1.68 / 1.69 s |
| S11 | `home` from `ready`, the arm's stop 0.3 s into the move | `stop()` returned in 106 ms; the task cancelled, confirmed 0.97 s later; backend `CANCELED`; the arm still in the 0.5 s after |
| S12 | `arm_named home` | `succeeded`, 2.04 s; joints within 0.0069 rad |
| S13 | the exit | the SDK's stop of the whole robot, then one SIGINT: `motors disabled`, exit 0, no process left; the token in no file |

After each of the 14 tasks that ended (S4-S8, S10, S12), the SDK proved the arm's stop and rearmed it before the
next step, 0.99-1.60 s each. The arm's stop evidence was 210-223 ms old at each rearm (`max_age` 500 ms). One arm
scope proof was refused (its stop window too short: the SDK's known G4) and the next passed. When the SDK received
the stop evidence, its window had ended 41.9 ms before for the joints (median; at most 52.4 ms) and 86.5 ms for
the gripper (at most 148.8 ms), each within about 20 ms. The motors reached 40 C, the gripper 27 C. No fault or
estop. Not run on the real arm: the operator's estop through the SDK, the gripper on an object, Octos (P12b).

#### P12b results (2026-12-07)

On the real B601-RS, P11's command flow `b601_rs_command_real` (render id `1b29907c948f07a1`, the measured box), this
package at `a36b235` (the node unchanged since `b042173`), dora-moveit `aaa8af1`. Octos `be97072` (`octos chat`, the
model `claude-opus-5-5`) ran with a skill for this arm: seven tools (the status, the named poses, a relative move of
at most 5 cm, joints, the gripper, stop, estop), Octos' shell, file and network tools denied. The skill's tools call
the octos-robot-skills bridge (`2ac146e`, HTTP on 127.0.0.1:8776, MCP off), which drives moveit-arm-dora-node 0.2.0
(`143230a`), the client of arm_api's app port 9989. Every motion of the arm or the gripper the skill would execute
first goes to a gate at the arm: a terminal that shows the move (its direction in the base frame, its parameters, the
plan, the arm_api run it reaches) and executes it only on Enter alone; any other key, no answer within 60 s or a
closed terminal refuses it, and any key during the move sends a stop to arm_api's operator port 9988. The gate starts
only when arm_api answers on that operator port and asks only for the arm_api run the bridge drives. The skill, the
gate and their launcher are a kit outside this repository; the LLM's API key was only in the chat's environment and
is in no file.

**Run 1** (`build/real/p12b-octos-20261207-201118`): no move. The first request (5 cm up) reached the gate while the
gate's terminal was not on screen and was refused after 60 s without an answer. Then the operator's estop, typed in
advance in the tmux pane beside the gate, was entered, most likely by mistake (the focus on that pane, not the
gate's): `estop` issued and confirmed, the arm held where it was. One Ctrl-C: `motors disabled`, exit 0; a request
sent after that was refused while planning (arm_api down). For run 2 the estop moved to a tmux window of its own, and
the gate's pane got the window's whole width, its border marking the focus.

**Run 2** (`build/real/p12b-octos-20261207-203512`):

| Step | What | Result |
|---|---|---|
| R1 | start the command flow with `tools/run_real.sh` | the motors enabled at rest, no fault, 28 C |
| R2 | the bridge, the gate and the chat; the chat asked for the status | the bridge's checks passed (the render, the description `359a8cac8f91`, the box); the gate tied to the arm_api run the bridge describes; one `b601_status` call, the arm not moved |
| R3 | in the chat: 3 cm up, to execute | one `b601_move_relative` (`z`, 0.03 m); the gate showed `上 3 cm` (`dz` 0.03) and the plan (4 points, 0.797 s, at most 0.128 rad per joint); approved with Enter; `SUCCEEDED` in about 1 s; the tool moved `[0.0007, 0.0001, 0.0265]` m (joint 3 ended 0.005 rad below the plan's end), up as seen at the arm, and stayed still over the next 8 s |
| R8 | the exit | one Ctrl-C: the arm lowered onto its stops in 1.0 s, `motors disabled`, exit 0; no process left, the ports free, the key in no file |

The user ended the bring-up after this move and counted P12b as passed. Not run on the real arm through Octos: `home`
and `ready`, the 5 cm steps, the gripper, the box's refusal and a stop in mid-move. On the fake arm all of them ran
through the same skill, bridge and gate (the kit's rehearsal, without an LLM), and `home`, `ready`, the 5 cm steps
and the gripper also from Octos with the LLM. With tmux's mouse on, a middle click pastes tmux's buffer into a pane:
text pasted into the gate before a request refuses that request (in run 2 the idle gate was restarted to drop it).

#### P12c results (2026-12-08)

On the real B601-RS, P12a's flow `b601_rs_sdk_real` (its reviewed render, sha256 `e8a28897…`), this package at
`0da6fb5` (the node unchanged since `b042173`), dora-moveit `aaa8af1` (the pin moved to `bb1b6e5` after this run), the
Open Robot SDK at open-robot-stack `6118f2b`. Octos (`octos chat`, the model `claude-opus-5-5`) reached the arm
through the SDK: a stdio MCP proxy with seven tools (the status, the named poses, a relative move, joints, the
gripper, stop, estop), the SDK's MCP adapter on 127.0.0.1:9991 with its robot-exec/2 gateway in process, its
ArmProvider sending arm-exec/2 over UDP 9990 to `builtin:arm_command` in managed mode (operator port 9988, the app
port off). Every rearm and every motion the proxy would execute first goes to a gate at the arm: it shows the request
and the plan and acts only on Enter alone; any other key, no answer within 25 s or a closed terminal refuses; a key
typed before the prompt is dropped; any key during a motion sends a stop to the operator port. The launcher, the
proxy and the gate are a kit outside this repository: the arm-exec token was only in a tmpfs file removed once
`arm_command` was ready, the adapter's token in a tmpfs file removed at the stop, the LLM's API key only in the
chat's environment, and none of them is in any file. One Ctrl-C in the launcher's pane stops everything: the
operator's stop, the SDK host, then one SIGINT to `dora run`.

**Run 1** (`build/real/p12c-20261208-152742`): the motors enabled at rest, no fault, arm-exec ready and latched; then,
before the chat started, a Ctrl-C reached the launcher's pane (most likely a click into that pane, then Ctrl-C): the
operator's stop, the host, one SIGINT, `motors disabled`, exit 0. Nothing moved.

**Run 2** (`build/real/p12c-20261208-153159`):

| Step | What | Result |
|---|---|---|
| R1 | the flow and the SDK host | the motors enabled at rest, no fault, 28 C; arm-exec ready, real, latched (`service_restart`), the description `359a8cac8f91` |
| R2 | the gate and the chat; the status only | the gate tied to the run arm-exec describes; one `b601_status` call, no gate request, the arm not moved |
| R3 | in the chat: plan `home`, not executed | first try: five rearm requests reached the gate and were refused without an answer (the keys went to another terminal), Octos repeating the call by itself; nothing moved. Then, with the chat restarted and asked to call once: the rearm approved at the gate, the plan `planned` (50 points, 0.28 s, at most 0.028 rad), not executed |
| R4 | `home`, then `ready`, to execute | `home`: approved at the gate (two Enters typed before the prompt dropped), executed in 0.27 s, every joint within 0.008 rad of 0, the arm rearmed by the proxy; `ready`: refused at the gate after 25 s without an answer (an Enter typed before the prompt dropped), not executed, not repeated |
| R10 | the exit | the chat ended, the gate closed, one Ctrl-C: the operator's stop, the host, one SIGINT, `motors disabled` in 2 s, exit 0; no process left, the ports free, the key and the tokens in no file; the motors at 41 C |

On the arm-exec/2 wire of run 2: four dispatches (three plans and one execution), each retired once, no
`retirement_unknown`; the kit's check of the stop evidence's age passed each time (no refusal for a short window).
Not run on the real arm, at the user's choice: `ready`, the 5 cm steps, the gripper, the box's refusal, a refusal at
the gate and a stop in mid-move (R5-R9). Through the same proxy, gate and SDK on the fake arm they passed: 36/36
scripted, and 31/31 driven by Octos with the LLM.

#### P12d results (2026-12-09)

On the real B601-RS, the settle stop on the merged code: this package at `fce7907` (the node unchanged since
`b042173`) with dora-moveit `442ff01` (the settle stop), the Open Robot SDK at open-robot-stack `7422409` (its PR #8:
the gateway takes the settle stop's evidence instead of revoking the domain after a success), and the flow
`b601_rs_sdk_real` rendered in that checkout (sha256 `abf73145…`: P12c's reviewed render `e8a28897…` line for line
but for the checkout's path and the render id). P12c's Octos chat (`octos chat`, the model `claude-opus-5-5`), stdio
MCP proxy, gate and launcher, with these pins; the tokens and the LLM's API key handled as in P12c, in no file.

One run (`build/real/p12d-20261209-094321`):

| Step | What | Result |
|---|---|---|
| R1 | the flow and the SDK host | the motors enabled at rest, no fault, 26 C; arm-exec ready, real, latched (`service_restart`) |
| R2 | the gate and the chat; the status only | one `b601_status` call, no gate request, the arm not moved |
| R4 | `ready`, to execute | one call: the rearm (`service_restart`) approved at the gate, then the plan (50 points, 1.58 s, at most 0.54 rad, joint 2) approved at the gate; executed (the executor: 50 waypoints, 1.73 s), `SUCCEEDED`, the stop `confirmed`; the result's measured joints, as Octos read them back, within 0.010 rad of `ready` (joint 4 the farthest) |
| R10 | the exit | the chat ended, the gate closed, one Ctrl-C: the operator's stop, the host, one SIGINT; the arm lowered onto its stops in 3.3 s, `motors disabled`, exit 0; the key and the tokens in no file; the motors at most 38 C (the gripper 27 C) |

R3 (a plan-only `home`) was not run: the rearm came with the move's own call.

On the arm-exec/2 wire: two dispatches (the plan shown at the gate, then the execution), each retired once, no
`retirement_unknown`. The execution's retire sent the settle stop (`dora.log`: the fence stop `issued`, then
`confirmed`, within the second of `SUCCEEDED`), and positive stop evidence came **0.565 s** after `SUCCEEDED` (the P12c
kit's `tools/settle_metrics.py`): no `NO_FENCE_STOP`, no revoke, no rearm, the domain usable at once. P12c's run 2
(`aaa8af1`, open-robot-stack `6118f2b`) measured the same way: `NO_FENCE_STOP`, positive evidence after 1.28 s, then a
revoke and a rearm, usable again after 2.10 s. The only later revoke came 22.7 s after the success, when the chat
ended and the proxy released its SDK session. Not part of this quick check on the real arm: the 5 cm steps, the
gripper, the box's refusal, a refusal at the gate and a stop in mid-move (R5-R9). On the fake arm with this stack
(no hardware) the P12c kit's scripted run passed 36/36 twice (after its 10 executed successes the arm usable again
after a median 0.56 s, no `NO_FENCE_STOP`, no rearm), and `dora-moveit-check arm-exec` 15/15.

## Known limits

- **Plan in free space only.** dora-moveit's OMPL planner checks collisions with a built-in kinematic model
  that is not this arm's, so the dataflows use `PLANNER_TYPE=simple` (straight lines in joint space, no
  collision checks).
- The MuJoCo model has no self-collision (the convex hulls of neighbouring links overlap); the arm collides with
  the floor only.
- **The gripper on the real arm: bring-up P9-P12a only so far.** Calibrated and tuned with motor 7 alone (P9,
  `tools/gripper_check.py`), then driven by L1's `ee_*` scenarios (P10), by `gripper_close` / `gripper_open` in
  the command flow (P11) and through the Open Robot SDK (P12a), each time with nothing between the jaws: it has not
  closed on an object on the real arm (`blocked` and the squeeze are tested on the fake arm only). The lowest effort
  that passed is 0.5. The simulation has no gripper.
- **A gripper left enabled at exit.** Motor 7 is disabled only with the arm at rest (rule 4 of
  [The gripper](#the-gripper)). When the exit cannot bring the arm to rest (after an estop or a hardware fault, a
  lowering that stopped, an arm still sinking, a bus error), motor 7 is left enabled holding its last target (the
  squeeze after `blocked`: about 0.41 Nm at the default effort; damping after its own fault), unsupervised, as the
  joints are left damping by the arm's own exit (`joints left damping (kp 0), gripper holding`): take the object
  out, support the arm, cut the 48 V.
- **No squeeze after an early stop.** A stop, an estop or dora's STOP that comes while a close presses on an
  object, before the close ended `blocked`, holds the opening measured then: about zero squeeze, so the object can
  slip (also during the exit's lowering).
- **A pushed jaw latches the arm.** With the hold fixed (at a target or a contact), jaws pushed open more than 0.3
  for about 0.5 s fault `tracking_error:gripper`, and by rule 2 the whole arm damps.
- **A relative move ends a few millimetres off at the tool.** The arm stops within its arrival tolerance
  (0.04 rad), and under gravity joints 3 and 4 end up to about 0.014 rad low: in P12a a 5 cm step moved the tool
  45-54 mm along its axis and up to 6 mm across ([results](#p12a-results-2026-12-07)), in P12b a 3 cm step up
  26.5 mm ([results](#p12b-results-2026-12-07)).
- **Octos on the real arm: three moves so far.** P12b executed one relative move through Octos and its gate, P12c
  `home` and P12d `ready` through the SDK's MCP adapter and its gate; the gripper, the box's refusal and a stop in
  mid-move ran through Octos and a gate on the fake arm only. Octos repeats a call that was refused or not answered (its
  Anthropic adapter drops the tool results from the history); the gate refuses each repeat that nobody approves. The skill and the gate are outside this repository. A STOP of the bridge flow by dora while a request is in
  flight ends the octos-robot-skills bridge (`2ac146e`) by SIGKILL after 15 s, the flow exiting 1;
  moveit-arm-dora-node still stops the move (seen on the fake arm).
- The velocity a RobStride motor reports does not match the derivative of its position in scale or sign (noted
  in the vendor's code). `arm_joint_state` reports `velocity: null`; stillness is judged from positions.
- `release` while a hardware fault is still present is answered `done` with the estop still set (the latch is
  applied again at once); the contract would also allow `refused`.

## Why not Seeed's LeRobot plugin

It runs this arm, but for this use: `disconnect()` moves the arm to zero, `connect()` enables the motors, joint
directions are applied to commands but not to the positions it reads, and a motor that does not answer reads
as 0. The node uses motorbridge directly with the plugin's IDs, models and gains.

## License

Apache License 2.0 (see [LICENSE](LICENSE)). The vendor URDF and meshes are not part of this repository; they
stay under the vendor's licence in its own repository.
