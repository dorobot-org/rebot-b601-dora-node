# Rendered flows against the hand-written ones

From package manifest 1.1 on, this package's dataflows are rendered by dora-moveit's renderer
(`dora-moveit-render`) from `dora_moveit_package.yaml`; the five hand-written `dataflows/*.yml` and the thin
wrappers they started (`nodes/{arm_gate,planning_scene,planner,ik_solver,trajectory_executor,mujoco_sim}.py`) are
deleted. Before deleting them, each hand-written flow was compared with its rendered preset by dora-moveit's
semantic comparison (`tools/render/compare.py`: nodes matched by id, paths resolved, a thin wrapper of a core node
equal to `-m dora_moveit.nodes.<node>`, inputs, outputs and env compared, order and comments ignored). This file is
the record: every difference, and why it is accepted.

- Hand-written side: `dataflows/<flow>.yml` as on this repository's commit `c92ba0b` (unchanged since before the
  real-arm steps P5-P8, so `b601_rs_real_full.yml` is the flow P8 ran on node `99e470e`).
- Rendered side: `render.py --package . --workspace build/ws --flow <flow>` with this manifest, dora-moveit
  `dd41976` (branch `feat/a3-render-conformance`, merged into master by PR #9, `c3190f6`), dora 1.1.0.
- Command: `python <dora-moveit>/tools/render/compare.py dataflows/<flow>.yml build/ws/flows/<flow>/<flow>.gen.yml`
  (hand-written first).

## Result

| Flow | Differences | Verdict |
|---|---|---|
| `b601_rs_real` | 3: `app: env.APP_PROBE` (D1), `arm: env.B601_GRAVITY` and `arm: env.B601_HW_CONFIG` (D6) | same behaviour |
| `b601_rs_real_full` | 3: `app: env.APP_PROBE` (D1), `arm: env.B601_GRAVITY` and `arm: env.B601_HW_CONFIG` (D6) | same behaviour |
| `b601_rs_fake` | 2: `app: env.APP_PROBE` (D1), `app: env.APP_ARRIVAL_TOLERANCE` (D2) | same behaviour |
| `b601_rs_sim` | 5: D1, D2, `arm: target` (D3), `arm: outputs.joint_positions`, `arm: outputs.joint_velocities` (D4) | same behaviour |
| `b601_rs_read` | the app's node id (D5); with it renamed, 2: `arm: env.B601_GRAVITY` and `arm: env.B601_HW_CONFIG` (D6) | same behaviour |

Everything else is equal in every flow: node ids, every input and its source (the timers too: arm tick 20 ms,
`arm_gate` 50 ms, `planning_scene` 1000 ms, `trajectory_executor` 20 ms), every output of the core nodes and the
app, and every env value the hand-written flows set, among them `B601_BUS`, `B601_ENABLE`, `ROBOT_DESCRIPTION` (by
content), `ARM_GATE_MODE: local`, `PLANNER_TYPE: simple`, `ARM_CONTROLLER_MODE: setpoint`, `APP_SCALE` (0.1 in
`b601_rs_real`, 1.0 elsewhere) and, in the two real flows, `ARRIVAL_TOLERANCE` and `APP_ARRIVAL_TOLERANCE` 0.04 (the
first now from the real adapter's `tolerances`, the second from the preset's `set`).

## The differences

**D1. `app: env.APP_PROBE: (missing) != '0'`** (the four flows with `joint_moves`). The renderer writes every
variable an app declares in `vars`, at its default when the preset does not set it. `"0"` is what
`apps/joint_moves.py` does with the variable unset (`probe_enabled`: only `"1"` turns the probe on). Behaviour
change, intended (dora-moveit's design: values written in the flow win over the shell's): an exported
`APP_PROBE=1` no longer turns the probe on; render with `--set APP_PROBE=1` instead (README, Running and P8).

**D2. `app: env.APP_ARRIVAL_TOLERANCE: (missing) != '0.02'`** (fake and simulation). Written for the same reason;
`0.02` is the app's own default (`ARRIVAL_TOLERANCE = 0.02` in `apps/joint_moves.py`), so the app judges arrival
exactly as before. The manifest's default is therefore `"0.02"` (dora-moveit's design example had `"0.04"` with the
simulation setting 0.02; the hand-written flows win), and the two real presets set `"0.04"`.

**D3. `arm: target: file:<package>/nodes/mujoco_sim.py != module:dora_mujoco.main`** (simulation). The wrapper was
`from dora_mujoco.main import main; main()`; the adapter now declares `module: dora_mujoco.main`, which runs the
same function (`dora_mujoco/main.py` ends in `if __name__ == "__main__": main()`) with the same interpreter, so the
wrapper is deleted with the core wrappers. The standalone L1 command in the README now passes
`--adapter "python -m dora_mujoco.main"`.

**D4. `arm: outputs.joint_positions` and `outputs.joint_velocities`: `'present' != (missing)`** (simulation).
dora-mujoco's legacy outputs; nothing in the flow reads them (the core reads `arm_joint_state` and `arm_status`),
so the manifest does not declare them (dora-moveit design, decision 10.4). dora-mujoco still sends them; dora
drops an output a node does not declare, as it already did with `actuator_controls` in the hand-written flow. The
rendered simulation flow was run (`MUJOCO_HEADLESS=1`): `done: 5/5 reached`, no error.

**D5. `print_state: node only in a`, `app: node only in b`** (read only). The renderer names the app node `app` in
every flow; the hand-written read flow called it `print_state`. Compared with the hand-written node renamed to
`app`: no differences (`arm` with only its 20 ms tick, `B601_BUS: motorbridge`, `B601_ENABLE: "0"`; the printer
with only `arm/arm_joint_state` and `arm/arm_status`). Its output lines still start `[print_state]` (the app prints
that prefix itself).

**D6. `arm: env.B601_GRAVITY: (missing) != '1'` and `arm: env.B601_HW_CONFIG: (missing) != '<package>/config/b601_rs.hw.yaml'`**
(the real and read flows; added after the first comparison, re-rendered with dora-moveit `95d2aab`: these two are
the only new differences in `b601_rs_real`, `b601_rs_real_full` and `b601_rs_read`). The node reads both
(`b601_rs_node/node.py`, `build_controller`): `B601_HW_CONFIG` selects the motor ids, gains, joint directions and
fault thresholds, and `B601_GRAVITY=0` turns off the gravity feedforward on a powered arm. The hand-written flows
left them to the shell. The real and read adapters now write and pin them (`pinned`), at the values the node
uses when they are unset: `@PKG@/config/b601_rs.hw.yaml`, which the renderer expands to the same file as the
node's default (`REPO / "config" / "b601_rs.hw.yaml"`), and `"1"` (any value but `"0"` keeps the feedforward on).
Behaviour change, intended: with a clean shell the arm runs exactly as before; a `B601_GRAVITY=0` or another
`B601_HW_CONFIG` left in the shell no longer reaches the real arm. No README step runs the real or read arm with
the feedforward off or another hardware config, so no extra adapter is needed. `tests/test_dataflows.py` pins
both (and the real flows' whole executor env).

## Not counted as differences

**Variables only the renderer writes, at the value the core node uses anyway** (`compare.py` lists them as
`pinned default`), in the four flows with the backbone: `DORA_MOVEIT_CONTRACTS` (the contracts directory of the
dora-moveit that renders) on every core node; `ROBOT_CONFIG_MODULE: ""` (counts as unset) on `planning_scene`,
`planner`, `ik_solver` and `trajectory_executor`; `IK_SOLVER_TYPE: tracik` on `ik_solver`; and on
`trajectory_executor` `ARM_CONTROLLER_TIMING: exact`, `EXEC_VELOCITY_SCALE: 0.5`, `EXEC_ACCEL_SCALE: 0.5`,
`ARRIVAL_TIMEOUT_S: 2.0`, `SETPOINT_EXPIRY_S: 0.1`, `START_LIMIT_TOLERANCE: 0.05`, plus `ARRIVAL_TOLERANCE: 0.02`
in the fake and simulation flows (the real flows set 0.04, as the hand-written ones did). From dora-moveit
`95d2aab` on, also `ROBOT_CONFIG_MODULE: ""` on the `joint_moves` app (its MoveGroup calls `load_config()` like the
core nodes; `compare.py` counts it as a pinned default on a MoveGroup app). Written out, a value left in the shell
can no longer change them.

**Interpreter.** The hand-written flows had `path: ../nodes/<x>.py`, run by the Python dora picks; the rendered
ones run every Python node with the interpreter that rendered (`path: <python>`, `args: <file>` or
`-m <module>`). `compare.py` counts the two as the same node.

## Reproduce

Render and compare only; never `dora run` a hand-written or rendered real or read flow for this. The record above
used dora-moveit `dd41976` (`tools/render/render.py` and `tools/render/compare.py` in its checkout). With the core
named in the README ([Core version](../README.md#core-version)) the four flows with the backbone show two more
differences, the `cartesian_trajectory` wiring that the renderer added after `dd41976`
(`trajectory_executor: inputs.cartesian_trajectory`, `app: outputs.cartesian_trajectory`; `joint_moves` does not
use it); `b601_rs_read` is unchanged.

```bash
# the hand-written flows and the wrappers they started (only files deleted since; nodes/b601_rs.py stays as it is)
WRAPPERS="nodes/arm_gate.py nodes/planning_scene.py nodes/planner.py nodes/ik_solver.py nodes/trajectory_executor.py nodes/mujoco_sim.py"
git checkout c92ba0b -- dataflows $WRAPPERS
for f in b601_rs_real b601_rs_real_full b601_rs_fake b601_rs_sim b601_rs_read; do
  dora-moveit-render --package . --workspace build/ws --flow $f
  python -m dora_moveit.render.compare_cli dataflows/$f.yml build/ws/flows/$f/$f.gen.yml
done
git rm -q --cached dataflows/*.yml $WRAPPERS && rm -f dataflows/*.yml $WRAPPERS   # back to this commit
```
