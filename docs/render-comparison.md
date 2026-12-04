# Rendered flows against the hand-written ones

From package manifest 1.1 on, this package's dataflows are rendered by dora-moveit's renderer
(`tools/render/render.py`) from `dora_moveit_package.yaml`; the five hand-written `dataflows/*.yml` and the thin
wrappers they started (`nodes/{arm_gate,planning_scene,planner,ik_solver,trajectory_executor,mujoco_sim}.py`) are
deleted. Before deleting them, each hand-written flow was compared with its rendered preset by dora-moveit's
semantic comparison (`tools/render/compare.py`: nodes matched by id, paths resolved, a thin wrapper of a core node
equal to `-m dora_moveit.nodes.<node>`, inputs, outputs and env compared, order and comments ignored). This file is
the record: every difference, and why it is accepted.

- Hand-written side: `dataflows/<flow>.yml` as on this repository's commit `c92ba0b` (unchanged since before the
  real-arm steps P5-P8, so `b601_rs_real_full.yml` is the flow P8 ran on node `99e470e`).
- Rendered side: `render.py --package . --workspace build/ws --flow <flow>` with this manifest, dora-moveit
  `dd41976` (branch `feat/a3-render-conformance`), dora 1.1.0.
- Command: `python <dora-moveit>/tools/render/compare.py dataflows/<flow>.yml build/ws/flows/<flow>/<flow>.gen.yml`
  (hand-written first).

## Result

| Flow | Differences | Verdict |
|---|---|---|
| `b601_rs_real` | 1: `app: env.APP_PROBE` (D1) | same behaviour |
| `b601_rs_real_full` | 1: `app: env.APP_PROBE` (D1) | same behaviour |
| `b601_rs_fake` | 2: `app: env.APP_PROBE` (D1), `app: env.APP_ARRIVAL_TOLERANCE` (D2) | same behaviour |
| `b601_rs_sim` | 5: D1, D2, `arm: target` (D3), `arm: outputs.joint_positions`, `arm: outputs.joint_velocities` (D4) | same behaviour |
| `b601_rs_read` | the app's node id (D5); with it renamed, **0** | same behaviour |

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

## Not counted as differences

**Variables only the renderer writes, at the value the core node uses anyway** (`compare.py` lists them as
`pinned default`), in the four flows with the backbone: `DORA_MOVEIT_CONTRACTS` (the contracts directory of the
dora-moveit that renders) on every core node; `ROBOT_CONFIG_MODULE: ""` (counts as unset) on `planning_scene`,
`planner`, `ik_solver` and `trajectory_executor`; `IK_SOLVER_TYPE: tracik` on `ik_solver`; and on
`trajectory_executor` `ARM_CONTROLLER_TIMING: exact`, `EXEC_VELOCITY_SCALE: 0.5`, `EXEC_ACCEL_SCALE: 0.5`,
`ARRIVAL_TIMEOUT_S: 2.0`, `SETPOINT_EXPIRY_S: 0.1`, `START_LIMIT_TOLERANCE: 0.05`, plus `ARRIVAL_TOLERANCE: 0.02`
in the fake and simulation flows (the real flows set 0.04, as the hand-written ones did). Written out, a value left
in the shell can no longer change them.

**Interpreter.** The hand-written flows had `path: ../nodes/<x>.py`, run by the Python dora picks; the rendered
ones run every Python node with the interpreter that rendered (`path: <python>`, `args: <file>` or
`-m <module>`). `compare.py` counts the two as the same node.

## Reproduce

```bash
git checkout c92ba0b -- dataflows nodes          # the hand-written flows and the wrappers they started
for f in b601_rs_real b601_rs_real_full b601_rs_fake b601_rs_sim b601_rs_read; do
  python <dora-moveit>/tools/render/render.py --package . --workspace build/ws --flow $f
  python <dora-moveit>/tools/render/compare.py dataflows/$f.yml build/ws/flows/$f/$f.gen.yml
done
git restore --source=HEAD --staged --worktree -- dataflows nodes   # back to this commit
```
