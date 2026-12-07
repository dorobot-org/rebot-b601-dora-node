#!/usr/bin/env python3
"""Bring-up step P9.3: the first powered gripper moves, small and at low force. POWERS MOTOR 7 ONLY.

Only motor 7 is put on the bus: the arm's motors (1-6) are never added to the motorbridge controller, so nothing is
sent to them, not even a read; they stay off, the arm resting where P9.1-P9.2 left it. Motor 7 is enabled and disabled
by its own enable / disable (frames addressed to it; it answers the disable), never by the controller-wide calls.

Before enabling (any failure: REFUSED, nothing enabled): the hardware config must say `gripper.calibrated: true`
(P9.1); motor 7 must answer, below the temperature limit, and read within GRIPPER_START_TOL (0.15) of 0..1 (the
node's own enable check); every target must be in 0..1, and each step (from the reading, then between targets) at
least MIN_STEP (0.05, a motion to see) and at most MAX_STEP (0.25) of opening; the effort in 0..1; the pause in
0..MAX_PAUSE_S s.

Then it enables motor 7, holds where it reads (the reading itself, unclipped: no motion) for HOLD_S, and moves to
each target in turn with the node's own GripperMotor (the command ramps at max_speed and never leads the measured
opening by more than max_lead; link, temperature and tracking faults as in the node), at the given effort (default
0: kp_min, the lowest force), holding --pause s at each. The step's result is judged by dora-moveit's GripperCore,
as the node judges a gripper command: `reached` (within reached_tol), `blocked` (ranged less than stall_eps for
stall_s, once it moved or after the start grace) or `timeout`; after the pause the reading must still be within
reached_tol of the target. Per step it prints the result, the largest lead of the command over the measurement and
the torque it makes (kp x lead x stroke, Nm); a failed step also the gap left and the torque at the stop.
The first failure ends the run: a fault damps motor 7 (kp 0) first. The end, whatever it is (done, failure, fault,
an error, Ctrl-C, SIGTERM, SIGHUP), disables motor 7: the jaws go limp. The first SIGINT / SIGTERM / SIGHUP ends the
check; every later one, and any once the disable has begun, is ignored (one Ctrl-C press can arrive as several).

Prints `gripper_check: PASS (...)` (the start hold still within START_STILL, every step reached and settled, no fault,
the disable answered), `gripper_check: FAIL (...)` or `gripper_check: REFUSED (...)` (nothing was enabled), always
as the last line; exit 0, 1, 2. Which way the jaws moved is checked by the person at the arm: a lower opening closes
them.

Usage: python tools/gripper_check.py [--targets 0.9,0.8,0.9,1.0] [--effort 0] [--pause 1] [--hw config/b601_rs.hw.yaml]
Needs can0 up at 1 Mbit/s (see README) and the 48 V on.
"""

import argparse
import json
import signal
import time
from dataclasses import replace
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]

HOLD_S = 1.0  # s: hold where it reads before the first step
START_STILL = 0.05  # opening: the reading may move at most this much during that hold
MIN_STEP = 0.05  # opening: the smallest step (a motion the person can see, not "reached" where it stands)
MAX_STEP = 0.25  # opening: the largest step (from the reading, or between targets)
MAX_PAUSE_S = 10.0  # s: the longest --pause
STEP_MARGIN_S = 1.5  # s: a step times out after its ramp (|step| / max_speed) plus this
SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


class _Motor7Only:
    """motorbridge's controller as the gripper-only bus uses it: ``enable_all`` / ``disable_all`` are motor 7's own
    ``enable`` / ``disable`` (frames addressed to motor 7; it answers the disable), whatever the controller-wide calls
    of motorbridge's library would address."""

    def __init__(self, ctrl, motor):
        self._ctrl, self._motor = ctrl, motor

    def enable_all(self):
        self._motor.enable()

    def disable_all(self):
        self._motor.disable()

    def poll_feedback_once(self):
        self._ctrl.poll_feedback_once()

    def close(self):
        self._ctrl.close()


def gripper_bus(hw, counter=None):
    """A motorbridge bus with motor 7 alone: the hardware config's joints are left out (the controller knows no other
    motor), and motor 7 is enabled and disabled by its own calls (``_Motor7Only``)."""
    from b601_rs_node.bus import GRIPPER, MotorBridgeBus

    class GripperBus(MotorBridgeBus):
        def open(self):
            super().open()
            self.ctrl = _Motor7Only(self.ctrl, self.motors[GRIPPER])

    return GripperBus(replace(hw, motors=()), counter=counter, gripper=True)


class _Interrupts:
    """SIGINT / SIGTERM / SIGHUP during the check: the first raises KeyboardInterrupt, once; every later one, and any
    once ``closing`` is set (the disable has begun), is ignored."""

    def __init__(self):
        self.name = None
        self.closing = False

    def __call__(self, signum, frame):
        if self.name is not None or self.closing:
            return
        self.name = signal.Signals(signum).name
        raise KeyboardInterrupt


def run(hw, targets, effort=0.0, pause=1.0, out=print, bus=None, clock=time.monotonic, sleep=time.sleep):
    """The check (module docstring). Returns {verdict: PASS | FAIL | REFUSED, reason, start, start_moved, steps:
    [{target, start, end (when judged), result, seconds, lead, torque_nm, gap, torque_end_nm, fault, settled
    (reached: after the pause)}]}."""
    from b601_rs_node.bus import GRIPPER
    from b601_rs_node.gripper import GRIPPER_START_TOL, GripperMotor
    from dora_moveit.controller.end_effector_core import GripperCore

    res = {"verdict": "REFUSED", "reason": "", "start": None, "start_moved": None, "steps": []}
    g = hw.gripper
    why = _refusal(hw, targets, effort, pause)
    if why:
        out(_verdict(_end(res, "REFUSED", why)))
        return res
    bus = gripper_bus(hw) if bus is None else bus
    period = 1.0 / hw.control_hz
    gm = GripperMotor(bus, g, hw.max_temperature_c, hw.stale_feedback_ticks, hw.tracking_breach_ticks,
                      period=period, start_tol=GRIPPER_START_TOL)
    kp = g.kp_min + (g.kp_max - g.kp_min) * effort
    stroke = abs(g.open_pos - g.closed_pos)
    ints = _Interrupts()
    previous = {}  # the handlers replaced: put back last, after the verdict
    enabled = False  # from the enable attempt on: motor 7 may be on
    try:
        try:
            for s in SIGNALS:  # in the try: off the main thread this raises ValueError, a REFUSED like any error
                previous[s] = signal.getsignal(s)  # noted first: a signal as the new one goes in leaves none behind
                signal.signal(s, ints)
            bus.open()
            bus.request(GRIPPER)  # motors off: a disable frame, answered with a status frame
            bus.poll()
            if not gm.measure() or not gm.fresh:
                return _end(res, "REFUSED", f"motor {g.can_id} does not answer: check the 48 V, CAN and its id")
            fault = gm.read(clock())
            if fault:
                return _end(res, "REFUSED", f"{fault} ({gm.fault_detail})")
            try:
                gm.check_start()
            except RuntimeError as e:
                return _end(res, "REFUSED", str(e))
            start = res["start"] = gm.raw_opening
            why = _step_refusal(start, targets)
            if why:
                return _end(res, "REFUSED", why)
            out(f"[gripper_check] motor {g.can_id} reads opening {start:.3f} (motor {g.to_motor(start):+.4f} rad), "
                f"{gm.temp_c:.1f} C; config open_pos {g.open_pos:+.4f}, closed_pos {g.closed_pos:+.4f} "
                f"(stroke {stroke:.3f} rad)")
            steps = " -> ".join(f"{t:.3f}" for t in [start] + targets)
            out(f"[gripper_check] effort {effort:.2f}: kp {kp:.1f}, kd {g.kd}; torque bound while moving kp x "
                f"max_lead x stroke = {kp * g.max_lead * stroke:.2f} Nm; steps {steps}")
            core = GripperCore(gm.opening, reached_tol=g.reached_tol, stall_eps=g.stall_eps, stall_s=g.stall_s)
            gm.reset_stale()
            bus.set_mode_mit()
            gm.hold(start, effort)
            enabled = True
            bus.enable_all()
            gm.send(clock())
            out(f"[gripper_check] ENABLED motor {g.can_id} only (joints 1-6 not on the bus), holding at {start:.3f}")
            moved, fault = _hold(bus, gm, core, clock, sleep, period, HOLD_S, start)
            res["start_moved"] = moved
            if fault:
                return _end(res, "FAIL", fault)
            out(f"[gripper_check] start hold {HOLD_S:.1f} s: moved at most {moved:.3f} (limit {START_STILL})")
            if moved > START_STILL:
                return _end(res, "FAIL", f"start hold: moved {moved:.3f} (limit {START_STILL})")
            for k, target in enumerate(targets, 1):
                step = _step(bus, gm, core, clock, sleep, period, k, target, effort, kp, stroke)
                res["steps"].append(step)
                fault = step["fault"]
                if step["result"] == "reached":  # hold at the target for the pause, then read where it settled
                    _, fault = _hold(bus, gm, core, clock, sleep, period, pause, None)
                    step["settled"] = gm.raw_opening
                elif step["result"] == "blocked":
                    gm.hold(gm.raw_opening, effort)  # no squeeze on whatever stopped it
                    gm.send(clock())
                way = "closing" if target < step["start"] else "opening"
                settled = f", {step['settled']:.3f} after {pause:.1f} s" if "settled" in step else ""
                out(f"[gripper_check] step {k}/{len(targets)}: {step['start']:.3f} -> {target:.3f} ({way} "
                    f"{abs(target - step['start']):.3f}): {step['result']} {step['end']:.3f} in {step['seconds']:.2f} s"
                    f"{settled}; lead max {step['lead']:.3f} ({step['torque_nm']:.2f} Nm); {gm.temp_c:.1f} C")
                if step["result"] != "reached":
                    return _end(res, "FAIL", f"step {k} {step['result']} at {step['end']:.3f}, target {target:.3f}, "
                                f"gap {step['gap']:.3f} ({step['torque_end_nm']:.2f} Nm at the stop)"
                                + (f": {fault}" if fault else ""))
                if fault:
                    return _end(res, "FAIL", fault)
                if abs(step["settled"] - target) > g.reached_tol:
                    return _end(res, "FAIL", f"step {k} settled at {step['settled']:.3f}, target {target:.3f} "
                                f"(more than {g.reached_tol} away after the pause)")
            return _end(res, "PASS", f"{len(targets)}/{len(targets)} reached, start hold still, no fault")
        except KeyboardInterrupt:
            return _end(res, "FAIL" if enabled else "REFUSED", f"interrupted ({ints.name or 'Ctrl-C'})")
        except Exception as e:  # reported as the verdict; motor 7 is disabled below all the same
            return _end(res, "FAIL" if enabled else "REFUSED", f"{type(e).__name__}: {e}")
        finally:
            ints.closing = True  # first, before any call: no signal from here on, the disable always runs
            sent, why_not = _close(bus)
            if enabled and sent:
                out(f"[gripper_check] motor {g.can_id} disabled")
            elif enabled:
                out(f"[gripper_check] WARNING: the disable did not reach motor {g.can_id}{why_not}: cut the 48 V")
                _end(res, "FAIL", (res["reason"] + "; " if res["reason"] else "") +
                     f"the disable did not reach motor {g.can_id}{why_not}")
            if ints.name and "interrupted" not in res["reason"]:  # interrupted inside an except clause above
                _end(res, "FAIL" if enabled else "REFUSED",
                     (res["reason"] + "; " if res["reason"] else "") + f"interrupted ({ints.name})")
            out(_verdict(res))  # the last line, after the disable
    except KeyboardInterrupt:  # the first signal inside an except clause above: the finally ran, the verdict is out
        return res
    finally:
        for s, h in reversed(previous.items()):  # SIGINT's last: a late one (Python's handler raises) leaves no other
            if signal.getsignal(s) is ints:  # only where it went in (off the main thread none did)
                signal.signal(s, h if h is not None else signal.SIG_DFL)


def _close(bus):
    """Disable motor 7 and close the bus. Returns (answered, why not). Signals are ignored by then (``closing``)."""
    try:
        return bool(bus.close()), ""
    except Exception as e:
        return False, f" ({type(e).__name__}: {e})"


def _refusal(hw, targets, effort, pause):
    g = hw.gripper
    if g is None:
        return "the hardware config has no gripper section"
    if not g.calibrated:
        return "gripper.calibrated is false: calibrate first (P9.1, tools/read_state.py --gripper)"
    if not targets:
        return "no target"
    if any(not 0.0 <= t <= 1.0 for t in targets):
        return f"a target outside 0..1: {targets}"
    if not 0.0 <= effort <= 1.0:
        return f"effort {effort} outside 0..1"
    if not 0.0 <= pause <= MAX_PAUSE_S:
        return f"pause {pause} outside 0..{MAX_PAUSE_S} s"
    return ""


def _step_refusal(start, targets):
    prev = start
    for t in targets:
        d = abs(t - prev)
        if d > MAX_STEP + 1e-9:
            return f"a step of {d:.3f} ({prev:.3f} -> {t:.3f}), more than {MAX_STEP}: add targets between"
        if d < MIN_STEP - 1e-9:
            return f"a step of {d:.3f} ({prev:.3f} -> {t:.3f}), smaller than {MIN_STEP}: nothing to see"
        prev = t
    return ""


def _tick(bus, gm, core, clock):
    """One control period: read, judge, send. GripperCore (once there is one) gets every reading, as the node feeds
    it: a step's command then finds the gripper where it settled. Returns a fault (after a damp frame) or None."""
    bus.poll()
    gm.measure()
    now = clock()
    fault = gm.read(now)
    if fault:
        gm.damp()
        gm.send(now)
        return f"FAULT {fault} ({gm.fault_detail})"
    if core is not None:
        core.on_measure(gm.opening, now)
    gm.send(now)
    return None


def _hold(bus, gm, core, clock, sleep, period, seconds, ref):
    """Run the current setting for `seconds`. Returns (largest |reading - ref|, or 0 without ref; fault or None)."""
    moved, end = 0.0, clock() + seconds
    while clock() < end:
        sleep(period)
        fault = _tick(bus, gm, core, clock)
        if fault:
            return moved, fault
        if ref is not None:
            moved = max(moved, abs(gm.raw_opening - ref))
    return moved, None


def _step(bus, gm, core, clock, sleep, period, k, target, effort, kp, stroke):
    """One step: the command to GripperCore (the node's judge) and to the motor, then ticks until GripperCore says
    reached or blocked, a fault, or the deadline."""
    cfg = gm.cfg
    start, t0 = gm.raw_opening, clock()
    deadline = t0 + abs(target - start) / cfg.max_speed + STEP_MARGIN_S
    core.on_command(json.dumps({"id": f"gripper_check_{k}", "position": target, "effort": effort}).encode(), t0,
                    latched=False)
    gm.move(target, effort)
    lead, result, fault = 0.0, "timeout", None
    while clock() < deadline:
        sleep(period)
        fault = _tick(bus, gm, core, clock)
        if fault:
            result = "fault"
            break
        lead = max(lead, abs(gm.cmd - gm.raw_opening))
        ee = core.status()
        if ee.state in ("reached", "blocked"):
            result = ee.state
            break
        if ee.state == "failed":
            result = f"refused ({ee.fault})"
            break
    end = gm.raw_opening
    return {"target": target, "start": start, "end": end, "result": result, "seconds": clock() - t0, "lead": lead,
            "torque_nm": kp * lead * stroke, "gap": abs(target - end),
            "torque_end_nm": kp * abs(gm.cmd - end) * stroke if gm.cmd is not None else 0.0, "fault": fault}


def _end(res, verdict, reason):
    res["verdict"], res["reason"] = verdict, reason
    return res


def _verdict(res):
    return f"gripper_check: {res['verdict']} ({res['reason']})"


def main(argv=None):
    from b601_rs_node.hwconfig import load_hw_config

    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--targets", default="0.9,0.8,0.9,1.0",
                   help=f"openings to move to in turn (1 open, 0 closed), each step {MIN_STEP}..{MAX_STEP} "
                        "(default %(default)s, from fully open)")
    p.add_argument("--effort", type=float, default=0.0, help="0..1; 0 = kp_min, the lowest force (default)")
    p.add_argument("--pause", type=float, default=1.0, help=f"s to hold at each target, 0..{MAX_PAUSE_S}")
    p.add_argument("--hw", type=Path, default=REPO / "config" / "b601_rs.hw.yaml")
    a = p.parse_args(argv)
    targets = [float(t) for t in a.targets.split(",") if t.strip()]
    res = run(load_hw_config(a.hw), targets, effort=a.effort, pause=a.pause)
    return {"PASS": 0, "FAIL": 1}.get(res["verdict"], 2)


if __name__ == "__main__":
    raise SystemExit(main())
