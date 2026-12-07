#!/usr/bin/env python3
"""Bring-up step P9.3: the first powered gripper moves, small and at low force. POWERS MOTOR 7 ONLY.

Only motor 7 is put on the bus: the arm's motors (1-6) are never added to the motorbridge controller, so nothing is
sent to them, not even a read; they stay off, the arm resting where P9.1-P9.2 left it.

Before enabling (any failure: REFUSED, nothing enabled): the hardware config must say `gripper.calibrated: true`
(P9.1); motor 7 must answer, below the temperature limit, and read within GRIPPER_START_TOL (0.15) of 0..1 (the
node's own enable check); every target must be in 0..1 and at most MAX_STEP (0.25) of opening from the reading or
from the target before it; the effort in 0..1.

Then it enables motor 7, holds where it reads (the reading itself, unclipped: no motion) for HOLD_S, and moves to
each target in turn with the node's own GripperMotor (the command ramps at max_speed and never leads the measured
opening by more than max_lead; link, temperature and tracking faults as in the node), at the given effort (default
0: kp_min, the lowest force), waiting --pause s at each. Per step it prints the measured opening and the step's
result: `reached` (within reached_tol), `blocked` (moved less than stall_eps for stall_s short of the target) or
`timeout`; the largest lead of the command over the measurement, and the torque it makes (kp x lead x stroke, Nm).
The first failure ends the run: a fault damps motor 7 (kp 0) first. The end, whatever it is (done, failure, fault,
Ctrl-C, an error), disables motor 7: the jaws go limp. Further Ctrl-C presses are ignored while it disables.

Prints `gripper_check: PASS (...)` (the start hold still within START_STILL, every step reached, no fault),
`gripper_check: FAIL (...)` or `gripper_check: REFUSED (...)`; exit 0, 1, 2. Which way the jaws moved is checked by
the person at the arm: a lower opening closes them.

Usage: python tools/gripper_check.py [--targets 0.9,0.8,0.9,1.0] [--effort 0] [--pause 1] [--hw config/b601_rs.hw.yaml]
Needs can0 up at 1 Mbit/s (see README) and the 48 V on.
"""

import argparse
import signal
import time
from dataclasses import replace
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]

HOLD_S = 1.0  # s: hold where it reads before the first step
START_STILL = 0.05  # opening: the reading may move at most this much during that hold
MAX_STEP = 0.25  # opening: the largest step (from the reading, or between targets)
STEP_MARGIN_S = 1.5  # s: a step times out after its ramp (|step| / max_speed) plus this


def gripper_bus(hw, counter=None):
    """A motorbridge bus with motor 7 alone: the hardware config's joints are left out, so the controller knows no
    other motor and its enable_all / disable_all reach motor 7 only."""
    from b601_rs_node.bus import MotorBridgeBus

    return MotorBridgeBus(replace(hw, motors=()), counter=counter, gripper=True)


def run(hw, targets, effort=0.0, pause=1.0, out=print, bus=None, clock=time.monotonic, sleep=time.sleep):
    """The check (module docstring). Returns {verdict: PASS | FAIL | REFUSED, reason, start, start_moved,
    steps: [{target, start, end (when judged), result, seconds, lead, torque_nm, fault, settled (reached: after
    the pause)}]}."""
    from b601_rs_node.bus import GRIPPER
    from b601_rs_node.gripper import GRIPPER_START_TOL, GripperMotor

    res = {"verdict": "REFUSED", "reason": "", "start": None, "start_moved": None, "steps": []}
    g = hw.gripper
    why = _refusal(hw, targets, effort)
    if why:
        out(_verdict(_end(res, "REFUSED", why)))
        return res
    bus = gripper_bus(hw) if bus is None else bus
    period = 1.0 / hw.control_hz
    gm = GripperMotor(bus, g, hw.max_temperature_c, hw.stale_feedback_ticks, hw.tracking_breach_ticks,
                      period=period, start_tol=GRIPPER_START_TOL)
    kp = g.kp_min + (g.kp_max - g.kp_min) * effort
    stroke = abs(g.open_pos - g.closed_pos)
    enabled = False  # from the enable attempt on: motor 7 may be on
    try:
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
        out(f"[gripper_check] effort {effort:.2f}: kp {kp:.1f}, kd {g.kd}; torque bound while moving kp x max_lead x "
            f"stroke = {kp * g.max_lead * stroke:.2f} Nm; steps {' -> '.join(f'{t:.3f}' for t in [start] + targets)}")
        gm.reset_stale()
        bus.set_mode_mit()
        gm.hold(start, effort)
        enabled = True
        bus.enable_all()
        gm.send(clock())
        out(f"[gripper_check] ENABLED motor {g.can_id} only (joints 1-6 not on the bus), holding at {start:.3f}")
        moved, fault = _hold(bus, gm, clock, sleep, period, HOLD_S, start)
        res["start_moved"] = moved
        if fault:
            return _end(res, "FAIL", fault)
        out(f"[gripper_check] start hold {HOLD_S:.1f} s: moved at most {moved:.3f} (limit {START_STILL})")
        if moved > START_STILL:
            return _end(res, "FAIL", f"start hold: moved {moved:.3f} (limit {START_STILL})")
        for k, target in enumerate(targets, 1):
            step = _step(bus, gm, clock, sleep, period, target, effort, kp, stroke)
            res["steps"].append(step)
            fault = step["fault"]
            if step["result"] == "reached":  # hold at the target for the pause, then read where it settled
                _, fault = _hold(bus, gm, clock, sleep, period, pause, None)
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
                return _end(res, "FAIL", f"step {k} {step['result']} at {step['end']:.3f}, target {target:.3f}"
                            + (f": {fault}" if fault else ""))
            if fault:
                return _end(res, "FAIL", fault)
        return _end(res, "PASS", f"{len(targets)}/{len(targets)} reached, start hold still, no fault")
    except KeyboardInterrupt:
        return _end(res, "FAIL", "interrupted (Ctrl-C)")
    except Exception as e:  # reported as the verdict; motor 7 is disabled below all the same
        return _end(res, "FAIL" if enabled else "REFUSED", f"{type(e).__name__}: {e}")
    finally:
        previous = signal.signal(signal.SIGINT, signal.SIG_IGN)  # one press can arrive as several SIGINTs
        try:
            sent = bus.close()  # disables motor 7 (the only motor on this bus)
        finally:
            signal.signal(signal.SIGINT, previous)
        if enabled:
            out(f"[gripper_check] motor {g.can_id} disabled" if sent else
                f"[gripper_check] WARNING: the disable did not reach motor {g.can_id}: cut the 48 V")
        out(_verdict(res))  # the last line, after the disable


def _refusal(hw, targets, effort):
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
    return ""


def _step_refusal(start, targets):
    prev = start
    for t in targets:
        if abs(t - prev) > MAX_STEP + 1e-9:
            return f"a step of {abs(t - prev):.3f} ({prev:.3f} -> {t:.3f}), more than {MAX_STEP}: add targets between"
        prev = t
    return ""


def _tick(bus, gm, clock):
    """One control period: read, judge, send. Returns a fault (after a damp frame) or None."""
    bus.poll()
    gm.measure()
    now = clock()
    fault = gm.read(now)
    if fault:
        gm.damp()
        gm.send(now)
        return f"FAULT {fault} ({gm.fault_detail})"
    gm.send(now)
    return None


def _hold(bus, gm, clock, sleep, period, seconds, ref):
    """Run the current setting for `seconds`. Returns (largest |reading - ref|, or 0 without ref; fault or None)."""
    moved, end = 0.0, clock() + seconds
    while clock() < end:
        sleep(period)
        fault = _tick(bus, gm, clock)
        if fault:
            return moved, fault
        if ref is not None:
            moved = max(moved, abs(gm.raw_opening - ref))
    return moved, None


def _step(bus, gm, clock, sleep, period, target, effort, kp, stroke):
    cfg = gm.cfg
    start, t0 = gm.raw_opening, clock()
    deadline = t0 + abs(target - start) / cfg.max_speed + STEP_MARGIN_S
    gm.move(target, effort)
    lead, window, result, fault = 0.0, [], "timeout", None
    while clock() < deadline:
        sleep(period)
        fault = _tick(bus, gm, clock)
        if fault:
            result = "fault"
            break
        now, raw = clock(), gm.raw_opening
        lead = max(lead, abs(gm.cmd - raw))
        if abs(raw - target) <= cfg.reached_tol:
            result = "reached"
            break
        window = [(t, r) for t, r in window if t >= now - cfg.stall_s] + [(now, raw)]
        if now - t0 >= cfg.stall_s and max(r for _, r in window) - min(r for _, r in window) < cfg.stall_eps:
            result = "blocked"
            break
    return {"target": target, "start": start, "end": gm.raw_opening, "result": result, "seconds": clock() - t0,
            "lead": lead, "torque_nm": kp * lead * stroke, "fault": fault}


def _end(res, verdict, reason):
    res["verdict"], res["reason"] = verdict, reason
    return res


def _verdict(res):
    return f"gripper_check: {res['verdict']} ({res['reason']})"


def main(argv=None):
    from b601_rs_node.hwconfig import load_hw_config

    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--targets", default="0.9,0.8,0.9,1.0",
                   help="openings to move to in turn (1 open, 0 closed), each step at most %(default)s" % {
                       "default": MAX_STEP})
    p.add_argument("--effort", type=float, default=0.0, help="0..1; 0 = kp_min, the lowest force (default)")
    p.add_argument("--pause", type=float, default=1.0, help="s to hold at each target")
    p.add_argument("--hw", type=Path, default=REPO / "config" / "b601_rs.hw.yaml")
    a = p.parse_args(argv)
    targets = [float(t) for t in a.targets.split(",") if t.strip()]
    res = run(load_hw_config(a.hw), targets, effort=a.effort, pause=max(a.pause, 0.0))
    return {"PASS": 0, "FAIL": 1}.get(res["verdict"], 2)


if __name__ == "__main__":
    raise SystemExit(main())
