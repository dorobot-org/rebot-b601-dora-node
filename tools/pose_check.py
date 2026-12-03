#!/usr/bin/env python3
"""Bring-up step P1: check the motor -> joint mapping by picture. Motors stay OFF (reads by disable, like
read_state.py).

Pose the arm by hand so that every joint is clearly away from zero (and not symmetric), then run this. It reads
the joints once and renders the MuJoCo model (build/b601_rs.xml) at the angles read, from behind the base, from
the arm's right side, and from above. If the picture matches the arm, the directions and offsets are right; a
joint whose direction is wrong shows bent the other way.

Usage: python tools/pose_check.py [--out build/p1/pose_check.png]   (needs can0 up and MUJOCO_GL=egl headless)
"""

import argparse
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
VIEWS = (("from behind the base", 0, -15), ("from the arm's right side", 90, -10), ("from above", 0, -89))


def render(q, out: Path, model=REPO / "build" / "b601_rs.xml", size=420):
    import mujoco
    import numpy as np
    from PIL import Image, ImageDraw

    m = mujoco.MjModel.from_xml_path(str(model))
    d = mujoco.MjData(m)
    d.qpos[:6] = q
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, size, size)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.05, 0.0, 0.25]
    cam.distance = 1.5
    sheet = Image.new("RGB", (size * len(VIEWS), size + 24), "white")
    for i, (label, az, el) in enumerate(VIEWS):
        cam.azimuth, cam.elevation = az, el
        r.update_scene(d, cam)
        sheet.paste(Image.fromarray(r.render()), (i * size, 24))
        ImageDraw.Draw(sheet).text((i * size + 8, 6), label, fill=(0, 0, 0))
    ImageDraw.Draw(sheet).text((8, size + 4), "q = " + str(np.round(q, 3).tolist()), fill=(255, 255, 255))
    out.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out)
    r.close()


def main(argv=None):
    from b601_rs_node.bus import MotorBridgeBus
    from b601_rs_node.hwconfig import load_hw_config

    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--hw", type=Path, default=REPO / "config" / "b601_rs.hw.yaml")
    p.add_argument("--out", type=Path, default=REPO / "build" / "p1" / "pose_check.png")
    a = p.parse_args(argv)
    hw = load_hw_config(a.hw)
    bus = MotorBridgeBus(hw)
    bus.open()
    try:
        bus.request_all()
        bus.poll()
        states = {m.joint: bus.state(m.joint) for m in hw.motors}
    finally:
        bus.close()
    missing = [j for j, s in states.items() if s is None or not s[3]]
    if missing:
        raise SystemExit(f"no answer from {', '.join(missing)}")
    q = [m.to_joint(states[m.joint][0]) for m in hw.motors]
    for m, qi in zip(hw.motors, q):
        print(f"{m.joint}: motor {states[m.joint][0]:+.4f}  joint {qi:+.4f} rad")
    render(q, a.out)
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
