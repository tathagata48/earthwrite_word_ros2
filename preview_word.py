"""Preview a word WITHOUT ROS: plan -> simulate physics -> render PNGs.

Runs the exact pipeline the ROS sim uses (same planner, same controller-style
interpolation, same physics) and saves top + closeup renders of the result.
Use it to check a word looks right before booking robot time.

    MUJOCO_GL=osmesa python3 preview_word.py --word HELLO
"""

import argparse
import os
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "ros2_ws", "src", "earthwrite_ur_draw"))
from earthwrite_ur_draw.ik_planner import plan  # noqa: E402

PAPER_TOP_Z = 0.019
INK_RGBA = np.array([0.08, 0.12, 0.55, 1.0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--word", default="HELLO")
    ap.add_argument("--scene", default="scene_drawing.xml")
    ap.add_argument("--z-offset", type=float, default=0.0)
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    scene = args.scene if os.path.isabs(args.scene) else os.path.join(here, args.scene)

    traj = plan(scene, args.word, z_offset=args.z_offset)
    st = traj["stats"]
    print(f"'{st['word']}': {st['n_strokes']} strokes, {st['duration_s']:.1f} s, "
          f"letters {st['letter_size_mm'][0]}x{st['letter_size_mm'][1]} mm, "
          f"IK residual {st['max_ik_residual_m']*1000:.2f} mm, "
          f"max joint speed {st['max_joint_speed_rad_s']:.2f} rad/s")

    model = mujoco.MjModel.from_xml_path(scene)
    data = mujoco.MjData(model)
    site = model.site("pen_tip").id
    times = np.array(traj["times"])
    qs = np.array(traj["positions"])

    # start AT the trajectory start (the ROS node approaches it first)
    data.qpos[:6] = qs[0]
    data.ctrl[:6] = qs[0]
    mujoco.mj_forward(model, data)

    ink, last = [], None
    dt = model.opt.timestep
    steps = int((times[-1] + 1.0) / dt)
    for i in range(steps):
        t = i * dt
        data.ctrl[:6] = [np.interp(t, times, qs[:, j]) for j in range(6)]
        data.qfrc_applied[:6] = data.qfrc_bias[:6]   # gravity comp, like real drives
        mujoco.mj_step(model, data)
        tip = data.site(site).xpos
        if tip[2] < PAPER_TOP_Z + 0.006:
            dot = np.array([tip[0], tip[1], PAPER_TOP_Z + 0.0004])
            if last is None or np.linalg.norm(dot[:2] - last[:2]) > 0.0015:
                ink.append(dot)
                last = dot

    print(f"simulated {steps*dt:.1f} s of physics, {len(ink)} ink dots")

    try:
        r = mujoco.Renderer(model, height=720, width=1280)
    except Exception as e:  # no GL context
        print(f"(rendering skipped: {e}); run with MUJOCO_GL=osmesa for PNGs")
        return
    import PIL.Image
    for cam in ("top", "closeup"):
        r.update_scene(data, camera=cam)
        scn = r.scene
        for dot in ink:
            if scn.ngeom >= scn.maxgeom:
                break
            mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                                np.array([0.0016, 0, 0]), dot,
                                np.eye(3).ravel(), INK_RGBA)
            scn.ngeom += 1
        out = os.path.join(here, f"word_{st['word']}_{cam}.png")
        PIL.Image.fromarray(r.render()).save(out)
        print("saved", out)


if __name__ == "__main__":
    main()
