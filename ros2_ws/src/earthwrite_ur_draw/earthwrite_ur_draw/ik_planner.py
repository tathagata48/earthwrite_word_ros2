"""Joint-space trajectory planner for the UR5e word-drawing task.

The MuJoCo model (ur5e_pen.xml / scene_drawing.xml) is used as a pure
kinematics engine: the word's pen path (from word_paths) is converted into
joint waypoints with damped-least-squares IK. The output is a JOINT
trajectory, so the same file drives both the MuJoCo sim node and the real
robot's scaled_joint_trajectory_controller with zero frame conversions.

Standalone check:
    python3 ik_planner.py --model ../../../../ur5e_pen.xml --word HELLO
"""

import argparse
import json
import os

import mujoco
import numpy as np

try:                       # package import (ROS) or flat import (standalone)
    from earthwrite_ur_draw.word_paths import ref_at, word_knots_world
except ImportError:
    from word_paths import ref_at, word_knots_world

DT = 0.02                          # planning rate [s]
UR5E_QD_MAX = np.pi                # UR5e joint speed limit [rad/s]
Q_HOME = np.array([-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0])
Z_DES = np.array([0.0, 0.0, -1.0])  # pen axis straight down

JOINT_NAMES = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]


class _Kin:
    """Small IK helper around the MuJoCo model."""

    def __init__(self, model_path):
        self.model = mujoco.MjModel.from_xml_path(os.path.expanduser(model_path))
        self.data = mujoco.MjData(self.model)
        self.site = self.model.site("pen_tip").id
        self.q_min = self.model.jnt_range[:6, 0]
        self.q_max = self.model.jnt_range[:6, 1]
        self._jacp = np.zeros((3, self.model.nv))
        self._jacr = np.zeros((3, self.model.nv))

    def fk_tip(self, q):
        self.data.qpos[:6] = q
        mujoco.mj_forward(self.model, self.data)
        return self.data.site(self.site).xpos.copy()

    def step(self, q, p_ref, gain=0.5, damp=1e-4):
        self.data.qpos[:6] = q
        mujoco.mj_forward(self.model, self.data)
        p = self.data.site(self.site).xpos
        z_cur = self.data.site(self.site).xmat.reshape(3, 3)[:, 2]
        e = np.hstack([gain * (p_ref - p), gain * np.cross(z_cur, Z_DES)])
        mujoco.mj_jacSite(self.model, self.data, self._jacp, self._jacr, self.site)
        J = np.vstack([self._jacp[:, :6], self._jacr[:, :6]])
        dq = J.T @ np.linalg.solve(J @ J.T + damp * np.eye(6), e)
        dq += (np.eye(6) - np.linalg.pinv(J) @ J) @ (0.3 * (Q_HOME - q))
        q = np.clip(q + dq, self.q_min + 0.02, self.q_max - 0.02)
        return q, np.linalg.norm(e[:3]) / gain

    def settle(self, q, p_ref, iters=300, tol=1e-5):
        for _ in range(iters):
            q, err = self.step(q, p_ref, gain=0.2)
            if err < tol:
                break
        return q, err


def start_pose(model_path, word, z_offset=0.0):
    """Joint config + tip target at the first reference point of the word."""
    kin = _Kin(model_path)
    knots, info = word_knots_world(word, z_offset)
    q, err = kin.settle(Q_HOME.copy(), knots[0][1])
    return {
        "q_start": q.tolist(),
        "tip_target": knots[0][1].tolist(),
        "tip_fk": kin.fk_tip(q).tolist(),
        "settle_residual_m": float(err),
        "word": word.strip().upper(),
        "info": {k: float(v) if isinstance(v, (int, float)) else v
                 for k, v in info.items()},
    }


def plan(model_path, word, z_offset=0.0, time_scale=1.0, subsample=5):
    """Full joint trajectory. time_scale > 1 slows uniformly."""
    kin = _Kin(model_path)
    knots, info = word_knots_world(word, z_offset)
    t_end = knots[-1][0]

    q, _ = kin.settle(Q_HOME.copy(), knots[0][1])

    times, qs, residuals = [], [], []
    t = 0.0
    while t <= t_end + 1e-9:
        p_ref = ref_at(knots, t)
        for _ in range(4):
            q, err = kin.step(q, p_ref, gain=0.5)
        times.append(t)
        qs.append(q.copy())
        residuals.append(err)
        t += DT

    times = np.array(times) * time_scale
    qs = np.array(qs)
    qds = np.gradient(qs, times, axis=0)

    idx = list(range(0, len(times), subsample))
    if idx[-1] != len(times) - 1:
        idx.append(len(times) - 1)
    qds_out = qds[idx]
    qds_out[0] = 0.0
    qds_out[-1] = 0.0

    return {
        "joint_names": JOINT_NAMES,
        "times": times[idx].tolist(),
        "positions": qs[idx].tolist(),
        "velocities": qds_out.tolist(),
        "stats": {
            "word": word.strip().upper(),
            "n_points": len(idx),
            "duration_s": float(times[-1]),
            "n_strokes": int(info["n_strokes"]),
            "letter_size_mm": [round(info["letter_w"] * 1000),
                               round(info["letter_h"] * 1000)],
            "max_ik_residual_m": float(np.max(residuals)),
            "max_joint_speed_rad_s": float(np.abs(qds).max()),
            "ur5e_speed_limit_rad_s": UR5E_QD_MAX,
            "q_start": qs[0].tolist(),
        },
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="ur5e_pen.xml")
    ap.add_argument("--word", default="HELLO")
    ap.add_argument("--z-offset", type=float, default=0.0)
    ap.add_argument("--time-scale", type=float, default=1.0)
    ap.add_argument("--out", default="trajectory.json")
    args = ap.parse_args()
    traj = plan(args.model, args.word, args.z_offset, args.time_scale)
    with open(args.out, "w") as f:
        json.dump(traj, f)
    print(json.dumps(traj["stats"], indent=2))
    print(f"wrote {args.out}")
