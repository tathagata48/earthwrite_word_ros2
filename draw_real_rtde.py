"""Backup path (no ROS): write a word on the real UR5e with ur_rtde.

Same word engine as the ROS pipeline (word_paths), streamed as Cartesian
servoL targets. All connections go PC -> robot, so this works in stock WSL2.

    pip install ur_rtde
    python3 draw_real_rtde.py --ip 192.168.1.102 --word HELLO              # dry run 5 cm up
    python3 draw_real_rtde.py --ip 192.168.1.102 --word HELLO --z-offset 0 # for real

Workflow: freedrive on -> you put the pen tip on the paper CENTER, pen
vertical -> Enter -> arm lifts, moves to the first letter, writes the word.
"""

import argparse
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "ros2_ws", "src", "earthwrite_ur_draw"))
from earthwrite_ur_draw.word_paths import ref_at, word_knots_local  # noqa: E402

DT = 0.02  # 50 Hz stream


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", required=True)
    ap.add_argument("--word", default="HELLO", help="1..6 letters, A-Z")
    ap.add_argument("--z-offset", type=float, default=0.05,
                    help="0.05 = dry run above the paper, 0 = draw")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--rotate-deg", type=float, default=0.0)
    ap.add_argument("--tcp-z", type=float, default=0.160)
    args = ap.parse_args()

    knots, info = word_knots_local(args.word, z_offset=0.0)
    print(f"'{args.word.strip().upper()}': {info['n_strokes']} strokes, "
          f"{info['duration_s']:.1f} s, letters "
          f"{info['letter_w']*1000:.0f}x{info['letter_h']*1000:.0f} mm")

    from rtde_control import RTDEControlInterface
    from rtde_receive import RTDEReceiveInterface

    print(f"connecting to {args.ip} ...")
    rtde_c = RTDEControlInterface(args.ip)
    rtde_r = RTDEReceiveInterface(args.ip)
    rtde_c.setTcp([0.0, 0.0, args.tcp_z, 0.0, 0.0, 0.0])

    print("\nFreedrive ON: put the PEN TIP on the paper CENTER, pen vertical.")
    rtde_c.teachMode()
    input("Press Enter when the tip touches the paper center ... ")
    rtde_c.endTeachMode()
    origin = rtde_r.getActualTCPPose()
    print("taught origin:", np.round(origin, 4).tolist())

    c = math.cos(math.radians(args.rotate_deg))
    s = math.sin(math.radians(args.rotate_deg))
    rot = list(origin[3:6])

    def pose(p):
        dx, dy = args.scale * p[0], args.scale * p[1]
        return [origin[0] + c * dx - s * dy,
                origin[1] + s * dx + c * dy,
                origin[2] + p[2] + args.z_offset] + rot

    mode = "DRY RUN above the paper" if args.z_offset > 0.001 else "DRAWING"
    print(f"\n{mode}. Hand on the e-stop. Starting in 3 s ...")
    time.sleep(3.0)

    # lift off the taught point, then travel to the reference start
    rtde_c.moveL(pose([0, 0, 0.05]), 0.05, 0.2)
    rtde_c.moveL(pose(knots[0][1]), 0.10, 0.3)

    t_end = knots[-1][0]
    n = int(t_end / DT) + 1
    for i in range(n):
        t0 = rtde_c.initPeriod()
        rtde_c.servoL(pose(ref_at(knots, i * DT)), 0.0, 0.0, DT, 0.1, 300)
        if i % 500 == 0:
            print(f"  {100*i//n:3d} %")
        rtde_c.waitPeriod(t0)
    rtde_c.servoStop()

    end = knots[-1][1]
    rtde_c.moveL(pose([end[0], end[1], 0.08]), 0.05, 0.2)
    print("done.")
    rtde_c.stopScript()


if __name__ == "__main__":
    main()
