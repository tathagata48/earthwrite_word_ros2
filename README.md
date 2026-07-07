# EarthWrite — UR5e Word Writer ✍️🤖

[![CI](https://github.com/tathagata48/earthwrite_word_ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/tathagata48/earthwrite_word_ros2/actions/workflows/ci.yml)
[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![MuJoCo](https://img.shields.io/badge/MuJoCo-sim-informational)](https://mujoco.org/)
[![License: BSD-3-Clause](https://img.shields.io/badge/License-BSD--3--Clause-blue.svg)](LICENSE)

A **Universal Robots UR5e** arm writes any word you choose (1–6 letters, A–Z)
with a pen — driven by **ROS 2 Humble**. The exact same code runs in a
**MuJoCo** physics simulation and on the **real robot in the lab**: the only
things that change on lab day are launch arguments, never source code.

> The MuJoCo `sim_node` and the real UR driver both publish `/joint_states`
> and both accept `FollowJointTrajectory` on the
> `scaled_joint_trajectory_controller`. Sim → lab is a one-flag switch:
> `sim:=true` → `sim:=false robot_ip:=… z_offset:=…`.

<p align="center">
  <img src="docs/demo.gif" width="80%" alt="UR5e writing HELLO, ITMO and ROBOT in the MuJoCo scene"/>
</p>
<p align="center">
  <img src="word_HELLO_top.png" width="45%" alt="HELLO — top view"/>
  <img src="word_ROBOT_closeup.png" width="45%" alt="ROBOT — close-up"/>
</p>

---

## Features

- **One codebase, sim and real** — identical ROS 2 interface for MuJoCo and the UR5e driver.
- **Word to pen strokes** — a built-in vector font turns A–Z into pen paths (`word_paths.py`).
- **MuJoCo IK planner** — paths become a smooth joint-space trajectory (`ik_planner.py`).
- **Live verification** — `verify_joints` compares planned vs. live `/joint_states` and forward-kinematics pen tip, in sim and on the real robot.
- **Interactive GUI** — a Tkinter panel: type a word, hit **DRAW**, watch the progress bar (dry-run checkbox, speed slider, cancel).
- **No-ROS preview** — render a word to PNG in ~10 s before touching the robot.
- **RTDE backup** — `draw_real_rtde.py` drives the real arm without the ROS driver if networking fights you.

## Repository layout

```
earthwrite_word_ros2/
├── README.md                   ← this file
├── RUN_GUIDE.md                ← full step-by-step guide (setup → sim → lab)
├── scene_drawing.xml           ← MuJoCo scene: room / platform / paper
├── ur5e_pen.xml + assets/      ← UR5e-with-pen model (kinematics + meshes)
├── preview_word.py             ← no-ROS preview: render a word to PNG
├── draw_real_rtde.py           ← non-ROS RTDE fallback for the lab
├── word_*_top.png / _closeup   ← sample outputs (HELLO, ROBOT, ITMO)
└── ros2_ws/src/earthwrite_ur_draw/
    ├── earthwrite_ur_draw/
    │   ├── word_paths.py        ← letter font + pen-path generation
    │   ├── ik_planner.py        ← MuJoCo IK → joint trajectory
    │   ├── sim_node.py          ← MuJoCo sim + viewer (real-driver interface)
    │   ├── draw_node.py         ← plans the word, sends the trajectory
    │   ├── verify_node.py       ← live joints vs. planned (sim AND lab)
    │   └── word_gui.py          ← interactive Tkinter panel
    ├── launch/draw.launch.py    ← sim:=true / sim:=false switch
    ├── package.xml / setup.py   ← ament_python package
    └── ...
```

## Requirements

- Ubuntu 22.04 + **ROS 2 Humble**
- `pip3 install --user mujoco numpy` — importable by ROS's system Python (not only in a venv)
- `sudo apt install python3-tk` for the interactive GUI
- Lab only: `sudo apt install ros-humble-ur` (Universal Robots ROS 2 driver)

## Quick start

```bash
# build
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
export EW=$(cd .. && pwd)

# preview a word without ROS (~10 s → PNGs)
cd $EW
MUJOCO_GL=osmesa python3 preview_word.py --word ROBOT

# full simulation (MuJoCo viewer opens; arm writes the word)
ros2 launch earthwrite_ur_draw draw.launch.py sim:=true word:=HELLO \
  model_path:=$EW/ur5e_pen.xml scene_path:=$EW/scene_drawing.xml

# interactive GUI instead of word:=
ros2 launch earthwrite_ur_draw draw.launch.py sim:=true interactive:=true \
  model_path:=$EW/ur5e_pen.xml scene_path:=$EW/scene_drawing.xml
```

## On the real robot (lab day)

```bash
# dry run — the whole word is traced 5 cm ABOVE the paper first
ros2 launch earthwrite_ur_draw draw.launch.py sim:=false word:=HELLO \
  model_path:=$EW/ur5e_pen.xml robot_ip:=192.168.1.102 z_offset:=0.05

# the real thing (pen down)
ros2 launch earthwrite_ur_draw draw.launch.py sim:=false word:=HELLO \
  model_path:=$EW/ur5e_pen.xml robot_ip:=192.168.1.102 z_offset:=0.0
```

**⚠️ Safety:** always run the `z_offset:=0.05` dry run first, keep the speed
slider low (~25 %), and keep a hand on the e-stop for the first real word.
See **[RUN_GUIDE.md](RUN_GUIDE.md)** for the full checklist, verification
workflow, and troubleshooting table.

## License

BSD-3-Clause — see [LICENSE](LICENSE).
