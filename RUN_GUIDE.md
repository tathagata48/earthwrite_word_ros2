# EarthWrite Word-Writer — Run Guide
### ROS 2 Humble + MuJoCo · same commands in simulation and in the lab

The robot writes a word you choose (1–6 letters, A–Z). One codebase, one
interface: the MuJoCo sim node and the real UR driver both publish
`/joint_states` and both accept `FollowJointTrajectory` on
`scaled_joint_trajectory_controller` — so **the only things that change in
the lab are launch arguments, never code.**

```
earthwrite_word_ros2/
├── RUN_GUIDE.md                ← this file
├── scene_drawing.xml           ← the room/platform/paper scene
├── ur5e_pen.xml + assets/      ← UR5e with pen (kinematics + sim)
├── preview_word.py             ← no-ROS preview: renders a word to PNG
├── draw_real_rtde.py           ← non-ROS backup for the lab (stock WSL2)
└── ros2_ws/src/earthwrite_ur_draw/
    ├── word_paths.py           ← letter font + pen path generation
    ├── ik_planner.py           ← MuJoCo IK → joint trajectory
    ├── sim_node.py             ← MuJoCo sim + viewer, real-driver interface
    ├── draw_node.py            ← plans the word, sends the trajectory
    ├── verify_node.py          ← live joints vs planned — sim AND lab
    └── launch/draw.launch.py   ← sim:=true / sim:=false switch
```

Requirement: Ubuntu 22.04 with ROS 2 Humble (your EarthWrite environment),
plus `pip install mujoco numpy` available to the Python that ROS uses.

---

## Part 1 — One-time setup

```bash
# unzip next to your other projects
cd ~/ur5e_project && unzip earthwrite_word_ros2.zip

# mujoco must be importable by ROS's python (NOT only inside a venv):
pip3 install --user mujoco numpy

# build the workspace
source /opt/ros/humble/setup.bash
cd ~/ur5e_project/earthwrite_word_ros2/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Add to `~/.bashrc` so every terminal is ready (adjust paths if needed):

```bash
export LIBGL_ALWAYS_SOFTWARE=1
source /opt/ros/humble/setup.bash
source ~/ur5e_project/earthwrite_word_ros2/ros2_ws/install/setup.bash
export EW=$HOME/ur5e_project/earthwrite_word_ros2      # shorthand used below
```

Open a fresh terminal after editing.

## Part 2 — Preview a word without ROS (10 seconds)

```bash
cd $EW
python3 ros2_ws/src/earthwrite_ur_draw/earthwrite_ur_draw/word_paths.py ROBOT
MUJOCO_GL=osmesa python3 preview_word.py --word ROBOT
```

Prints strokes/duration/letter size and saves `word_ROBOT_top.png` +
`word_ROBOT_closeup.png` — the exact trace the robot will produce. Rules:
1–6 characters, A–Z and space only; anything else is rejected with a clear
message.

## Part 3 — Full simulation (ROS 2 + MuJoCo)

One command:

```bash
ros2 launch earthwrite_ur_draw draw.launch.py sim:=true word:=HELLO \
  model_path:=$EW/ur5e_pen.xml scene_path:=$EW/scene_drawing.xml
```

The MuJoCo viewer opens (room, platform, paper); after ~6 s the draw node
plans and the arm approaches, then writes the word with a blue ink trail.
Logs show: stroke count, duration, letter size, max IK residual, max joint
speed, start pose in degrees, then "word complete."

Or run the pieces in separate terminals (better for learning the wiring):

```bash
# T1 — the simulated robot
ros2 run earthwrite_ur_draw sim_node --ros-args -p scene_path:=$EW/scene_drawing.xml
# T2 — verification (leave it running; see Part 4)
ros2 run earthwrite_ur_draw verify_joints --ros-args \
  -p model_path:=$EW/ur5e_pen.xml -p word:=HELLO
# T3 — the writer
ros2 run earthwrite_ur_draw draw_trajectory --ros-args \
  -p model_path:=$EW/ur5e_pen.xml -p word:=HELLO
```

Useful extras: `-p time_scale:=2.0` (half speed), `-p execute:=false`
(plan + print stats, move nothing), `word:="UR ARM"` (space is allowed).

## Part 3b — Interactive mode (popup word input)

Instead of passing `word:=` on the command line, launch the little GUI —
type the word, press **DRAW**, watch the progress bar while the arm writes:

```bash
sudo apt install python3-tk        # once
ros2 launch earthwrite_ur_draw draw.launch.py sim:=true interactive:=true \
  model_path:=$EW/ur5e_pen.xml scene_path:=$EW/scene_drawing.xml
```

Two windows appear: the MuJoCo viewer and the "EarthWrite — UR5e Word
Writer" panel. The panel enforces the rules live (max 6 chars, A–Z/space,
auto-uppercase), has a **Dry run** checkbox (hover 5 cm), a speed slider, a
**Cancel** button, and shows planning stats + drawing progress. You can type
a new word and press DRAW again as soon as the previous one finishes.

**Lab:** the identical popup drives the real robot — `sim:=false
robot_ip:=192.168.1.102 interactive:=true` (keep Dry run checked for the
first pass). Great for the demo: hand the laptop to your examiner and let
them pick the word.

Standalone (if sim/driver already running):

```bash
ros2 run earthwrite_ur_draw word_gui --ros-args -p model_path:=$EW/ur5e_pen.xml
```

## Part 4 — Verify joint angles (sim now, real robot later — same command)

```bash
ros2 run earthwrite_ur_draw verify_joints --ros-args \
  -p model_path:=$EW/ur5e_pen.xml -p word:=HELLO -p z_offset:=0.0
```

Every 2 s it prints a table: live joint angles (deg) from `/joint_states`,
the planned start-pose angles, per-joint deltas, plus pen-tip position from
forward kinematics vs expected. After `draw_trajectory`'s approach finishes
you should see `MATCH: largest joint delta < 0.5 deg`.

**Record the printed table from the sim.** In the lab, run the identical
command against the real driver — the same numbers on the real robot prove
sim and reality agree before you draw anything. `-p once:=true` prints one
table and exits.

## Part 5 — Lab day (the ONLY changes: launch arguments)

Prerequisites once (already covered in the earlier guide): direct Ethernet
cable, robot static IP `192.168.1.102`, Windows adapter `192.168.1.101`,
pendant in Remote mode, TCP z=160 mm + payload set, `sudo apt install
ros-humble-ur`. WSL2 must use mirrored networking for the driver's reverse
ports (`.wslconfig` → `networkingMode=mirrored`, `wsl --shutdown`, firewall
allow TCP 50001-50004) — or use a native Ubuntu lab PC.

```bash
# sanity: robot reachable
ping -c 3 192.168.1.102

# DRY RUN — whole word traced 5 cm above the paper:
ros2 launch earthwrite_ur_draw draw.launch.py sim:=false word:=HELLO \
  model_path:=$EW/ur5e_pen.xml robot_ip:=192.168.1.102 z_offset:=0.05
```

Watch where the hovering tip sweeps and slide the board so the paper sits
under it (joint trajectories reproduce the sim geometry relative to the
robot base — paper center ≈ 0.50 m in front of the base). Optionally run the
Part 4 verify command in a second terminal and compare with your recorded
sim table. Then:

```bash
# THE REAL THING
ros2 launch earthwrite_ur_draw draw.launch.py sim:=false word:=HELLO \
  model_path:=$EW/ur5e_pen.xml robot_ip:=192.168.1.102 z_offset:=0.0
```

Sim → lab diff, in full: `sim:=true` → `sim:=false robot_ip:=… z_offset:=…`.
Nothing else.

### Backup if ROS networking fights you (stock WSL2, no driver):

```bash
pip3 install ur_rtde
python3 $EW/draw_real_rtde.py --ip 192.168.1.102 --word HELLO              # dry run
python3 $EW/draw_real_rtde.py --ip 192.168.1.102 --word HELLO --z-offset 0 # draw
```

Freedrive comes on; put the pen tip on the paper center, press Enter.

## Part 6 — Troubleshooting

| Symptom | Fix |
|---|---|
| `No module named 'mujoco'` from a ROS node | `pip3 install --user mujoco numpy` (outside the venv — ROS uses system python) |
| `No module named 'earthwrite_ur_draw'` | workspace not sourced → `source $EW/ros2_ws/install/setup.bash` |
| `planning failed: word must be 1..6 characters` / unsupported chars | fix the `word:=` argument (A–Z + space) |
| GUI: "Tkinter is missing" | `sudo apt install python3-tk` |
| GUI says "not connected" | start sim_node (sim) or the UR driver (lab) first; check `ros2 topic echo /joint_states --once` |
| viewer window stuck as taskbar icon | `export LIBGL_ALWAYS_SOFTWARE=1`; if needed `wsl --update` + `wsl --shutdown` |
| draw node stuck "waiting for /joint_states" | sim: sim_node not running / crashed. lab: UR driver not up or robot not in Remote |
| stuck "waiting for trajectory controller" | sim: sim_node down. lab: `ros2 control list_controllers` — controller must be active |
| lab: driver connects then times out when program starts | reverse ports blocked → mirrored networking + firewall rule, or native Ubuntu |
| goal REJECTED | controller inactive; restart driver / sim_node |
| word lands off the paper (lab) | that's what the z_offset:=0.05 dry run shows — move the board, not the code |
| letters slightly rounded at corners | expected servo smoothing (~3 mm); slow with `time_scale:=1.5` for crisper corners |

## Part 7 — Lab-day checklist

1. `ping 192.168.1.102` answers; robot ON, brakes released, Remote mode.
2. Speed slider 25 %, TCP 160 mm + payload set, pen mounted, paper taped.
3. `verify_joints` table matches your recorded sim table.
4. Dry run (`z_offset:=0.05`) — every time the board moves.
5. Hand on the e-stop for the first real word.
6. Protective stop? Clear on pendant, re-run the launch — it re-approaches
   from wherever the arm stopped.
