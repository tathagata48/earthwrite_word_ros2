"""Interactive word input for the UR5e writer (Tkinter popup + ROS 2 node).

A small window where you type the word (max 6 letters), choose dry-run /
speed, and press DRAW. It plans with the same MuJoCo IK planner and sends
the trajectory to scaled_joint_trajectory_controller — so it drives the
MuJoCo sim node AND the real UR driver with zero changes.

  ros2 run earthwrite_ur_draw word_gui --ros-args \
      -p model_path:=$HOME/.../ur5e_pen.xml

Needs Tkinter: sudo apt install python3-tk
"""

import queue
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from earthwrite_ur_draw.ik_planner import JOINT_NAMES, plan
from earthwrite_ur_draw.word_paths import MAX_LETTERS, validate_word

CONTROLLER_ACTION = "/scaled_joint_trajectory_controller/follow_joint_trajectory"


def to_duration(t):
    sec = int(t)
    return Duration(sec=sec, nanosec=int(round((t - sec) * 1e9)))


class Backend(Node):
    """Thin ROS side: joint states in, trajectory goals out."""

    def __init__(self):
        super().__init__("earthwrite_word_gui")
        self.declare_parameter("model_path", "ur5e_pen.xml")
        self.declare_parameter("z_offset", 0.0)
        self.declare_parameter("time_scale", 1.0)
        self.q_now = None
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self.client = ActionClient(self, FollowJointTrajectory, CONTROLLER_ACTION)

    def _on_js(self, msg):
        try:
            idx = [msg.name.index(j) for j in JOINT_NAMES]
        except ValueError:
            return
        self.q_now = np.array([msg.position[i] for i in idx])

    def connected(self):
        return self.q_now is not None and self.client.server_is_ready()


class WordGui:
    def __init__(self, node: Backend):
        try:
            import tkinter as tk
            from tkinter import ttk
        except ImportError as e:
            raise SystemExit(
                "Tkinter is missing — install it with: sudo apt install python3-tk"
            ) from e
        self.tk, self.ttk = tk, ttk
        self.node = node
        self.q = queue.Queue()
        self.goal_handle = None
        self.t0 = None
        self.total = None

        root = tk.Tk()
        self.root = root
        root.title("EarthWrite — UR5e Word Writer")
        root.geometry("460x360")
        root.resizable(False, False)
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except Exception:
            pass

        pad = {"padx": 14, "pady": 6}
        ttk.Label(root, text="What should the robot write?",
                  font=("Helvetica", 13)).pack(**pad)

        vcmd = (root.register(self._validate_key), "%P")
        self.word_var = tk.StringVar(value="HELLO")
        self.entry = ttk.Entry(root, textvariable=self.word_var, width=10,
                               font=("Helvetica", 26, "bold"), justify="center",
                               validate="key", validatecommand=vcmd)
        self.entry.pack(**pad)
        self.counter = ttk.Label(root, text=f"5 / {MAX_LETTERS}  (A–Z and space)")
        self.counter.pack()
        self.word_var.trace_add("write", self._on_word_change)

        opts = ttk.Frame(root)
        opts.pack(**pad)
        self.dry = tk.BooleanVar(
            value=float(node.get_parameter("z_offset").value) > 0.001)
        ttk.Checkbutton(opts, text="Dry run (hover 5 cm above paper)",
                        variable=self.dry).grid(row=0, column=0, columnspan=2,
                                                sticky="w")
        ttk.Label(opts, text="Speed:").grid(row=1, column=0, sticky="w")
        self.speed = tk.DoubleVar(
            value=1.0 / max(float(node.get_parameter("time_scale").value), 0.25))
        ttk.Scale(opts, from_=0.4, to=1.2, variable=self.speed,
                  length=220).grid(row=1, column=1, sticky="w")

        btns = ttk.Frame(root)
        btns.pack(**pad)
        self.draw_btn = ttk.Button(btns, text="DRAW", command=self._on_draw)
        self.draw_btn.grid(row=0, column=0, padx=6, ipadx=18, ipady=4)
        self.cancel_btn = ttk.Button(btns, text="Cancel", command=self._on_cancel,
                                     state="disabled")
        self.cancel_btn.grid(row=0, column=1, padx=6, ipady=4)

        self.progress = ttk.Progressbar(root, length=400, maximum=1.0)
        self.progress.pack(**pad)
        self.status = ttk.Label(root, text="starting ...", font=("Helvetica", 10),
                                wraplength=430, justify="center")
        self.status.pack(**pad)

        root.protocol("WM_DELETE_WINDOW", self._on_close)
        root.after(100, self._poll)

    # ------------- input handling -------------------------------------------
    def _validate_key(self, proposed):
        up = proposed.upper()
        return len(up) <= MAX_LETTERS and all(c.isalpha() or c == " " for c in up)

    def _on_word_change(self, *_):
        w = self.word_var.get().upper()
        if w != self.word_var.get():
            self.word_var.set(w)
            return
        self.counter.config(text=f"{len(w)} / {MAX_LETTERS}  (A–Z and space)")

    # ------------- buttons ---------------------------------------------------
    def _on_draw(self):
        try:
            word = validate_word(self.word_var.get())
        except ValueError as e:
            self.status.config(text=f"✗ {e}", foreground="#a01010")
            return
        if not self.node.connected():
            self.status.config(
                text="✗ not connected — start sim_node (or the UR driver) first",
                foreground="#a01010")
            return
        self.draw_btn.config(state="disabled")
        self.cancel_btn.config(state="normal")
        z = 0.05 if self.dry.get() else 0.0
        tscale = 1.0 / max(self.speed.get(), 0.25)
        threading.Thread(target=self._worker, args=(word, z, tscale),
                         daemon=True).start()

    def _on_cancel(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.q.put(("status", "cancel requested ..."))

    def _on_close(self):
        self.root.destroy()

    # ------------- planning / sending (worker + ROS callbacks) ---------------
    def _worker(self, word, z, tscale):
        try:
            self.q.put(("status", f"planning '{word}' ..."))
            traj = plan(self.node.get_parameter("model_path").value, word,
                        z_offset=z, time_scale=tscale)
        except Exception as e:  # noqa: BLE001
            self.q.put(("error", f"planning failed: {e}"))
            return
        st = traj["stats"]
        q_start = np.array(st["q_start"])
        q_now = self.node.q_now
        t_approach = float(max(4.0, np.abs(q_now - q_start).max() / 0.3))

        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        msg.points.append(JointTrajectoryPoint(
            positions=q_start.tolist(), velocities=[0.0] * 6,
            time_from_start=to_duration(t_approach)))
        for t, qp, qd in zip(traj["times"][1:], traj["positions"][1:],
                             traj["velocities"][1:]):
            msg.points.append(JointTrajectoryPoint(
                positions=list(qp), velocities=list(qd),
                time_from_start=to_duration(t_approach + t)))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = msg
        goal.goal_time_tolerance = to_duration(1.0)

        self.q.put(("status",
                    f"'{st['word']}': {st['n_strokes']} strokes, "
                    f"{st['duration_s']:.0f} s, letters "
                    f"{st['letter_size_mm'][0]}×{st['letter_size_mm'][1]} mm — "
                    f"approaching ({t_approach:.0f} s) ..."))
        self.q.put(("start", t_approach + st["duration_s"]))
        fut = self.node.client.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, fut):
        handle = fut.result()
        if not handle.accepted:
            self.q.put(("error", "goal REJECTED by the controller"))
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        code = fut.result().result.error_code
        ok = code == FollowJointTrajectory.Result.SUCCESSFUL
        self.q.put(("done", "✓ word complete — nice handwriting!" if ok
                    else f"finished with error_code={code}"))

    # ------------- UI update loop --------------------------------------------
    def _poll(self):
        while not self.q.empty():
            kind, val = self.q.get_nowait()
            if kind == "status":
                self.status.config(text=val, foreground="#202020")
            elif kind == "error":
                self.status.config(text=f"✗ {val}", foreground="#a01010")
                self._reset_buttons()
            elif kind == "start":
                self.t0, self.total = time.monotonic(), val
            elif kind == "done":
                good = val.startswith("✓")
                self.status.config(text=val,
                                   foreground="#106010" if good else "#a01010")
                self.progress["value"] = 1.0 if good else self.progress["value"]
                self._reset_buttons()

        if self.t0 is not None and self.total:
            frac = min((time.monotonic() - self.t0) / self.total, 1.0)
            self.progress["value"] = frac
            if self.goal_handle is not None and frac < 1.0:
                self.status.config(
                    text=self.status.cget("text").split(" | ")[0]
                    + f" | drawing {int(frac*100)} %")
        if self.t0 is None and not self.node.connected():
            self.status.config(text="waiting for sim_node / UR driver "
                                    "(/joint_states + controller) ...")
        elif self.t0 is None:
            self.status.config(text="connected — type a word and press DRAW",
                               foreground="#106010")
        self.root.after(100, self._poll)

    def _reset_buttons(self):
        self.t0 = None
        self.goal_handle = None
        self.draw_btn.config(state="normal")
        self.cancel_btn.config(state="disabled")


def main():
    rclpy.init()
    node = Backend()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    gui = WordGui(node)
    try:
        gui.root.mainloop()
    finally:
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
