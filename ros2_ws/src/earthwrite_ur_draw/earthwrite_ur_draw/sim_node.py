"""ROS 2 + MuJoCo simulation of the UR5e drawing cell.

This node IS the simulated robot. It exposes exactly the interface the real
UR driver exposes, so every other node runs unchanged against sim or lab:

  publishes    /joint_states                       (sensor_msgs/JointState, 50 Hz)
  action srv   /scaled_joint_trajectory_controller/follow_joint_trajectory
                                                   (control_msgs/FollowJointTrajectory)

It steps MuJoCo physics at 500 Hz, shows the interactive viewer (the room,
platform, paper), and deposits a blue ink trail wherever the pen tip touches
the paper — so you SEE the word being written.

    ros2 run earthwrite_ur_draw sim_node --ros-args \
        -p scene_path:=$HOME/ur5e_project/earthwrite_word_ros2/scene_drawing.xml
"""

import os
import threading
import time

import mujoco
import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINT_NAMES = [
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
]

PAPER_TOP_Z = 0.019
INK_RGBA = np.array([0.08, 0.12, 0.55, 1.0])
INK_SIZE = 0.0016
INK_MIN_DIST = 0.0018
CTRL_DT = 0.02          # 50 Hz control / publish / viewer sync


class SimNode(Node):
    def __init__(self):
        super().__init__("earthwrite_sim")
        self.declare_parameter("scene_path", "scene_drawing.xml")
        self.declare_parameter("gui", True)

        scene = os.path.expanduser(self.get_parameter("scene_path").value)
        self.model = mujoco.MjModel.from_xml_path(scene)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
        mujoco.mj_forward(self.model, self.data)
        self.site = self.model.site("pen_tip").id
        self.n_sub = max(1, round(CTRL_DT / self.model.opt.timestep))

        self.lock = threading.Lock()
        self.q_cmd = self.data.qpos[:6].copy()
        self.traj = None            # dict(times, qs, t0) when executing
        self.ink, self.last_ink = [], None

        self.viewer = None
        if bool(self.get_parameter("gui").value):
            from mujoco import viewer as mj_viewer
            self.viewer = mj_viewer.launch_passive(self.model, self.data)

        self.pub_js = self.create_publisher(JointState, "/joint_states", 10)
        cb_timer = MutuallyExclusiveCallbackGroup()
        cb_action = ReentrantCallbackGroup()
        self.timer = self.create_timer(CTRL_DT, self._tick, callback_group=cb_timer)
        self.server = ActionServer(
            self, FollowJointTrajectory,
            "/scaled_joint_trajectory_controller/follow_joint_trajectory",
            execute_callback=self._execute,
            cancel_callback=lambda req: CancelResponse.ACCEPT,
            callback_group=cb_action)
        self.get_logger().info(
            f"MuJoCo sim up ({scene}); gui={'on' if self.viewer else 'off'}; "
            "waiting for trajectories")

    # ---------------- action server -----------------------------------------
    def _execute(self, goal_handle):
        traj = goal_handle.request.trajectory
        if list(traj.joint_names) != JOINT_NAMES:
            self.get_logger().error(f"joint name mismatch: {traj.joint_names}")
            goal_handle.abort()
            res = FollowJointTrajectory.Result()
            res.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            return res

        pts = traj.points
        times = np.array([p.time_from_start.sec + p.time_from_start.nanosec / 1e9
                          for p in pts])
        qs = np.array([p.positions for p in pts])
        with self.lock:
            # like the real controller: interpolate from the CURRENT state
            times = np.concatenate([[0.0], times])
            qs = np.vstack([self.data.qpos[:6].copy(), qs])
            self.traj = {"times": times, "qs": qs, "t0": time.monotonic()}
        dur = float(times[-1])
        self.get_logger().info(f"executing trajectory: {len(pts)} pts, {dur:.1f} s")

        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = JOINT_NAMES
        last_fb = 0.0
        while True:
            time.sleep(0.05)
            if goal_handle.is_cancel_requested:
                with self.lock:
                    self.traj = None
                goal_handle.canceled()
                self.get_logger().warn("trajectory canceled")
                return FollowJointTrajectory.Result()
            with self.lock:
                if self.traj is None:
                    break
                t = time.monotonic() - self.traj["t0"]
                q_des = self._interp(self.traj, t)
                q_act = self.data.qpos[:6].copy()
                if t >= dur:
                    self.traj = None
                    break
            if t - last_fb > 0.2:
                last_fb = t
                fb.desired = JointTrajectoryPoint(positions=q_des.tolist())
                fb.actual = JointTrajectoryPoint(positions=q_act.tolist())
                fb.error = JointTrajectoryPoint(
                    positions=(q_des - q_act).tolist())
                goal_handle.publish_feedback(fb)

        goal_handle.succeed()
        res = FollowJointTrajectory.Result()
        res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        self.get_logger().info("trajectory complete")
        return res

    @staticmethod
    def _interp(traj, t):
        return np.array([np.interp(t, traj["times"], traj["qs"][:, j])
                         for j in range(6)])

    # ---------------- physics / publishing loop ------------------------------
    def _tick(self):
        with self.lock:
            if self.traj is not None:
                t = time.monotonic() - self.traj["t0"]
                self.q_cmd = self._interp(self.traj, t)
            self.data.ctrl[:6] = self.q_cmd
            for _ in range(self.n_sub):
                # gravity compensation, like the real UR servo drives
                self.data.qfrc_applied[:6] = self.data.qfrc_bias[:6]
                mujoco.mj_step(self.model, self.data)
            tip = self.data.site(self.site).xpos.copy()
            q = self.data.qpos[:6].copy()
            qd = self.data.qvel[:6].copy()

        # ink where the pen touches the paper
        if tip[2] < PAPER_TOP_Z + 0.006:
            dot = np.array([tip[0], tip[1], PAPER_TOP_Z + 0.0004])
            if self.last_ink is None or \
                    np.linalg.norm(dot[:2] - self.last_ink[:2]) > INK_MIN_DIST:
                self.ink.append(dot)
                self.last_ink = dot

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = q.tolist()
        msg.velocity = qd.tolist()
        self.pub_js.publish(msg)

        if self.viewer is not None and self.viewer.is_running():
            scn = self.viewer.user_scn
            scn.ngeom = 0
            for dot in self.ink:
                if scn.ngeom >= scn.maxgeom:
                    break
                mujoco.mjv_initGeom(
                    scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                    np.array([INK_SIZE, 0, 0]), dot, np.eye(3).ravel(), INK_RGBA)
                scn.ngeom += 1
            self.viewer.sync()


def main():
    rclpy.init()
    node = SimNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node.viewer is not None:
            node.viewer.close()


if __name__ == "__main__":
    main()
