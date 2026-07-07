"""ROS 2 node that writes a word with the UR5e (sim or real — same code).

  1. waits for /joint_states (from sim_node OR the real UR driver)
  2. plans the joint trajectory for the requested word (MuJoCo IK)
  3. prepends a slow approach from the CURRENT configuration
  4. sends ONE FollowJointTrajectory goal to scaled_joint_trajectory_controller

Sim:
  ros2 run earthwrite_ur_draw draw_trajectory --ros-args \
      -p model_path:=$HOME/.../ur5e_pen.xml -p word:=HELLO -p z_offset:=0.0

Lab: identical command; z_offset:=0.05 first (dry run), then 0.0.
Plan without moving anything: -p execute:=false
"""

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from earthwrite_ur_draw.ik_planner import JOINT_NAMES, plan

CONTROLLER_ACTION = "/scaled_joint_trajectory_controller/follow_joint_trajectory"


def to_duration(t: float) -> Duration:
    sec = int(t)
    return Duration(sec=sec, nanosec=int(round((t - sec) * 1e9)))


class DrawTrajectoryNode(Node):
    def __init__(self):
        super().__init__("earthwrite_draw_trajectory")
        self.declare_parameter("model_path", "ur5e_pen.xml")
        self.declare_parameter("word", "HELLO")
        self.declare_parameter("z_offset", 0.0)      # sim default; use 0.05 in lab first
        self.declare_parameter("time_scale", 1.0)
        self.declare_parameter("execute", True)

        self._q_now = None
        self._started = False
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self._client = ActionClient(self, FollowJointTrajectory, CONTROLLER_ACTION)
        self._timer = self.create_timer(0.5, self._try_start)

    def _on_js(self, msg: JointState):
        try:
            idx = [msg.name.index(j) for j in JOINT_NAMES]
        except ValueError:
            return
        self._q_now = np.array([msg.position[i] for i in idx])

    def _try_start(self):
        if self._started:
            return
        if not bool(self.get_parameter("execute").value):
            self._started = True
            self._timer.cancel()
            self._plan(send=False)
            return
        if self._q_now is None:
            self.get_logger().info("waiting for /joint_states ...", throttle_duration_sec=5.0)
            return
        if not self._client.server_is_ready():
            self.get_logger().info("waiting for trajectory controller ...", throttle_duration_sec=5.0)
            return
        self._started = True
        self._timer.cancel()
        self._plan(send=True)

    def _plan(self, send):
        word = str(self.get_parameter("word").value)
        model_path = self.get_parameter("model_path").value
        z_off = float(self.get_parameter("z_offset").value)
        tscale = float(self.get_parameter("time_scale").value)

        self.get_logger().info(f"planning word '{word}' (z_offset={z_off:.3f}, "
                               f"time_scale={tscale}) ...")
        try:
            traj = plan(model_path, word, z_offset=z_off, time_scale=tscale)
        except (ValueError, Exception) as e:  # noqa: BLE001 - report and exit
            self.get_logger().error(f"planning failed: {e}")
            rclpy.shutdown()
            return

        st = traj["stats"]
        q_start = np.array(st["q_start"])
        self.get_logger().info(
            f"'{st['word']}': {st['n_strokes']} strokes, {st['n_points']} pts, "
            f"{st['duration_s']:.1f} s, letters {st['letter_size_mm'][0]}x"
            f"{st['letter_size_mm'][1]} mm, max IK residual "
            f"{st['max_ik_residual_m']*1000:.2f} mm, max joint speed "
            f"{st['max_joint_speed_rad_s']:.2f} rad/s")
        self.get_logger().info(
            "start pose [deg]: " + np.array2string(np.degrees(q_start), precision=1))

        if not send:
            self.get_logger().info("execute:=false -> plan only. Done.")
            rclpy.shutdown()
            return

        dq = np.abs(self._q_now - q_start).max()
        t_approach = float(max(4.0, dq / 0.3))
        self.get_logger().info(
            f"approach: largest joint move {np.degrees(dq):.0f} deg over {t_approach:.1f} s")

        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        msg.points.append(JointTrajectoryPoint(
            positions=q_start.tolist(), velocities=[0.0] * 6,
            time_from_start=to_duration(t_approach)))
        for t, q, qd in zip(traj["times"][1:], traj["positions"][1:],
                            traj["velocities"][1:]):
            msg.points.append(JointTrajectoryPoint(
                positions=list(q), velocities=list(qd),
                time_from_start=to_duration(t_approach + t)))

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = msg
        goal.goal_time_tolerance = to_duration(1.0)
        self.get_logger().info("sending trajectory — hand on the e-stop in the lab")
        fut = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        fut.add_done_callback(self._on_goal_response)

    def _on_feedback(self, fb):
        err = fb.feedback.error.positions
        if err and max(abs(e) for e in err) > 0.05:
            self.get_logger().warn(
                f"tracking error {max(abs(e) for e in err):.3f} rad",
                throttle_duration_sec=2.0)

    def _on_goal_response(self, fut):
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().error("goal REJECTED by controller")
            rclpy.shutdown()
            return
        self.get_logger().info("goal accepted, executing ...")
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, fut):
        code = fut.result().result.error_code
        if code == FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().info("word complete. Nice handwriting.")
        else:
            self.get_logger().error(f"controller finished with error_code={code}")
        rclpy.shutdown()


def main():
    rclpy.init()
    node = DrawTrajectoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
