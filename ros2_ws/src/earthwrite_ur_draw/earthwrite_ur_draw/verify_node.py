"""Verify that live joint angles (sim OR real robot) match the planned values.

Subscribes to /joint_states — which both the sim node and the real UR driver
publish with identical joint names — computes the pen-tip pose with the same
MuJoCo model the planner uses, and prints a comparison table against the
planned start pose for the requested word.

Run against the SIM to record the expected numbers; run the identical command
in the LAB to confirm the real robot matches — zero code edits.

  ros2 run earthwrite_ur_draw verify_joints --ros-args \
      -p model_path:=$HOME/.../ur5e_pen.xml -p word:=HELLO -p z_offset:=0.0
"""

import mujoco
import numpy as np
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from earthwrite_ur_draw.ik_planner import JOINT_NAMES, start_pose


class VerifyNode(Node):
    def __init__(self):
        super().__init__("earthwrite_verify_joints")
        self.declare_parameter("model_path", "ur5e_pen.xml")
        self.declare_parameter("word", "HELLO")
        self.declare_parameter("z_offset", 0.0)
        self.declare_parameter("period", 2.0)
        self.declare_parameter("once", False)

        model_path = os.path.expanduser(self.get_parameter("model_path").value)
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.site = self.model.site("pen_tip").id

        word = str(self.get_parameter("word").value)
        z_off = float(self.get_parameter("z_offset").value)
        self.get_logger().info(f"computing expected start pose for '{word}' ...")
        exp = start_pose(model_path, word, z_off)
        self.q_exp = np.array(exp["q_start"])
        self.tip_exp = np.array(exp["tip_fk"])
        self.get_logger().info(
            "expected [deg]: " + np.array2string(np.degrees(self.q_exp), precision=1)
            + f" | expected tip: {np.round(self.tip_exp, 4).tolist()}")

        self.q_live = None
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self.create_timer(float(self.get_parameter("period").value), self._report)

    def _on_js(self, msg):
        try:
            idx = [msg.name.index(j) for j in JOINT_NAMES]
        except ValueError:
            return
        self.q_live = np.array([msg.position[i] for i in idx])

    def _fk_tip(self, q):
        self.data.qpos[:6] = q
        mujoco.mj_forward(self.model, self.data)
        return self.data.site(self.site).xpos.copy()

    def _report(self):
        if self.q_live is None:
            self.get_logger().info("waiting for /joint_states (start sim_node or the UR driver) ...")
            return
        q = self.q_live
        tip = self._fk_tip(q)
        dq_deg = np.degrees(q - self.q_exp)
        dtip_mm = (tip - self.tip_exp) * 1000

        lines = ["", f"{'joint':<22}{'live [deg]':>12}{'expected':>12}{'delta':>10}"]
        for name, ql, qe, dd in zip(JOINT_NAMES, np.degrees(q),
                                    np.degrees(self.q_exp), dq_deg):
            lines.append(f"{name:<22}{ql:>12.2f}{qe:>12.2f}{dd:>+10.2f}")
        lines.append(f"pen tip live     [m]: {np.round(tip, 4).tolist()}")
        lines.append(f"pen tip expected [m]: {np.round(self.tip_exp, 4).tolist()}")
        lines.append(f"tip delta [mm]: {np.round(dtip_mm, 1).tolist()}")
        worst = np.abs(dq_deg).max()
        if worst < 0.5:
            lines.append(f"MATCH: largest joint delta {worst:.2f} deg — at the start pose.")
        else:
            lines.append(f"largest joint delta {worst:.1f} deg — robot is not at the "
                         "start pose yet (draw_trajectory's approach will move it there).")
        self.get_logger().info("\n".join(lines))
        if bool(self.get_parameter("once").value):
            rclpy.shutdown()


def main():
    rclpy.init()
    node = VerifyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
