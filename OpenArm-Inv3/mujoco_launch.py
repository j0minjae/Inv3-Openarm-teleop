import mujoco
import mujoco.viewer
import numpy as np
import time
from mujoco import viewer

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory

from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

# import pinocchio as pin
# from pinocchio.utils import *


class MujocoSim(Node):
    def __init__(self):
        super().__init__('mujoco_openarm_simulator')
        pkg_path = get_package_share_directory("openarm_description")
        xml_path = pkg_path + "/mujoco/openarm_bimanual.xml"
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.joint_indices = {name: i for i, name in enumerate(mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i)
                                                        for i in range(self.model.njnt))}

        print(f"len : {len(self.data.ctrl)}")
        self.num_joints = 14
        self.ctrl = np.zeros((self.num_joints))

        self.subscription = self.create_subscription(
            Float64MultiArray,
            '/mujoco_ctrl',
            self.mujoco_command_callback,
            10)

        self.publisher_ = self.create_publisher(JointState, '/mujoco/joint_states', 10)

        self.initSimulation = True
        self.controlFlag = False

        self.timer_period = 0.01  # 100Hz
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

        # show joint idx
        for i in range(self.model.njnt):
            joint_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i)
            qpos_adr = self.model.jnt_qposadr[i]
            qvel_adr = self.model.jnt_dofadr[i]
            print(f"[{i}] Joint: {joint_name}, qpos index: {qpos_adr}, qvel index: {qvel_adr}")

    def mujoco_command_callback(self, msg):
        self.controlFlag = True
        for i in range(self.num_joints):
            self.ctrl[i] = msg.data[i]

    
    def joint_states_publish(self, qpos, qvel):
        joint_states = JointState()
        left_qpos = qpos[0:7].copy()
        right_qpos = qpos[9:16].copy()
        arm_qpos = np.append(left_qpos, right_qpos)

        left_qvel = qvel[0:7].copy()
        right_qvel = qvel[9:16].copy()
        arm_qvel = np.append(left_qvel, right_qvel)

        joint_states.position = arm_qpos.tolist()
        joint_states.velocity = arm_qvel.tolist()
        self.publisher_.publish(joint_states)

    def timer_callback(self):
        self.joint_states_publish(self.data.qpos, self.data.qvel)

        if self.initSimulation:
            self.data.qpos[:] = np.zeros(self.model.nq)
            # self.data.qpos[3] = 1.57
            # self.data.qpos[12] = 1.57
            mujoco.mj_forward(self.model, self.data)
            # mujoco.mj_step(self.model, self.data)
            self.initSimulation = False

        if self.controlFlag:
            # Left Arm: qpos 0~6 <- ctrl 0~6
            self.data.qpos[0:7] = self.ctrl[0:7]

            # Right Arm: qpos 9~15 <- ctrl 7~13
            self.data.qpos[9:16] = self.ctrl[7:14]
            mujoco.mj_forward(self.model, self.data)
            # self.data.ctrl[:] = self.ctrl  # ex: torque, force, position targets
            # mujoco.mj_step(self.model, self.data)

    def main(self):
        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            while rclpy.ok() and viewer.is_running():
                rclpy.spin_once(self, timeout_sec=0.0)
                viewer.sync()

def main(args=None):
    rclpy.init(args=args)
    mjSim = MujocoSim()
    mjSim.main()
    mjSim.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
