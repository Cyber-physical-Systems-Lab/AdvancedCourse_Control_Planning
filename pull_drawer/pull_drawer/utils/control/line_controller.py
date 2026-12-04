import numpy as np

from pull_drawer.utils.approach import ApproachNode
from pull_drawer.utils.constants import DLS_DAMPING, KP_POS, KP_ROT, LINE_MINIMUM_GAP, MAX_JOINT_SPEED, MOVE_SPEED, TIMER_GAP
from pull_drawer.utils.kinematics import calculate_Jocabin, forward_kinematics
from pull_drawer.utils.parse_urdf import JointConfig
from rclpy.node import Node
from scipy.spatial.transform import Rotation

class LineController():
    def __init__(self,node:ApproachNode,joints:list[JointConfig],delta,speed,sender):
        self.node = node
        self.speed = speed
        self.joints = []
        self.start = []
        self.sender = sender
        self.joints.extend(joints)
        self.start = np.array(node.get_current_q())
        # self.T_target = T_target
        T_start = forward_kinematics(self.joints, self.start)
        self.p_start = T_start[:3, 3]
        self.R_d     = T_start[:3, :3]
        p_end   = self.p_start + np.array(delta)
        self.done = False
        self.L = np.linalg.norm(p_end - self.p_start)
        if self.L < 1e-4 :
                    self.done = True
                    return
        self.u = (p_end - self.p_start) / self.L
        self.lower = np.array([j.limit.lower for j in self.joints])#限速 的 下限
        self.upper = np.array([j.limit.upper for j in self.joints])#限速 的 上限
        self.t0 = self.node.get_clock().now()
        self.timer = node.create_timer(TIMER_GAP,self.__callback_timer)
    def __callback_timer(self):
        t = (self.node.get_clock().now() - self.t0).nanoseconds * 1e-9
        s = min(self.speed * t, self.L)
        p_d = self.p_start + s * self.u #目标位置
        current_q = np.array(self.node.get_current_q())
        current_actual_T = forward_kinematics(self.joints, current_q)
        p = current_actual_T[:3, 3] #实际到达的xyz位置
        R = current_actual_T[:3, :3] # 实际的姿态
        e_p = p_d - p
        e_R = Rotation.from_matrix(self.R_d @ R.T).as_rotvec()
        v_ff = self.speed * self.u if s < self.L else np.zeros(3)
        x_dot = np.concatenate([v_ff + KP_POS * e_p, KP_ROT * e_R])
        J = calculate_Jocabin(current_q, self.joints)
        q_dot = J.T @ np.linalg.solve(J @ J.T + DLS_DAMPING**2 * np.identity(6), x_dot) #追上的话 每个joint的角速度
        dq = q_dot * TIMER_GAP #下一个时刻的角度
        max_step = MAX_JOINT_SPEED * TIMER_GAP #zuida 角度
        biggest = np.max(np.abs(dq))
        if biggest > max_step:
            dq = dq * (max_step / biggest)
        q_next = np.clip(current_q + dq, self.lower, self.upper) #再进行大小的限制
        self.sender.send(q_next)
        if s >= self.L and np.linalg.norm(e_p) < LINE_MINIMUM_GAP:
              self.node.destroy_timer(self.timer)
              self.done = True




