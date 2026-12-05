import numpy as np

from pull_drawer.utils.constants import JOINT_TOL, KP_JOINT, KP_ROT, MAX_JOINT_SPEED, TIMER_GAP
from pull_drawer.utils.parse_urdf import JointConfig
from pull_drawer.utils.approach import ApproachNode


class JointController():
    def __init__(self,node:ApproachNode,joints:list[JointConfig],q_goal,speed,sender):
        self.node = node
        self.joints = joints
        self.q_goal = q_goal
        self.speed = speed
        self.sender = sender
        self.done = False
        self.q_start = np.array(self.node.get_current_q())
        self.dq_total = np.array(self.q_goal) - self.q_start
        self.biggest = np.max(np.abs(self.dq_total))
        if self.biggest < 1e-4:
            self.done = True
            return
        self.T = self.biggest / self.speed
        self.t0 = self.node.get_clock().now()
        self.lower = np.array([j.limit.lower for j in self.joints])
        self.upper = np.array([j.limit.upper for j in self.joints])
        self.timer = node.create_timer(TIMER_GAP,self.__callback_timer)
    def __callback_timer(self):
        if self.node.get_current_q() is None:
            return
        t = (self.node.get_clock().now() - self.t0).nanoseconds * 1e-9
        s = min(t / self.T, 1.0) #percentage of the whole time
        q_d = self.q_start + s * self.dq_total
        q_speed = self.dq_total / self.T  if s < 1  else  np.zeros(6)
        actual_q = np.array(self.node.get_current_q())
        q_gap = q_d - actual_q
        dq = (q_speed + KP_JOINT * q_gap) * TIMER_GAP
        max_step = MAX_JOINT_SPEED * TIMER_GAP #zuida 角度
        biggest = np.max(np.abs(dq))
        if biggest > max_step:
            dq = dq * (max_step / biggest)
        q_next = np.clip(dq + actual_q, self.lower, self.upper) #再进行大小的限制
        self.sender.send(q_next)
        if s >= 1 and np.max(np.abs(q_gap)) < JOINT_TOL:
            self.node.destroy_timer(self.timer)
            self.done = True