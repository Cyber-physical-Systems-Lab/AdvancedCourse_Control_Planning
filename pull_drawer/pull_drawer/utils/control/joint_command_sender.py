from pull_drawer.utils.approach import ApproachNode
from control_msgs.action import FollowJointTrajectory
from pull_drawer.utils.constants import TIMER_GAP
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class SimulateSender():
    def __init__(self,node:ApproachNode):
        self.node = node
        self.pub = self.node.create_publisher(JointTrajectory, '/nova5_group_controller/joint_trajectory', 10)
    def send(self, q):
        joint_t = JointTrajectory()
        joint_t.joint_names = ['joint1','joint2','joint3','joint4','joint5', 'joint6']
        joint_points = JointTrajectoryPoint()
        joint_points.positions = q.tolist()
        joint_points.time_from_start = Duration(seconds=TIMER_GAP).to_msg()
        joint_t.points.append(joint_points)
        self.pub.publish(joint_t)
