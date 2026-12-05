import stat

import numpy as np

from pull_drawer.utils.control import RealJointSender
from pull_drawer.utils.control.joint_controller import JointController
from pull_drawer.utils.control.joint_command_sender import SimulateSender
from pull_drawer.utils.control.line_controller import LineController
from rclpy import node
from pull_drawer.utils.approach import start_subscribe_joints
from pull_drawer.utils.constants import HOME_NOVA5, JOINT_SPEED, PULL_TIME_SCALE, USE_REAL_ROBOT
from pull_drawer.utils.force_sensor.force_sensor import ForceDataNode
from pull_drawer.utils.kinematics import calculate_IK, calculate_Jocabin, forward_kinematics
from pull_drawer.utils.parse_urdf import parse_urdf
from pull_drawer.utils.release_action import move_away_arm, move_away_arm_line
from pull_drawer.utils.trajectory import cal_road_points, send_trajectory, send_trajectory_until
from pull_drawer.utils.action_pull import calculate_direct_line_move
import rclpy

def main():
    np.set_printoptions(precision=4, suppress=True)
    # qs = [0.3, 0.2, -0.8, 0.1, 1.0, -0.2]
    # joints = parse_urdf()
    # T = forward_kinematics(joints,qs)
    # print(T)
    # print(50*'*')
    joints = parse_urdf()
    # J = calculate_Jocabin([0, 0, 0, 0, 0, 0], joints)
    # print(J)
    # print(50*'*')
    # J = calculate_Jocabin([0.3, 0.2, -0.8, 0.1, 1.0, -0.2], joints)
    # print(J)
    # print(50*'*IK')
    # q_now,status = calculate_IK(forward_kinematics(joints,[0.3, 0.2, -0.8, 0.1, 1.0, -0.2]),HOME_NOVA5,joints)
    # print(f'status={status}\n')
    # print(q_now)
    # print(50*'*IK2')
    # q_now,status = calculate_IK(forward_kinematics(joints,[-0.5, 0.8, -1.5, 0.4, 1.2, 0.7]),HOME_NOVA5,joints)
    # print(f'status={status}\n')
    # print(q_now)
    # print(50*'*Trajectory')
    # T_target = forward_kinematics(joints, [-1.2, 0.9, -1.6, 0.5, 1.0, 0.8])
    # points,times = cal_road_points(HOME_NOVA5, T_target, joints)
    # print(10*'===')
    # print(len(points))
    # print(10*'===')
    # print(times)
    # node,q = start_subscribe_joints()
    # print(q)
    print(10*'===')
    node,q = start_subscribe_joints()
    print('start to cal down action')
    # T_target_pre_grasp = forward_kinematics(joints, [-1.2, 0.9, -1.6, 0.5, 1.0, 0.8])
    T_target_pre_grasp = np.array([[1,  0,  0,  0.574],
                  [0, -1,  0, -0.2  ],
                  [0,  0, -1,  0.654],
                  [0,  0,  0,  1    ]])
    # points, times = cal_road_points(q, T_target_pre_grasp, joints)
    q_target,status = calculate_IK(T_target_pre_grasp,np.array(q, dtype=float),joints)
    if not status:
        print('IK error')
        return
    sender = SimulateSender(node)
    if USE_REAL_ROBOT:
        sender = RealJointSender(node)
    joint_controller = JointController(node,joints,q_target,JOINT_SPEED,sender)
    while not joint_controller.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    # send_trajectory(node, ['joint1','joint2','joint3','joint4','joint5', 'joint6'], points, times)
    # print(points)
    # print(times)
    # T_grasp = T_target_pre_grasp.copy()
    # T_grasp[2,3] = T_target_pre_grasp[2,3] - 0.12
    # print(f'T_pre:{T_target_pre_grasp}')
    # print(f'T_grasp:{T_grasp}')
    # print('start to cal down action')
    # down_action_way_points, down_action_times = calculate_direct_line_move(points[-1],T_grasp,joints)
    #send_trajectory(node, ['joint1','joint2','joint3','joint4','joint5', 'joint6'], down_action_way_points, down_action_times)
    line_controller = LineController(node,joints,[0,0,-0.12],0.03,sender)
    while not line_controller.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    # Start to collect the data of force sensor
    # ============================================================
    # force_sub_node = ForceDataNode(node)
    # input('现在去 rqt_graph 点刷新，看完按回车继续...')
    # mean_fxs,std_fxs = force_sub_node.get_zero_points_std()
    # mean_fx = mean_fxs[0]
    # std_fx = std_fxs[0]
    # calculate the horizontal movement
    # T_pull_horizontal_destination = T_grasp.copy()
    # T_pull_horizontal_destination[0, 3] -= 0.16
    print('start to cal horizontal movement action')
    # pull_action_way_points, pull_action_times = calculate_direct_line_move(down_action_way_points[-1],T_pull_horizontal_destination,joints)
    # print(down_action_way_points)
    # print(down_action_times)
    # 水平拉动塑料箱的动作
    # force_sub_node.start_monitoring(mean_fx,std_fx)
    # print('monitor on:', force_sub_node.monitor)
    # move_away_gripper = send_trajectory_until(node, ['joint1','joint2','joint3','joint4','joint5', 'joint6'], pull_action_way_points, [x*PULL_TIME_SCALE for x in pull_action_times],should_stop=lambda:force_sub_node.need_stop)
    # print('pull returned')
    # force_sub_node.stop_monitoring()
    # if move_away_gripper:
    #     move_away_arm(node,joints)
    line_controller = LineController(node,joints,[-0.12,0,0],0.03,sender)
    while not line_controller.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    # move_away_arm(node,joints)
    move_away_arm_line(node,joints,0.03,sender)



if __name__ == '__main__':
    main()
