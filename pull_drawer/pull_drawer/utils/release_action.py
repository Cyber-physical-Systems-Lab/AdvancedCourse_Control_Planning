import numpy as np

from pull_drawer.utils.action_pull import calculate_direct_line_move
from pull_drawer.utils.approach import ApproachNode
from pull_drawer.utils.constants import HOME_NOVA5, MOVE_AWAY_FIRST_RIGHT_DISTANCE, MOVE_AWAY_SECOND_UP_DISTANCE
from pull_drawer.utils.kinematics import forward_kinematics
from pull_drawer.utils.parse_urdf import JointConfig
from pull_drawer.utils.trajectory import cal_road_points, send_trajectory


def move_away_arm(node:ApproachNode,joints:list[JointConfig]):
    qs = []
    qs.extend(node.get_current_q())
    current_T = forward_kinematics(joints,qs)
    current_T[0,3] = current_T[0,3] + MOVE_AWAY_FIRST_RIGHT_DISTANCE
    move_away_action_way_points, move_away_action_times = calculate_direct_line_move(qs,current_T,joints)
    print('move_away_arm start to move the gripper to right')
    send_trajectory(node, ['joint1','joint2','joint3','joint4','joint5', 'joint6'], move_away_action_way_points, move_away_action_times)
    current_T[2,3] = current_T[2,3] + MOVE_AWAY_SECOND_UP_DISTANCE
    qs.clear()
    qs.extend(node.get_current_q())
    move_away_up_action_way_points, move_away_up_action_times = calculate_direct_line_move(qs,current_T,joints)
    print('move_away_arm start to move the gripper up')
    send_trajectory(node, ['joint1','joint2','joint3','joint4','joint5', 'joint6'], move_away_up_action_way_points, move_away_up_action_times)
    T_home = forward_kinematics(joints, HOME_NOVA5)
    qs.clear()
    qs.extend(node.get_current_q())
    points, times = cal_road_points(qs, T_home, joints)
    # send_trajectory(node, ['joint1','joint2','joint3','joint4','joint5', 'joint6'], points, times)
    send_trajectory(node, ['joint1','joint2','joint3','joint4','joint5', 'joint6'], [np.array(qs), np.array(HOME_NOVA5)], [0, 5.0])


