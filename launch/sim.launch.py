"""Gazebo Classic: Nova5 + Robotiq 2F-85 with ros2_control.

Based on Dobot's dobot_gazebo/launch/gazebo_moveit.launch.py; only the robot model changed
and a gripper controller was added.

Run (inside the container):
  ros2 launch /dobot_ws/shared/ros_ws/PullDrawerProject/launch/sim.launch.py                    # rigid open gripper + shelf
  ros2 launch /dobot_ws/shared/ros_ws/PullDrawerProject/launch/sim.launch.py gripper:=movable   # gripper that can open/close
  ros2 launch /dobot_ws/shared/ros_ws/PullDrawerProject/launch/sim.launch.py shelf:=false       # robot only

gripper:=rigid (default)  description/nova5_2f85_sim_rigid.urdf
    The gripper is one rigid body, frozen fully open. No gripper controller.
    Use this for the bin-pulling task: the wrist F/T sensor then only sees real contact forces
    (the movable gripper joints put false forces of 4-7 N on it).
gripper:=movable          description/nova5_2f85_sim.urdf
    finger_joint + 5 mimic joints, controlled by /gripper_controller/gripper_cmd.

Provides:
  /nova5_group_controller/follow_joint_trajectory   arm  (control_msgs/action/FollowJointTrajectory)
  /gripper_controller/gripper_cmd                    gripper, only with gripper:=movable (control_msgs/action/GripperCommand)
  /joint_states                                      joint1..joint6 (+ finger_joint and the mimic joints with gripper:=movable)
  /wrist_ft/wrench                                   F/T sensor on joint6, Link6 frame (geometry_msgs/msg/WrenchStamped)
  /shelf/joint_states                                drawer_0..2 (how far each bin is pulled out, m), bin_i_tilt (rad)
"""
import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DESC_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'description'))
URDF_FILES = {
    'rigid': os.path.join(DESC_DIR, 'nova5_2f85_sim_rigid.urdf'),
    'movable': os.path.join(DESC_DIR, 'nova5_2f85_sim.urdf'),
}
SHELF_FILE = os.path.join(DESC_DIR, 'shelf.sdf')
ENTITY_NAME = 'nova5_2f85'


def load_controller(name):
    return ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', name],
        output='screen')


def launch_setup(context):
    gripper = LaunchConfiguration('gripper').perform(context)
    if gripper not in URDF_FILES:
        raise RuntimeError(f"gripper:={gripper} is not valid, use gripper:=rigid or gripper:=movable")

    with open(URDF_FILES[gripper], 'r') as f:
        robot_description = f.read().replace('__DESC_DIR__', DESC_DIR)
    # spawn_entity.py (lxml) rejects an <?xml ... encoding=...?> line, and gazebo_ros2_control passes the
    # URDF on as a YAML parameter where e.g. ": " inside a comment breaks parsing -> drop both
    robot_description = re.sub(r'^\s*<\?xml[^>]*\?>', '', robot_description)
    robot_description = re.sub(r'<!--.*?-->', '', robot_description, flags=re.S)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')))

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}])

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', ENTITY_NAME],
        output='screen')

    spawn_shelf = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-file', SHELF_FILE, '-entity', 'shelf'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('shelf')))

    load_jsb = load_controller('joint_state_broadcaster')
    load_arm = load_controller('nova5_group_controller')

    # same order as Dobot's launch: spawn robot -> broadcaster -> arm (-> gripper)
    actions = [
        RegisterEventHandler(OnProcessExit(target_action=spawn_entity, on_exit=[load_jsb])),
        RegisterEventHandler(OnProcessExit(target_action=load_jsb, on_exit=[load_arm])),
    ]
    if gripper == 'movable':
        load_gripper = load_controller('gripper_controller')
        actions.append(RegisterEventHandler(OnProcessExit(target_action=load_arm, on_exit=[load_gripper])))
    return actions + [gazebo, robot_state_publisher, spawn_entity, spawn_shelf]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('shelf', default_value='true',
                              description='spawn the shelf with bins (description/shelf.sdf)'),
        DeclareLaunchArgument('gripper', default_value='rigid',
                              description='rigid: gripper frozen fully open (bin pulling); movable: gripper can open/close'),
        OpaqueFunction(function=launch_setup),
    ])
