#!/usr/bin/env python3
"""Make a rigid (always open) version of the sim URDF for the bin-pulling task.

Input : description/nova5_2f85_sim.urdf        (movable gripper: finger_joint + 5 mimic joints)
Output: description/nova5_2f85_sim_rigid.urdf  (gripper joints turned into fixed joints)

Why: in Gazebo the movable gripper joints put false forces on the wrist F/T sensor
(a finger joint sitting on its limit gave 4-7 N with nothing touching, and an impact during
the pull switched the same false force on again). The task never closes the gripper, so here
the gripper is one rigid body, frozen at OPEN_ANGLE. Gazebo merges ("lumps") all gripper links
into Link6, so the F/T sensor on joint6 only sees real contact forces.

Run from anywhere:  python3 description/tools/make_rigid_gripper_urdf.py
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

DESC_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
SRC = os.path.join(DESC_DIR, 'nova5_2f85_sim.urdf')
DST = os.path.join(DESC_DIR, 'nova5_2f85_sim_rigid.urdf')

OPEN_ANGLE = 0.0   # finger_joint angle the gripper is frozen at (0.0 = fully open, fingers 3.5 mm from the bin wall)
GRIPPER_JOINTS = {   # joint name -> multiplier of finger_joint
    'finger_joint': 1.0,
    'left_inner_knuckle_joint': 1.0,
    'left_inner_finger_joint': -1.0,
    'right_inner_knuckle_joint': -1.0,
    'right_inner_finger_joint': 1.0,
    'right_outer_knuckle_joint': -1.0,
}


def rpy_to_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx          # URDF convention


def matrix_to_rpy(m):
    p = math.asin(max(-1.0, min(1.0, -m[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(m[2, 1], m[2, 2])
        y = math.atan2(m[1, 0], m[0, 0])
    else:                         # gimbal lock
        r = 0.0
        y = math.atan2(-m[0, 1], m[1, 1])
    return r, p, y


def axis_angle(axis, q):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * k @ k


def main():
    tree = ET.parse(SRC)
    robot = tree.getroot()

    # 1. gripper joints -> fixed; fold the open angle into the joint origin
    for joint in robot.findall('joint'):
        name = joint.get('name')
        if name not in GRIPPER_JOINTS:
            continue
        q = GRIPPER_JOINTS[name] * OPEN_ANGLE
        origin = joint.find('origin')
        if origin is None:
            origin = ET.SubElement(joint, 'origin', xyz='0 0 0', rpy='0 0 0')
        axis_el = joint.find('axis')
        axis = [float(v) for v in (axis_el.get('xyz') if axis_el is not None else '1 0 0').split()]
        rot = rpy_to_matrix(*[float(v) for v in origin.get('rpy', '0 0 0').split()]) @ axis_angle(axis, q)
        origin.set('rpy', ' '.join(f'{v:.9g}' for v in matrix_to_rpy(rot)))
        joint.set('type', 'fixed')
        for tag in ('axis', 'limit', 'dynamics', 'mimic', 'safety_controller', 'calibration'):
            for el in joint.findall(tag):
                joint.remove(el)

    # 2. ros2_control: only the arm joints are left
    for rc in robot.findall('ros2_control'):
        for j in rc.findall('joint'):
            if j.get('name') in GRIPPER_JOINTS:
                rc.remove(j)

    # 3. drop <gazebo> blocks that point at a removed joint (if any)
    for gz in robot.findall('gazebo'):
        if gz.get('reference') in GRIPPER_JOINTS:
            robot.remove(gz)

    ET.indent(tree, space='  ')
    tree.write(DST, encoding='unicode', xml_declaration=False)   # no <?xml ...?> line: spawn_entity.py rejects it
    print(f'wrote {DST} (gripper frozen at finger_joint = {OPEN_ANGLE})')


if __name__ == '__main__':
    main()
