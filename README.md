# Pull Drawer Project

English | [中文](README_zh.md)

A Dobot Nova5 arm with a Robotiq 2F-85 gripper pulls an open plastic bin (no handle) out of a shelf.
The bin is pulled until it tips forward and wedges under the shelf above, so it does not fall when released.
The bin may contain objects of unknown weight, so the arm does not stop at a fixed distance.
It uses the wrist force sensor to decide when to stop.

Runs in simulation (ROS 2 Humble + Gazebo Classic). The kinematics (FK, Jacobian, IK) are written from scratch.

## How it works

1. Read the current joint angles from `/joint_states`.
2. Move to the pre-grasp pose: gripper pointing down, open, above the bin's front wall.
3. Move straight down 0.12 m, so the fingers sit on both sides of the front wall.
4. Tare the force sensor: measure the zero point and noise while the arm is still.
5. Pull straight out, slowly (about 3 cm/s), while watching the force:
   - contact: Fx is above 5 × noise for 3 samples in a row;
   - baseline: the median of the 10-sample average of Fx while the bin slides;
   - stop signal: the 10-sample average falls below 50 % of the baseline for 5 samples in a row (the bin starts tipping).

## Files

```
test.py                         main script: runs steps 1–5
utils/parse_urdf.py             read joints from the URDF
utils/kinematics.py             forward kinematics, Jacobian, inverse kinematics (damped least squares)
utils/trajectory.py             joint-space waypoints, send trajectories to the arm controller
utils/action_pull.py            straight-line (Cartesian) moves
utils/approach.py               node that subscribes to /joint_states
utils/force_sensor/             tare, contact detection, stop detection
utils/constants.py              all tuning values
assets/nova5_gazebo.urdf        robot model used by the kinematics
description/ launch/ scripts/   simulation, see README_sim.md
```

## Requirements

- ROS 2 Humble, Gazebo Classic 11
- `gazebo_ros_pkgs`, `gazebo_ros2_control`, `joint_trajectory_controller`, `joint_state_broadcaster`
- Python: `numpy`, `scipy`

## Run

```bash
# terminal 1: start the simulation
./scripts/start_sim.sh

# terminal 2: reset the scene, then run
./scripts/reset_scene.sh
python3 test.py
```

## Status

- Done (simulation): approach, descent, pull, tare, contact detection, stop-signal detection
- In progress: stop the arm when the signal comes, then back off and lift
- Not yet: real robot
