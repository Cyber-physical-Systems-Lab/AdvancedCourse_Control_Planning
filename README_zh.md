# Pull Drawer Project（拉箱子）

[English](README.md) | 中文

用 Dobot Nova5 机械臂和 Robotiq 2F-85 夹爪，把架子上一个开口朝上、没有把手的塑料箱子拉出来。
箱子拉出来以后会往前倾，卡在上一层隔板下面，松手以后也不会掉下来。
箱子里会放重量未知的东西，所以不能拉到固定的距离就停，要用手腕上的力传感器来判断什么时候停。

在仿真里运行（ROS 2 Humble + Gazebo Classic）。正运动学、雅可比矩阵、逆运动学都是自己写的。

## 流程

1. 从 `/joint_states` 读取当前的关节角。
2. 移动到预抓取位姿：夹爪朝下、张开，在箱子前壁的正上方。
3. 直线往下 0.12 m，让两根手指分别跨在前壁的里外两侧。
4. 力传感器去皮：手臂停着的时候，测出零点和噪声。
5. 慢慢（约 3 cm/s）直线往外拉，同时看力：
   - 碰上：Fx 连续 3 个点大于 5 倍噪声；
   - 基准：箱子平着滑的时候，Fx 的 10 点平均，取中位数；
   - 停止信号：10 点平均连续 5 个点低于基准的 50%，说明箱子开始往前倾了。

## 文件

```
test.py                         主程序：执行上面 1～5 步
utils/parse_urdf.py             从 URDF 读取关节信息
utils/kinematics.py             正运动学、雅可比矩阵、逆运动学（阻尼最小二乘）
utils/trajectory.py             关节空间路点，把轨迹发给手臂控制器
utils/action_pull.py            直线（笛卡尔空间）运动
utils/approach.py               订阅 /joint_states 的节点
utils/force_sensor/             去皮、碰上检测、停止检测
utils/constants.py              所有可调的参数
assets/nova5_gazebo.urdf        运动学计算用的机器人模型
description/ launch/ scripts/   仿真环境，见 README_sim.md
```

## 依赖

- ROS 2 Humble，Gazebo Classic 11
- `gazebo_ros_pkgs`、`gazebo_ros2_control`、`joint_trajectory_controller`、`joint_state_broadcaster`
- Python：`numpy`、`scipy`

## 运行

```bash
# 终端 1：启动仿真
./scripts/start_sim.sh

# 终端 2：复位场景，然后运行
./scripts/reset_scene.sh
python3 test.py
```

## 进度

- 已完成（仿真）：接近、下降、拉出、去皮、碰上检测、停止信号检测
- 进行中：收到停止信号后让手臂停下，再退出、抬起
- 还没做：真机
