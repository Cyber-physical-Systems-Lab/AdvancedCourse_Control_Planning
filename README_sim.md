# Nova5 + Robotiq 2F-85 仿真（Gazebo Classic）

模型来自实验室仓库 `All_Robot/robots/nova5_2f85/urdf/nova5_2f85.urdf`（Xuezhi 组装），
控制部分沿用 Dobot 的 ros2_control 配置，所以手臂的接口和以前完全一样。

## 文件

```
description/nova5_2f85_sim.urdf          能开合的夹具：手臂+夹具 + world 固定 + 关重力 + ros2_control + 插件 + 手腕力传感器
description/nova5_2f85_sim_rigid.urdf    固定张开的夹具（由下面的脚本生成，拉箱子用）
description/tools/make_rigid_gripper_urdf.py   从 nova5_2f85_sim.urdf 生成 _rigid 版本
description/controllers.yaml             控制器：nova5_group_controller（手臂 JTC）、joint_state_broadcaster、gripper_controller（夹具）
description/meshes/                      网格文件（nova5 7 个、robotiq_2f85 10 个）
description/shelf.sdf                    架子 + 3 个箱子（拉出来会耷拉、卡住，不会掉）
description/tools/make_shelf.py          生成 shelf.sdf 的脚本（尺寸参数都在文件顶部）
launch/sim.launch.py                     启动 Gazebo、生成机器人和架子、按顺序激活控制器
scripts/start_sim.sh                     启动仿真
scripts/reset_scene.sh                   复位：（夹具张开）→ 删架子 → 手臂回 home → 重新生成架子
scripts/go_home.sh                       手臂回 home / 零位
scripts/gripper.sh                       夹具 open / close / 指定角度（只在能开合的夹具下有用）
```

## 两种夹具

| 启动方式 | 模型 | 夹具 |
|---|---|---|
| `./start_sim.sh`（默认） | `nova5_2f85_sim_rigid.urdf` | **固定张开**，是一个刚体，没有夹具控制器。拉箱子用这个 |
| `./start_sim.sh gripper:=movable` | `nova5_2f85_sim.urdf` | 能开合，`/gripper_controller/gripper_cmd` |

为什么拉箱子要用固定夹具：在 Gazebo 里，能动的手指关节会给手腕力传感器带来假力。
手指关节停在 0.0（关节下限）时，什么都没碰也能读到 4～7 N；拉箱子时碰撞那一下，又会把这种假力触发出来。
拉箱子的时候夹具从来不合上，所以把手指关节都改成固定关节，Gazebo 会把整个夹具并进 Link6，
力传感器测到的就只有真实的接触力。真机上夹具张开并保持位置时，也相当于一个刚体。

改了 `nova5_2f85_sim.urdf` 以后，要重新生成固定版本：

```bash
python3 description/tools/make_rigid_gripper_urdf.py
```

## 用法（在 pulldrawer_dev 容器里）

```bash
cd /dobot_ws/shared/ros_ws/PullDrawerProject/scripts
./start_sim.sh                 # 终端 1：启动仿真（固定夹具）
./reset_scene.sh               # 终端 2：每次拉之前复位（箱子回原位、手臂回 home）
./go_home.sh                   # 只让手臂回 home
```

能开合的夹具（`./start_sim.sh gripper:=movable`）：

```bash
./gripper.sh open              # 张开到 0.05（不用 0.0：0.0 是关节下限，停在那里力传感器会读到假力）
./gripper.sh close             # 合上
./gripper.sh 0.4               # 开合到 0.4 rad（0.0 全开 ~ 0.725 全合）
```

固定夹具下运行 `gripper.sh` 会直接提示"夹具是固定张开的"并跳过，`reset_scene.sh` 照常能用。

## 接口

| 用途 | 名字 | 类型 |
|---|---|---|
| 手臂轨迹 | `/nova5_group_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory`（和以前一样） |
| 关节状态 | `/joint_states` | 固定夹具：只有 joint1~6；能开合的夹具：还有 finger_joint 和 5 个联动关节 |
| 手腕力传感器 | `/wrist_ft/wrench` | `geometry_msgs/msg/WrenchStamped`，joint6 上，Link6 坐标系，100 Hz，高斯噪声 0.2 |
| 箱子状态 | `/shelf/joint_states` | `drawer_i` = 箱子 i 往外移动了多少（m），`bin_i_tilt` = 倾斜角（rad，前端朝下是负值） |
| 夹具（只有能开合的夹具） | `/gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand`，`command.position` = finger_joint 角度 |

## 你的代码要用同一个模型

FK/IK 必须用同一个模型：实验室模型的 joint1、joint4 转轴是 +z（Dobot 的 Gazebo 模型是 −z）。
两种夹具的手臂部分完全一样，`assets/nova5_gazebo.urdf` 用 `nova5_2f85_sim.urdf` 的拷贝就行。

## 夹具几何（全开，finger_joint = 0.0）

- 手指沿 Link6 的 **x 轴** 开合
- 张开时两指垫间距约 78 mm（按网格估算）

## 架子和箱子（description/shelf.sdf，启动时自动加载）

不要架子：`./start_sim.sh shelf:=false`

- 架子在机器人 +x 方向：前沿 x = 0.70，深 0.45，宽 0.50，中心 y = −0.20（world）
- 3 层，层板上表面 z = 0.10 / 0.30 / 0.50（world），顶板 0.70；每层一个开口朝上的箱子：
  外形 0.40（x）× 0.34（y）× 0.15（高），壁厚 1 cm，0.8 kg，和层板的摩擦系数 0.5
- 箱子上沿到上一层层板底面只留 3 cm
- 哪个箱子伸出架子由 `make_shelf.py` 的 `OVERHANGS` 决定，现在是 `[0.0, 0.10, 0.0]`：中间的 **bin_1** 伸出 10 cm，是目标

箱子就放在层板上，靠接触和摩擦支撑。三个关节只把它限制在 x–z 平面里（能前后滑、上下动、前后倾）：
往外拉时正常滑动；重心越过层板前沿后，前端往下耷拉；后沿翘起来顶到上一层层板的底面，箱子就卡住了。

### 目标箱子 bin_1 和 Link6 位姿（base_link 坐标系 = world 下移 0.03 m）

- bin_1 前壁：外侧 x = 0.60，内侧 x = 0.61，y = −0.20，上沿 z = 0.42（world 0.45）
- 姿态都是朝下：R = diag(1, −1, −1)

| 位姿 | Link6 位置 |
|---|---|
| 预抓取 | (0.574, −0.20, 0.654) |
| 插进去（下降 0.12 m） | (0.574, −0.20, 0.534) |
| 拉出 0.16 m | (0.414, −0.20, 0.534) |

插进去以后（全开夹具）：里面那根手指离前壁内侧 3.5 mm，指尖在上沿下面 4.5 cm，
夹具里面的连杆（left_inner_knuckle）离前壁上沿 7 mm。

改尺寸：编辑 `description/tools/make_shelf.py` 顶部的参数，运行 `python3 make_shelf.py` 重新生成 shelf.sdf。
