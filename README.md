# Unitree Go2 Autonomy

Unitree Go2 四足机器人的自主能力开发项目：在 Gazebo 中搭建可复现的四足仿真基线，
逐步实现自主导航、避障、上下台阶与操作臂抓取。

本仓库以 Gazebo Classic 11 为起点（fork 自 [anujjain-dev/unitree-go2-ros2](https://github.com/anujjain-dev/unitree-go2-ros2)），
运动控制沿用 [CHAMP](https://github.com/chvmp/champ) 开源四足步态框架。

## Status

| 能力 | 状态 | 说明 |
| --- | --- | --- |
| Gazebo Classic 11 仿真底座 | ✅ 已验证 | 站立 / 直行 / 原地转向 / 停车 |
| Gazebo Fortress 仿真底座 | ✅ 已验证 | 在独立工作区验证，尚未合并进本仓库 |
| 自主导航（Nav2） | ⬜ 未开始 | 缺 `nav2_bringup`、`slam_toolbox` 依赖 |
| 建图 / 定位 | ⬜ 未开始 | 2D LiDAR 已具备 |
| 上下台阶 | ⬜ 未开始 | 需达标台阶场景与专用落足控制 |
| 操作臂与抓取 | ⬜ 未开始 | 需自研 ≥3 自由度机械臂 |

> 「已验证」= 在本机启动成功并有仿真真值位姿数据佐证，见下方实测记录。

## Verified Results

平地动作在 Gazebo 中按仿真真值位姿测量，指令由 `/cmd_vel` 直接下发。

**Gazebo Classic 11**

| 动作 | 指令 | 实测 |
| --- | --- | --- |
| 站立 | 零速度 | z ≈ 0.216 m，姿态稳定 |
| 直行 | 0.15 m/s × 4 s | 前进 0.48 m，横向 6 mm，航向漂移 0.55° |
| 原地转向 | 0.35 rad/s × 4 s | 转向 74.5°，机身平移 0.145 m |

**Gazebo Fortress（对照）**

| 动作 | 指令 | 实测 |
| --- | --- | --- |
| 站立 | 零速度 | z ≈ 0.235 m |
| 直行 | 0.20 m/s × 5 s | 前进 0.77 m，航向漂移 4.5° |
| 原地转向 | 0.35 rad/s × 4 s | 转向 80°，机身平移 0.25 m |

两版转向都会外甩，但都不满足严格原地转向。原因在 CHAMP 的
`leg_controller.h`：角速度被压缩成单一标量横向速度 `ω·r`，丢掉了逐腿的
`ω × r_i` 矢量分量。

## Quick Start

完整命令与排错见 [docs/classic-setup.md](docs/classic-setup.md)，里程碑与实测数据见
[docs/milestones.md](docs/milestones.md)。最短路径：

```bash
# 依赖
sudo apt install ros-humble-gazebo-ros2-control

# 编译（与其他工作区隔离）
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
cd ~/project_ws
colcon --log-base log-classic build \
  --base-paths src/unitree-go2-ros2-classic \
  --build-base build-classic \
  --install-base install-classic \
  --symlink-install

# 启动
source ~/project_ws/install-classic/setup.bash
export ROS_DOMAIN_ID=82 ROS_LOCALHOST_ONLY=1
ros2 launch go2_config gazebo.launch.py gui:=true
```

另开终端遥控：

```bash
source /opt/ros/humble/setup.bash
source ~/project_ws/install-classic/setup.bash
export ROS_DOMAIN_ID=82 ROS_LOCALHOST_ONLY=1
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Structure

```
champ/                      CHAMP 核心库、控制节点与 Gazebo 接入
  champ/                    步态与逆运动学库（header-only）
  champ_base/               四足控制节点与状态估计
  champ_gazebo/             仿真启动、接触传感器
  champ_bringup/            控制链启动与 EKF
  champ_description/        CHAMP 通用模型
  champ_msgs/               自定义消息
  champ_config/             CHAMP 通用配置
  champ_navigation/         Nav2 接入（当前未编译）
champ_teleop/               键盘遥控
robots/
  descriptions/go2_description/   Go2 模型、ros2_control 与插件配置
  configs/go2_config/             启动文件、步态与场景配置
docs/
  classic-setup.md          已验证的编译与启动流程
  upstream/README.md        上游原始说明（保留供追溯）
```

控制链路：

```
/cmd_vel → CHAMP 足端轨迹 + 逆解 → JointTrajectory(effort)
        → gazebo_ros2_control → Gazebo 物理
        → /joint_states + IMU + 足端接触 → 状态估计 + EKF → /odom + TF
```

## Known Issues

- **原地转向外甩**：CHAMP 角速度处理为单标量，转向时必然侧移，狭道拐角需留余量。
- **腿部里程计漂移**：`/odom` 与实际位移存在偏差，导航前需要标定 `odom_scaler` 或引入外部定位。
- **Gazebo master 端口残留**：`gzserver` 未正常退出会占用 11345，新启动静默 `exit 255`；重跑前检查端口。
- **`champ_navigation` 未编译**：依赖 `nav2_bringup`、`slam_toolbox`，做导航前需安装。
- **Velodyne 相关包缺失**：默认模型不加载 3D 雷达，需要时另装 `velodyne_description` 等。

## Roadmap

1. 补齐 Nav2 与 SLAM，完成 4×4 以上含狭道迷宫的自主导航
2. 障碍物感知与避障
3. 达标台阶场景（上下各 ≥3 级、高 ≥10 cm、深 ≥15 cm）与越障控制
4. 自研 ≥3 自由度操作臂，完成抓取任务
5. 两个仿真版本合并为统一入口

## Credits

- 上游项目：[anujjain-dev/unitree-go2-ros2](https://github.com/anujjain-dev/unitree-go2-ros2)（commit `fdac259`）
- 步态框架：[CHAMP](https://github.com/chvmp/champ)（BSD）
- 机器人模型：[unitree_ros](https://github.com/unitreerobotics/unitree_ros)（BSD-3）
- 上游说明原文保留在 [docs/upstream/README.md](docs/upstream/README.md)
