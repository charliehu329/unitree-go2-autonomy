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
| 2D 雷达与里程计标定 | ✅ 已验证 | 360 线 / 8 m 量程；`odom_scaler` 标定后 odom/真值 ≈ 1.02 |
| 自主导航（Nav2，空地到点） | ✅ 已验证 | 6.3 m 路径到点误差 0.269 m，见 [docs/navigation.md](docs/navigation.md) |
| 建图（SLAM） | ✅ 可用，有噪声 | arena 12×12 m 可建图，存在放射状噪点；导航改用几何生成地图 |
| 狭道导航（0.85 m） | ✅ 已验证 | 迷宫起点到终点全程含狭道，到点误差 0.18 m |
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

**自主导航（Nav2，Gazebo Classic 11）**

场地 `arena.world`：12×12 m，四面围墙 + 5 个障碍物。指令为 Nav2 目标点。

| 指标 | 实测 |
| --- | --- |
| 起点 / 目标 | (0.00, 0.00) → (4.50, −4.50) |
| 结果 | SUCCEEDED |
| 终点实际位姿 | (4.487, −4.231) |
| 到点误差 | **0.269 m** |
| 行走距离 | 约 6.3 m |
| AMCL 定位误差 | 约 0.13 m（对比真值） |

链路：`AMCL 定位 → 全局规划 → DWB 局部控制 → /cmd_vel → CHAMP → 腿`。
完整步骤与参数含义见 [docs/navigation.md](docs/navigation.md)。

## Quick Start

详细步骤分别见：[docs/classic-setup.md](docs/classic-setup.md)（环境与遥控）、
[docs/navigation.md](docs/navigation.md)（导航全流程）、[docs/milestones.md](docs/milestones.md)（实测记录）。

### 0. 编译一次

```bash
sudo apt install ros-humble-gazebo-ros2-control ros-humble-nav2-bringup ros-humble-slam-toolbox

unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
cd ~/project_ws
colcon --log-base log-classic build \
  --base-paths src/unitree-go2-ros2-classic \
  --build-base build-classic \
  --install-base install-classic \
  --symlink-install
```

> 所有终端默认使用 `ROS_DOMAIN_ID=77`（已在 `~/.bashrc` 中设置），无需再手动 export。

### A. 跑仿真 + 键盘遥控

终端 1（仿真，带 2D 雷达）：

```bash
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/project_ws/install-classic/setup.bash
ros2 launch go2_navigation mapping.launch.py gui:=true
```

终端 2（遥控，`i/,/j/l/k`）：

```bash
source /opt/ros/humble/setup.bash
source ~/project_ws/install-classic/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=0.35
```

### B. 自主导航

终端 1 同上启动仿真，终端 2 起导航：

```bash
source /opt/ros/humble/setup.bash
source ~/project_ws/install-classic/setup.bash
ros2 launch go2_navigation nav2.launch.py
```

**就这两步。** `nav2.launch.py` 已内置：

- 地图：`maps/arena_gen.yaml`（由 `arena.world` 几何生成）
- 参数：`config/nav2_go2.yaml`（`robot_radius` 0.30、`inflation_radius` 0.22、
  0.25 m/s、0.45 rad/s）
- 初始位姿：等 AMCL 激活后按场景起点自动发布 `/initialpose`

换场景只改一个词。两个 launch 用同一个 `scene`，world / 地图 / 出生位姿自动对齐：

```bash
# 终端 1
ros2 launch go2_navigation mapping.launch.py gui:=true scene:=maze
# 终端 2
ros2 launch go2_navigation nav2.launch.py scene:=maze
```

场景定义在 `go2_navigation/config/scenes.yaml`：

| 场景 | world | 地图 | 起点 |
| --- | --- | --- | --- |
| `arena`（默认） | `worlds/arena.world` | `maps/arena_gen.yaml` | (0.0, 0.0) |
| `maze` | `maze/maze.world` | `maze/maze.yaml` | (1.8, 6.6) |

新增场景就往这个文件加一段；`world_init_x/y/heading` 仍可在命令行覆盖。
两个 launch 启动时会各自打印一行 `[scene] ...`，对着看一眼就知道有没有对齐。

然后在 RViz 里点 `2D Goal Pose` 发目标（**注意不是 `2D Pose Estimate`**），
或用命令行：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: map}, pose: {position: {x: 4.5, y: -4.5, z: 0.0}, orientation: {w: 1.0}}}}"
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
  champ_navigation/         Nav2 接入（上游遗留，未使用）
champ_teleop/               键盘遥控
robots/
  descriptions/go2_description/   Go2 模型、ros2_control 与插件配置
  configs/go2_config/             启动文件、步态与场景配置
go2_navigation/             ★ 本项目导航包
  launch/mapping.launch.py       仿真入口（带 2D 雷达的 Go2）
  launch/nav2.launch.py          导航入口（地图 + 参数 + 初始位姿）
  launch/slam.launch.py          SLAM 建图入口
  config/nav2_go2.yaml           Go2 专用 Nav2 参数
  config/scenes.yaml             场景清单（world / 地图 / 出生位姿）
  rviz/nav.rviz                  预配置的 RViz 布局
  worlds/arena.world             12×12 m 测试场地
  maps/arena_gen.pgm/.yaml       由 arena.world 几何生成的地图（导航用）
  maps/arena.pgm/.yaml           SLAM 建图结果（有噪点，仅对照）
  scripts/sdf_to_map.py          SDF → 2D 地图生成器
  scripts/maze_gen.py            ASCII 迷宫 → world + 地图生成器
  scripts/set_initial_pose.py    AMCL 激活后按 spawn 参数发初始位姿
  maze/maze.txt                  狭道迷宫定义（7×7 格，0.85 m 通道）
docs/
  classic-setup.md          已验证的编译与启动流程
  navigation.md             导航全流程、参数含义与排错
  milestones.md             里程碑与实测数据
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
- **腿部里程计漂移**：`odom_scaler` 已标定（0.9 → 3.5，odom/真值 ≈ 1.02），但打滑造成的
  残余误差仍在，狭道内主要靠 AMCL 纠偏。
- **到点误差 0.269 m**：偏大，主要来自终点航向修正阶段——转向外甩把位置带偏。
  收紧 `xy_goal_tolerance` 前先解决转向问题。
- **残留节点污染**：后台启动或崩溃后 champ/gazebo 子进程会留成孤儿，多套 `state_estimation` 同写 `/odom/raw` 会让里程计变成 0 或 1e16，症状酷似「里程计坏了」。启动前跑 `bash $(ros2 pkg prefix go2_navigation)/lib/go2_navigation/clean_sim.sh`（`--check` 只报告）。
- **Gazebo master 端口残留**：`gzserver` 未正常退出会占用 11345，新启动静默 `exit 255`；重跑前检查端口。

## Roadmap

1. ✅ 补齐 Nav2 与 SLAM，完成空地到点导航（到点误差 0.269 m）
2. 过 0.85 m 狭道：改用 footprint、降速、调 AMCL，做 1.2 / 1.0 / 0.85 m 三档通过率测试
3. 完整 4×4 以上含狭道迷宫的自主导航
4. 障碍物感知与动态避障
5. 达标台阶场景（上下各 ≥3 级、高 ≥10 cm、深 ≥15 cm）与越障控制
6. 自研 ≥3 自由度操作臂，完成抓取任务
7. ✅ 导航参数固化进 `config/nav2_go2.yaml` + `nav2.launch.py`，启动只需两条命令
8. 两个仿真版本合并为统一入口

## Credits

- 上游项目：[anujjain-dev/unitree-go2-ros2](https://github.com/anujjain-dev/unitree-go2-ros2)（commit `fdac259`）
- 步态框架：[CHAMP](https://github.com/chvmp/champ)（BSD）
- 机器人模型：[unitree_ros](https://github.com/unitreerobotics/unitree_ros)（BSD-3）
- 上游说明原文保留在 [docs/upstream/README.md](docs/upstream/README.md)
