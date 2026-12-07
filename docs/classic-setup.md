# Gazebo Classic 11 仿真部署与验证

本流程在 Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11 上实测通过
（2026-12-07）。构建产物与其他工作区隔离，不污染系统 ROS 与 Fortress 环境。

## 1. 依赖

```bash
sudo apt install ros-humble-gazebo-ros2-control
```

已确认需要的其他依赖（本机原本已安装）：`gazebo_ros`、`gazebo_ros_pkgs`、
`controller_manager`、`robot_localization`、`xacro`、`teleop_twist_keyboard`。

默认加载的模型是 `xacro/robot.xacro`，不含 Velodyne，因此
`velodyne_description`、`velodyne_gazebo_plugins` **不安装也能跑底车**。

## 2. 编译

```bash
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash

cd ~/project_ws
colcon --log-base log-classic build \
  --base-paths src/unitree-go2-ros2-classic \
  --build-base build-classic \
  --install-base install-classic \
  --symlink-install \
  --packages-select champ champ_msgs champ_base champ_description \
                    champ_bringup champ_gazebo champ_teleop \
                    go2_description go2_config \
  --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
```

要点：

- `--log-base` 必须写在 `build` **前面**，否则报 `unrecognized arguments`。
- 显式列 `--packages-select`：包的依赖在 `package.xml` 里多为 `exec_depend`，
  `--packages-up-to go2_config` 只会编译 1 个包。
- **跳过 `champ_navigation`**：它依赖 `nav2_bringup`、`slam_toolbox`，做导航时再装。
- 用系统 `/usr/bin/python3` 编译，避免继承其他虚拟环境导致 `catkin_pkg` 缺失。

编译产出 9 个包，约 12 秒。

## 3. 启动

```bash
source ~/project_ws/install-classic/setup.bash
export ROS_DOMAIN_ID=82 ROS_LOCALHOST_ONLY=1

# 先确认 Gazebo master 端口空闲
ss -lntp | grep 11345

ros2 launch go2_config gazebo.launch.py gui:=true
```

判断启动成功：

- 终端出现 `Successfully spawned entity [go2]`
- `Successfully loaded controller joint_group_effort_controller into state active`
- `Successfully loaded controller joint_states_controller into state active`

**`gzclient` 报 `process has died ... exit code -6`**：GUI 崩溃，不影响
`gzserver` 与遥控。先用 `gui:=false` 验证运动，再处理显示问题。

## 4. 遥控

```bash
source /opt/ros/humble/setup.bash
source ~/project_ws/install-classic/setup.bash
export ROS_DOMAIN_ID=82 ROS_LOCALHOST_ONLY=1

ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

`i` 前进、`,` 后退、`j` 左转、`l` 右转、`k` 停车。焦点必须在该终端。

## 5. 验证项

```bash
# 关节反馈
ros2 topic echo /joint_states --once

# 速度指令是否被接收
ros2 topic info /cmd_vel --verbose

# 仿真真值位姿（Classic 用 /odom/ground_truth，Fortress 是 /odom_ground_truth）
ros2 topic echo /odom/ground_truth --once
```

判定通过的标准（用真值，不看 `/odom`）：

| 项 | 期望 |
| --- | --- |
| 站立 | z ≈ 0.216 m，姿态稳定 |
| 直行 0.15 m/s × 4 s | 前进约 0.48 m，横向 < 1 cm |
| 原地转向 0.35 rad/s × 4 s | 转向约 75°，机身平移约 0.145 m |

## 6. 排错

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 启动后立刻 `gzserver ... exit code 255` | 旧 `gzserver` 仍占用 master 端口 11345 | `ss -lntp \| grep 11345` 找到 PID → `kill -TERM <pid>` 后重试 |
| `Controller already loaded` 后激活失败 | 连到了残留仿真的旧服务 | 换一个未被占用的 `ROS_DOMAIN_ID` 重开 |
| 键盘无反应 | 遥控终端与仿真的 `ROS_DOMAIN_ID` 不一致 | 两边设成同一个域，改完必须重启遥控节点 |
| `colcon: error: unrecognized arguments: --log-base` | 全局参数位置错误 | 写到 `colcon` 与 `build` 之间 |
| `ModuleNotFoundError: catkin_pkg` | 编译用了别的 Python | 加 `-DPython3_EXECUTABLE=/usr/bin/python3` |
| `not found: .../bag_recorder_nodes/local_setup.bash` | `~/.bashrc` 里 source 了已损坏的 `~/ros2_ws` | 在本终端 `unset` 相关变量后只 source Humble |

## 7. 关闭与清理

`ros2 launch` 被中断时，`gzserver` 常残留：

```bash
ps -eo pid,args | grep '[g]zserver'
kill -TERM <pid>
ss -lntp | grep 11345
```
