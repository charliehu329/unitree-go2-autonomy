# 自主导航（Nav2）

本文件记录 Go2 在 Gazebo Classic 11 下的完整导航链路：**场景 → 地图 → 定位 → 规划 → 控制**，
以及每一步在本机实测的结果。

## 核心设计：场景和地图同源

> 地图不靠 SLAM 建，而是**从场景几何直接生成**。

```
arena.world（SDF 几何）──┐
                         ├─→ scripts/sdf_to_map.py ─→ arena_gen.pgm + .yaml
                         │                              （零噪点、尺度精确）
maze.txt（ASCII 迷宫）───┘
                         └─→ scripts/maze_gen.py ────→ maze.world + maze.pgm/.yaml
                                                        （改一个字，场景和地图同时变）
```

**为什么不用 SLAM**：本机 SLAM 地图有放射状噪点（超量程射线把空地画到 20 m 外），
墙体边界毛糙，Nav2 的膨胀层会在噪声上生成假障碍。场地是我们自己搭的、几何已知，
从几何生成地图是更干净的做法，且天然保证「地图与场景严格一致」。

SLAM 仍然保留（`launch/slam.launch.py`），用于未知环境或对比实验。

## 一、生成地图

### 方案 A：从已有的 world 生成（arena）

```bash
cd ~/project_ws/src/unitree-go2-ros2-classic/go2_navigation
python3 scripts/sdf_to_map.py worlds/arena.world --out-dir maps --name arena_gen
```

脚本解析 SDF 里每个 `<model>` 的 `pose` + `box/cylinder` 几何，按 0.05 m 分辨率光栅化。
圆柱按圆形填充，方箱按矩形填充，四周留 0.5 m 空白。

实测输出：

```json
{ "resolution": 0.05, "origin": [-6.6, -6.6],
  "size_m": [13.2, 13.2], "pixels": [264, 264],
  "boxes": 7, "cylinders": 2 }
```

### 方案 B：从 ASCII 迷宫生成（狭道场景）

```bash
cd ~/project_ws/src/unitree-go2-ros2-classic/go2_navigation
python3 scripts/maze_gen.py maze/maze.txt --out-dir maze --name maze
```

`maze/maze.txt` 的字符含义：

| 字符 | 含义 |
|---|---|
| `#` | 墙 |
| `.` | 通路 |
| `S` | 起点 |
| `G` | 目标 |
| `N` | 狭道单元（自动加薄墙，净宽 0.85 m） |

当前迷宫：7×7 格，单格 1.2 m，整体 8.4×8.4 m，起点 (1.8, 6.6)，目标 (6.6, 1.8)。
脚本会先做 BFS 连通性检查，不连通直接报错。

## 二、启动仿真

> 所有终端默认使用 `ROS_DOMAIN_ID=77`（已在 `~/.bashrc` 中设置），无需再手动 export。

```bash
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source ~/project_ws/install-classic/setup.bash

# 先确认没有残留的 Gazebo 占着端口，否则新实例会静默 exit 255
ss -lntp | grep 11345

ros2 launch go2_navigation mapping.launch.py gui:=true
```

`mapping.launch.py` 启动：`gzserver` + `gzclient` + Go2 模型（带 2D 激光）+
CHAMP 控制节点 + 两个控制器。**它不建图**，名字是历史原因。

启动成功的标志：

- Gazebo 里看到 Go2 站在场地中央
- 终端出现 `Loaded joint_states_controller` / `Configured and activated`
- `ros2 topic echo /scan --once` 有 360 个距离值

## 三、启动 Nav2

```bash
source /opt/ros/humble/setup.bash
source ~/project_ws/install-classic/setup.bash

ros2 launch go2_navigation nav2.launch.py
```

一个 launch 包办三件事，**不需要再手动设参数、也不需要发 `/initialpose`**：

| 它加载的东西 | 位置 |
| --- | --- |
| 地图 | `maps/arena_gen.yaml`（默认），可用 `map:=` 覆盖 |
| 参数 | `config/nav2_go2.yaml` |
| 初始位姿 | `set_initial_pose.py` 等 AMCL 激活后按 spawn 参数发布 |

启动成功的标志：

```
[go2_initial_pose]: 等待 AMCL 激活后发布初始位姿 (0.00, 0.00, yaw=0.00)
[go2_initial_pose]: 已发布初始位姿，map→odom 变换应已建立
```

看到第二行，说明 `map` 坐标系已建立，RViz 可以正常显示了。

### 换场景：只改一个 scene

场景清单在 `config/scenes.yaml`，一个名字同时决定 world、地图和出生位姿：

```yaml
arena:
  world: worlds/arena.world
  map: maps/arena_gen.yaml
  start: {x: 0.0, y: 0.0, heading: 0.0}
maze:
  world: maze/maze.world
  map: maze/maze.yaml
  start: {x: 1.8, y: 6.6, heading: 0.0}
```

```bash
# 终端 1
ros2 launch go2_navigation mapping.launch.py gui:=true scene:=maze
# 终端 2
ros2 launch go2_navigation nav2.launch.py scene:=maze
```

两个 launch 都会打印一行核对信息：

```
[scene] maze | world=maze.world | 出生位姿=(1.8, 6.6, yaw=0.0)
[scene] maze | map=maze.yaml   | AMCL 初始位姿=(1.8, 6.6, yaw=0.0)
```

**两行的起点必须一致**，否则 AMCL 一开始就不知道自己在哪。需要临时挪位置时，
命令行传 `world_init_x/y/heading` 会覆盖场景值（两个 launch 都要传同样的值）。

## 四、参数取值理由

参数已固化在 `config/nav2_go2.yaml`（基于 `nav2_bringup` 默认值修改）。改这几处的理由：

| 参数 | 默认 | 本仓库 | 原因 |
| --- | --- | --- | --- |
| `robot_radius` | 0.22 | 0.30 | 机体半宽实测 0.156，含腿部外展与安全余量取 0.30 |
| `inflation_radius` | 0.55 | 0.22 | 默认把 1.2 m 走廊膨胀到不可通行 |
| `max_vel_x` / `max_speed_xy` | 0.26 | 0.25 | CHAMP 在 Fortress 实测上限约 0.3 m/s，超过会打滑、丢步 |
| `max_vel_theta` | 1.0 | 0.45 | CHAMP 转向会外甩，角速度过大时横向漂移更严重 |
| `set_initial_pose` | false | true | 让 AMCL 启动即可广播 `map→odom`，避免 RViz 报缺帧 |

需要临时调参时仍可用 `ros2 param set`，但**不要指望它跨重启保留**——要长期生效就改 YAML。

## 五、发目标

### 命令行

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
"{pose: {header: {frame_id: map}, pose: {position: {x: 4.5, y: -4.5, z: 0.0}, orientation: {w: 1.0}}}}"
```

### RViz

```bash
rviz2
```

RViz 配置要点（**容易踩的三个坑**）：

1. **Fixed Frame 必须是 `map`**，不是 `odom`
2. **Map 显示的 `Durability Policy` 要改成 `Transient Local`**
   `map_server` 只发一次地图（latched），RViz 默认 `Volatile` 收不到，会显示 `No map received`
3. **用 `2D Goal Pose` 发目标，不是 `2D Pose Estimate`**
   后者是设初始位姿用的，点了不会出现路线

要添加的显示项：

| 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/map` | Map | 静态地图 |
| `/global_costmap/costmap` | Map（Color Scheme 选 `costmap`） | 全局障碍与膨胀 |
| `/received_global_plan` | Path | 正在执行的全局路线 |
| `/local_plan` | Path | 局部路线 |
| `/scan` | LaserScan | 雷达实时回波 |

## 六、实测结果

**场地**：`arena.world`，12×12 m，四面围墙 + 5 个障碍物（3 方箱 + 1 长墙 + 2 圆柱）

| 项 | 数据 |
| --- | --- |
| 起点 | (0.00, 0.00) |
| 目标 | (4.50, −4.50) |
| 结果 | SUCCEEDED |
| 终点实际 | (4.487, −4.231) |
| 到点误差 | **0.269 m** |
| 行走距离 | 约 6.3 m |
| AMCL 定位误差 | 约 0.13 m（对比 Gazebo 真值） |

## 七、排错

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| RViz 显示 `No map received` | Map 的 QoS 是 `Volatile` | 改成 `Transient Local` |
| RViz 报 `Frame [map] does not exist` | AMCL 还没收到初始位姿，或 RViz 在别的 ROS 域 | 发 `/initialpose`；并确认 RViz 终端 `echo $ROS_DOMAIN_ID` 与仿真一致（本机默认 77） |
| 点目标没反应、没有路线 | 点的是 `2D Pose Estimate` | 换 `2D Goal Pose` |
| 规划器报 `failed to generate a valid path` | `robot_radius` 相对通道过宽 | 改小半径，或把通道加宽 |
| 机器人原地不动 | `/cmd_vel` 没人收 | 确认 `mapping.launch.py` 还在跑 |
| 重启后地图/定位/里程计行为异常（如 `/odom` 恒为 0、数值 1e16） | 上一轮 launch 的子节点没退干净，多套 `state_estimation` 同时写 `/odom/raw` | 先跑 `bash $(ros2 pkg prefix go2_navigation)/lib/go2_navigation/clean_sim.sh`，确认 `contact_sensor` 只剩 1 个再启动 |
| 启动就 `exit 255`、日志只有 `process has died` | 端口 11345 被残留 `gzserver` 占用 | `kill` 掉旧进程 |

## 八、已知限制

- **到点误差 0.27 m**：主要来自转向后航向修正，CHAMP 转向会外甩（见 Known Issues）。
- **狭道未验证**：`maze/maze.world` 的 0.85 m 通道尚未跑通，规划器在当前
  `robot_radius: 0.30` 下判为不可通行；需要改用 footprint 并降速。
