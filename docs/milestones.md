# 里程碑记录

每个里程碑记录：**日期 / 目标 / 实测数据 / 证据（视频、截图、数据文件）**。
数据优先用 Gazebo 真值位姿，不用 `/odom` 自报值。

## 总览

| 日期 | 里程碑 | 结果 | 证据 |
| --- | --- | --- | --- |
| 2026-12-07 | Gazebo Fortress 平地底座 | ✅ 通过 | 数据：`log/rl-flat-trial/champ/motion.json`（本地） |
| 2026-12-07 | Gazebo Classic 平地底座 | ✅ 通过 | 数据：`log/classic-trial/`（本地），视频待补 |
| 2026-12-07 | SLAM 建图（arena，12×12 m） | 🚧 首版可用，有放射状噪声 | `go2_navigation/maps/arena.pgm` |
| 2026-12-07 | 自主导航（Nav2，空地到点） | ✅ 通过，到点误差 0.269 m | 数据：`log/classic-trial/goal_arena.log`（本地），视频待补 |
| 2026-12-07 | 狭道导航（0.85 m 迷宫） | ✅ 通过，到点误差 0.18 m | `log/classic-trial/maze_clean2_goal.log`（本地） |
| — | 障碍物感知与避障 | ⬜ 未开始 | — |
| — | 上下台阶（上下各 ≥3 级，高 ≥10 cm，深 ≥15 cm） | ⬜ 未开始 | — |
| — | 3 自由度机械臂与抓取 | ⬜ 未开始 | — |
| — | 完整任务串联 | ⬜ 未开始 | — |

## 2026-12-07 · Gazebo Fortress 平地底座

环境：Ubuntu 22.04 / ROS 2 Humble / Gazebo Fortress 6.18.0 / CHAMP

| 动作 | 指令 | 实测（真值） |
| --- | --- | --- |
| 站立 | 零速度 | z ≈ 0.235 m，倾斜 < 1° |
| 直行 | 0.20 m/s × 5 s | 前进 0.771 m，横向 7 mm，航向漂移 4.5° |
| 原地转向 | 0.35 rad/s × 4 s | 转向 80.1°，机身平移 0.25 m |
| 停车 | 零速度 | 位移 < 1 mm |

## 2026-12-07 · Gazebo Classic 11 平地底座

环境：Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 11.10.2 / CHAMP

| 动作 | 指令 | 实测（真值） |
| --- | --- | --- |
| 站立 | 零速度 | z ≈ 0.216 m，姿态稳定 |
| 直行 | 0.15 m/s × 4 s | 前进 0.482 m，横向 6 mm，航向漂移 0.55° |
| 原地转向 | 0.35 rad/s × 4 s | 转向 74.5°，机身平移 0.145 m |

## 阶段结论

- 两版都能完成站立、直行、转向、停车，控制链路正常。
- **原地转向都会外甩**：Classic 0.145 m 优于 Fortress 0.25 m，但都不满足严格原地转向。
- 根因在 `champ/include/champ/leg_controller/leg_controller.h`：角速度被压缩成
  单一标量横向速度 `ω·r`，丢掉逐腿 `ω × r_i` 的矢量分量。
- 转向余量要按 0.15–0.25 m 预估，狭道拐角不能按理论零偏移设计。

## 2026-12-07 · SLAM 建图（arena，进行中）

环境：同 Classic 基线；新增 `go2_navigation` 包

**过程与修正**

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `/odom` 位移只有真值的 30% | CHAMP `gait.yaml` 的 `odom_scaler: 0.9` 偏低 | 改为 **3.5**，实测比值 0.30 → **1.02** |
| 扫描只有 40 线、3.5 m 量程，看不到 12 m 场地四壁 | 上游 `laser.xacro` 参数过小 | 自建 `mapping_robot.xacro`：**360 线 / 20 m / 15 Hz** |
| 地图只有 9 m 见方、墙体缺失 | `slam.yaml` 的 `max_laser_range: 5.0` 把 6 m 外的墙丢掉 | 本包 `config/slam.yaml` 设为 **20.0** |
| 上游 `go2_config/gazebo.launch.py` 的 `description_path` 写死 | 传参无效 | 自建 `go2_navigation/launch/mapping.launch.py` |

**结果（首次可用）**

- 地图尺寸 240×239 格 @ 0.05 m ≈ **12.0 × 12.0 m**，覆盖整个 arena
- 占用 2.2%，未知 25.0%
- 四面墙闭合，5 个障碍物（2 个方箱、1 道长墙、2 个圆柱）可辨认
- 仍有明显**放射状噪点**（超量程射线把空地画到 20 m 外），Nav2 使用前需要清理

**待办**：降低噪声（雷达 max 量程/`min_pass_through` 调参）、补建图路线覆盖、导出最终地图

## 2026-12-07 · 自主导航（Nav2，空地到点）

**目标**：让 Go2 在 Gazebo 中自主接收目标点并规划、避障、到点停车。

**环境**：Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11.10.2，CHAMP 步态，
`nav2_bringup` 默认参数 + 运行时覆盖 4 项。

**关键决策：地图从场景几何生成，不用 SLAM**

SLAM 地图有放射状噪点，墙体毛糙，Nav2 膨胀层会在噪声上生成假障碍。
场地是我们自己搭的、几何已知，直接解析 SDF 生成地图更干净：

```
worlds/arena.world ──scripts/sdf_to_map.py──→ maps/arena_gen.pgm/.yaml
```

输出：264×264 格 @ 0.05 m，原点 (−6.6, −6.6)，覆盖 13.2×13.2 m，
7 个方箱 + 2 个圆柱全部按几何精确填充，**零噪点**。

**指令**

```bash
ros2 launch go2_navigation mapping.launch.py gui:=false           # 仿真
ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true \
  map:=.../maps/arena_gen.yaml                                    # Nav2
# 运行时参数：robot_radius 0.30 / inflation 0.22 / max_vel_x 0.25 / max_vel_theta 0.45
ros2 action send_goal /navigate_to_pose ... (4.5, -4.5)
```

**实测**

| 指标 | 结果 |
| --- | --- |
| 起点 / 目标 | (0.00, 0.00) → (4.50, −4.50) |
| 目标状态 | SUCCEEDED |
| 终点实际 | (4.487, −4.231) |
| 到点误差 | **0.269 m** |
| 行走距离 | 约 6.3 m |
| AMCL 定位误差 | 约 0.13 m（对比真值） |

**过程与修正**

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 迷宫（1.2 m 走廊 + 0.85 m 狭道）规划器报 `failed to generate a valid path` | `robot_radius: 0.30` 相当于直径 0.6 m，0.85 m 通道只剩 0.25 m，判不可通行 | 转向空地验证链路，狭道另行处理 |
| RViz `Map` 显示 `No map received` | `map_server` 用 `transient_local`，RViz 默认 `Volatile` | Map 的 Durability Policy 改 `Transient Local` |
| RViz 点目标无路线 | 点的是 `2D Pose Estimate`（设初始位姿） | 改用 `2D Goal Pose` |
| 参数 `robot_radius 0.22` 默认过小、`inflation 0.55` 过大 | Nav2 默认值不针对 Go2 | 改 0.30 / 0.22，并在 `max_vel` 上匹配 CHAMP 上限 |

**结论**：空地导航链路完全打通（AMCL → 规划 → DWB → `/cmd_vel` → CHAMP）。
到点误差 0.269 m 偏大，主因是终点航向修正阶段的转向外甩；狭道需改用 footprint 重测。


## 2026-12-07 · 迷宫狭道导航（0.85 m）

**结果**：起点 (1.8, 6.6) → 目标 (6.6, 1.8)，路径穿过 0.85 m 狭道，`SUCCEEDED`，
终点真值 (6.46, 1.91)，**到点误差 0.18 m**。

**排查过程中被推翻的两个结论**（记录以免重走）：

1. 曾判断「0.85 m 狭道过不去，需要改 footprint」——错。通道按代价 < 99 的连续宽度量
   有 0.35 m（7 格），NavFn 可通过；且实测狭道规划路径 335 点。真正的阻塞是全局代价
   地图上的幽灵障碍（激光打到自己，`obstacle_layer` 把假点永久写进全局图）。
2. 曾判断「CHAMP 里程计坏了，`/odom/raw` 恒为 0 或爆炸到 1e16」——错。根因是上一轮
   launch 的子节点没退干净（`--symlink-install` 下真实 exe 在 `build-classic/`，
   按 `install-classic` 过滤清不掉），多套 `state_estimation` 同时写 `/odom/raw`。
   清干净后单实例正常；导航可用的关键在 EKF 只用 twist 不用 pose。

**遗留**：`state_estimation.cpp:154` 的 `nanoseconds()/1e-9` 疑似单位错误，导致
`/odom/raw` 的 pose 数值失真（twist 正常，故导航未受影响），待修。

## 如何新增一条记录

1. 在「总览」表加一行：日期、里程碑、结果、证据
2. 补一节详细记录：环境 / 指令 / 实测表 / 结论
3. 视频 ≤ 60 s：小片段（< 5 MB gif）放 `docs/media/`；大视频传 GitHub Release 或
   外部平台，把链接写到「证据」列
4. 原始数据放本地 `log/` 即可（不入库），关键数字抄进本文件
