"""Gazebo Classic + Go2 + 2D LiDAR + CHAMP 的仿真启动入口。

场景由 config/scenes.yaml 统一描述：一个 scene 名字同时决定 world 与出生位姿。
这样它和 nav2.launch.py 的 scene 参数天然对齐，不会出现「世界对了、起点错了」。

与上游 go2_config/gazebo.launch.py 的区别：
  * 用本包的 `xacro/mapping_robot.xacro`（360 线 / 8 m 激光，上游默认模型无雷达）
  * 默认加载本包的 `worlds/arena.world`

用法：
    ros2 launch go2_navigation mapping.launch.py                 # 默认 arena
    ros2 launch go2_navigation mapping.launch.py scene:=maze
    ros2 launch go2_navigation mapping.launch.py scene:=maze world_init_x:=2.0   # 覆盖
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _arg(context, name):
    return LaunchConfiguration(name).perform(context).strip()


def _resolve(context):
    this_share = get_package_share_directory("go2_navigation")
    with open(os.path.join(this_share, "config", "scenes.yaml")) as f:
        scenes = yaml.safe_load(f)

    scene = _arg(context, "scene")
    world = _arg(context, "world")
    init_x = _arg(context, "world_init_x")
    init_y = _arg(context, "world_init_y")
    init_z = _arg(context, "world_init_z")
    init_heading = _arg(context, "world_init_heading")

    if scene:
        if scene not in scenes:
            raise RuntimeError(f"未知场景 '{scene}'，可选：{', '.join(scenes)}")
        cfg = scenes[scene]
        world = world or os.path.join(this_share, cfg["world"])
        start = cfg.get("start", {})
        init_x = init_x or str(start.get("x", 0.0))
        init_y = init_y or str(start.get("y", 0.0))
        init_heading = init_heading or str(start.get("heading", 0.0))
    else:
        world = world or os.path.join(this_share, "worlds/arena.world")
        init_x = init_x or "0.0"
        init_y = init_y or "0.0"
        init_heading = init_heading or "0.0"

    init_z = init_z or "0.275"

    go2_config_share = get_package_share_directory("go2_config")
    joints_config = os.path.join(go2_config_share, "config/joints/joints.yaml")
    links_config = os.path.join(go2_config_share, "config/links/links.yaml")
    gait_config = os.path.join(go2_config_share, "config/gait/gait.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_name = LaunchConfiguration("robot_name")
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    description_path = _arg(context, "description_path") or os.path.join(
        this_share, "xacro/mapping_robot.xacro")

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("champ_bringup"),
                "launch",
                "bringup.launch.py",
            )
        ),
        launch_arguments={
            "description_path": description_path,
            "joints_map_path": joints_config,
            "links_map_path": links_config,
            "gait_config_path": gait_config,
            "use_sim_time": use_sim_time,
            "robot_name": robot_name,
            "gazebo": "true",
            "lite": "false",
            "rviz": rviz,
            "joint_controller_topic": "joint_group_effort_controller/joint_trajectory",
            "hardware_connected": "false",
            "publish_foot_contacts": "false",
            "close_loop_odom": "true",
        }.items(),
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("champ_gazebo"),
                "launch",
                "gazebo.launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "robot_name": robot_name,
            "world": world,
            "lite": "false",
            "world_init_x": init_x,
            "world_init_y": init_y,
            "world_init_z": init_z,
            "world_init_heading": init_heading,
            "gui": gui,
            "close_loop_odom": "true",
        }.items(),
    )

    banner = LogInfo(msg=(
        f"[scene] {scene or '(默认 arena)'} | world={os.path.basename(world)} | "
        f"出生位姿=({init_x}, {init_y}, yaw={init_heading})"
    ))

    return [banner, bringup, gazebo]


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            "scene", default_value="",
            description="场景名（见 config/scenes.yaml），留空则用 arena 默认值"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("robot_name", default_value="go2"),
        DeclareLaunchArgument(
            "description_path", default_value="",
            description="模型 xacro，留空用本包的 mapping_robot.xacro（带 2D 雷达）"),
        DeclareLaunchArgument(
            "world", default_value="", description="直接指定 world，优先于 scene"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("world_init_x", default_value="", description="覆盖出生 x"),
        DeclareLaunchArgument("world_init_y", default_value="", description="覆盖出生 y"),
        DeclareLaunchArgument("world_init_z", default_value="", description="覆盖出生高度"),
        DeclareLaunchArgument(
            "world_init_heading", default_value="", description="覆盖出生朝向（弧度）"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_resolve)])
