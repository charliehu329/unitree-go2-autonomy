"""Go2 导航启动入口：加载地图与专用参数，并按场景设置 AMCL 初始位姿。

场景由 config/scenes.yaml 统一描述，和 mapping.launch.py 用同一个 `scene` 参数，
避免「仿真起点」和「AMCL 初值」各写一遍对不上。

省掉的两次手工操作：
  * 运行时 ros2 param set 七项 —— 已写入 config/nav2_go2.yaml
  * 手动发布 /initialpose —— 由 set_initial_pose.py 按场景起点自动完成

用法：
    ros2 launch go2_navigation nav2.launch.py                  # 默认 arena
    ros2 launch go2_navigation nav2.launch.py scene:=maze
    ros2 launch go2_navigation nav2.launch.py scene:=maze world_init_x:=2.0   # 覆盖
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
from launch_ros.actions import Node


def _arg(context, name):
    return LaunchConfiguration(name).perform(context).strip()


def _resolve(context):
    this_share = get_package_share_directory("go2_navigation")
    with open(os.path.join(this_share, "config", "scenes.yaml")) as f:
        scenes = yaml.safe_load(f)

    scene = _arg(context, "scene")
    map_file = _arg(context, "map")
    init_x = _arg(context, "world_init_x")
    init_y = _arg(context, "world_init_y")
    init_heading = _arg(context, "world_init_heading")

    if scene:
        if scene not in scenes:
            raise RuntimeError(f"未知场景 '{scene}'，可选：{', '.join(scenes)}")
        cfg = scenes[scene]
        map_file = map_file or os.path.join(this_share, cfg["map"])
        start = cfg.get("start", {})
        init_x = init_x or str(start.get("x", 0.0))
        init_y = init_y or str(start.get("y", 0.0))
        init_heading = init_heading or str(start.get("heading", 0.0))
    else:
        map_file = map_file or os.path.join(this_share, "maps/arena_gen.yaml")
        init_x = init_x or "0.0"
        init_y = init_y or "0.0"
        init_heading = init_heading or "0.0"

    params_file = _arg(context, "params_file") or os.path.join(
        this_share, "config/nav2_go2.yaml")
    timeout = _arg(context, "initial_pose_timeout") or "60.0"

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("nav2_bringup"), "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "map": map_file,
            "params_file": params_file,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": LaunchConfiguration("autostart"),
            "slam": "False",
            "use_composition": "True",
        }.items(),
    )

    set_initial_pose = Node(
        package="go2_navigation",
        executable="set_initial_pose.py",
        name="go2_initial_pose",
        output="screen",
        parameters=[{
            "x": float(init_x),
            "y": float(init_y),
            "yaw": float(init_heading),
            "amcl_node": "amcl",
            "timeout": float(timeout),
        }],
    )

    banner = LogInfo(msg=(
        f"[scene] {scene or '(默认 arena)'} | map={os.path.basename(map_file)} | "
        f"AMCL 初始位姿=({init_x}, {init_y}, yaw={init_heading})"
    ))

    return [banner, bringup, set_initial_pose]


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            "scene", default_value="",
            description="场景名（见 config/scenes.yaml），留空则用 arena 默认值"),
        DeclareLaunchArgument(
            "map", default_value="", description="2D 地图 yaml，优先于 scene"),
        DeclareLaunchArgument(
            "params_file", default_value="", description="Nav2 参数文件"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument(
            "world_init_x", default_value="", description="覆盖 AMCL 初始 x"),
        DeclareLaunchArgument(
            "world_init_y", default_value="", description="覆盖 AMCL 初始 y"),
        DeclareLaunchArgument(
            "world_init_heading", default_value="", description="覆盖初始朝向（弧度）"),
        DeclareLaunchArgument(
            "initial_pose_timeout", default_value="", description="等待 AMCL 激活的最长秒数"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=_resolve)])
