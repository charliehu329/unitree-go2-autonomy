"""Go2 导航启动入口：加载生成地图与专用参数，并自动设置 AMCL 初始位姿。

用法：
    ros2 launch go2_navigation nav2.launch.py
    ros2 launch go2_navigation nav2.launch.py world_init_x:=1.8 world_init_y:=6.6

省掉了两件手工操作：
  * 运行时 ros2 param set 七项 —— 已写入 config/nav2_go2.yaml
  * 手动发布 /initialpose —— 由 set_initial_pose.py 按 spawn 参数自动完成
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    this_share = get_package_share_directory("go2_navigation")
    nav2_share = get_package_share_directory("nav2_bringup")

    default_map = os.path.join(this_share, "maps", "arena_gen.yaml")
    default_params = os.path.join(this_share, "config", "nav2_go2.yaml")

    args = [
        DeclareLaunchArgument(
            "map", default_value=default_map,
            description="2D 地图 yaml；默认由 arena.world 几何生成"),
        DeclareLaunchArgument(
            "params_file", default_value=default_params,
            description="Nav2 参数文件（已按 Go2 调优）"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument(
            "world_init_x", default_value="0.0",
            description="机器人出生 x，必须与 mapping.launch.py 一致"),
        DeclareLaunchArgument(
            "world_init_y", default_value="0.0",
            description="机器人出生 y，必须与 mapping.launch.py 一致"),
        DeclareLaunchArgument(
            "world_init_heading", default_value="0.0",
            description="机器人出生朝向（弧度），必须与 mapping.launch.py 一致"),
        DeclareLaunchArgument(
            "initial_pose_timeout", default_value="60.0",
            description="等待 AMCL 激活的最长秒数，超时仍会发布一次"),
    ]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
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
            "x": ParameterValue(LaunchConfiguration("world_init_x"), value_type=float),
            "y": ParameterValue(LaunchConfiguration("world_init_y"), value_type=float),
            "yaw": ParameterValue(LaunchConfiguration("world_init_heading"), value_type=float),
            "amcl_node": "amcl",
            "timeout": ParameterValue(LaunchConfiguration("initial_pose_timeout"), value_type=float),
        }],
    )

    return LaunchDescription(args + [bringup, set_initial_pose])
