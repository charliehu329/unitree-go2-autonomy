"""Gazebo Classic + Go2 + 2D LiDAR + CHAMP 的建图启动入口。

与上游 go2_config/gazebo.launch.py 的区别：
  * 使用本包的 `xacro/mapping_robot.xacro`（360 线 / 20 m 激光，上游默认模型无雷达）
  * 默认加载本包的 `worlds/arena.world`
上游那份把 description_path 写死成 robot.xacro，命令行传参会失效，所以这里自建入口。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    go2_config_share = get_package_share_directory("go2_config")
    go2_description_share = get_package_share_directory("go2_description")
    this_share = get_package_share_directory("go2_navigation")

    joints_config = os.path.join(go2_config_share, "config/joints/joints.yaml")
    links_config = os.path.join(go2_config_share, "config/links/links.yaml")
    gait_config = os.path.join(go2_config_share, "config/gait/gait.yaml")
    default_model = os.path.join(this_share, "xacro/mapping_robot.xacro")
    default_world = os.path.join(this_share, "worlds/arena.world")

    args = [
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("robot_name", default_value="go2"),
        DeclareLaunchArgument("description_path", default_value=default_model),
        DeclareLaunchArgument("world", default_value=default_world),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("world_init_x", default_value="0.0"),
        DeclareLaunchArgument("world_init_y", default_value="0.0"),
        DeclareLaunchArgument("world_init_z", default_value="0.275"),
        DeclareLaunchArgument("world_init_heading", default_value="0.0"),
    ]

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("champ_bringup"),
                "launch",
                "bringup.launch.py",
            )
        ),
        launch_arguments={
            "description_path": LaunchConfiguration("description_path"),
            "joints_map_path": joints_config,
            "links_map_path": links_config,
            "gait_config_path": gait_config,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "robot_name": LaunchConfiguration("robot_name"),
            "gazebo": "true",
            "lite": "false",
            "rviz": LaunchConfiguration("rviz"),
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
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "robot_name": LaunchConfiguration("robot_name"),
            "world": LaunchConfiguration("world"),
            "lite": "false",
            "world_init_x": LaunchConfiguration("world_init_x"),
            "world_init_y": LaunchConfiguration("world_init_y"),
            "world_init_z": LaunchConfiguration("world_init_z"),
            "world_init_heading": LaunchConfiguration("world_init_heading"),
            "gui": LaunchConfiguration("gui"),
            "close_loop_odom": "true",
        }.items(),
    )

    return LaunchDescription(args + [bringup, gazebo])
