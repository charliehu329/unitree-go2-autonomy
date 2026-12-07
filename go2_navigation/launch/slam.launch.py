"""SLAM 建图入口：使用本包的 slam.yaml（激光量程按 20 m 配置）。

上游 go2_config/slam.launch.py 用的是 go2_config/config/autonomy/slam.yaml，
其中 max_laser_range 只有 5 m；arena 的墙在 6 m 外，会导致墙体不入图。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    this_share = get_package_share_directory("go2_navigation")
    default_params = os.path.join(this_share, "config", "slam.yaml")

    slam_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("champ_navigation"),
                "launch",
                "slam.launch.py",
            )
        ),
        launch_arguments={
            "slam_params_file": LaunchConfiguration("slam_params_file"),
            "sim": LaunchConfiguration("sim"),
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("slam_params_file", default_value=default_params),
        DeclareLaunchArgument("sim", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        slam_include,
    ])
