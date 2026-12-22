"""Launch Nav2 navigation stack configured for the AMR Ackermann chassis."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    pkg_gazebo = get_package_share_directory("amr_gazebo")
    default_params = os.path.join(pkg_gazebo, "config", "nav2_params.yaml")

    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_params,
        description="Path to Nav2 YAML parameters.",
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation clock.",
    )
    autostart_arg = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically start Nav2 lifecycle nodes.",
    )

    nav2_group = GroupAction([
        SetRemap(src="/cmd_vel", dst="/ackermann_steering_controller/reference"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("nav2_bringup"),
                    "launch",
                    "navigation_launch.py",
                )
            ),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "autostart": LaunchConfiguration("autostart"),
                "params_file": LaunchConfiguration("params_file"),
            }.items(),
        ),
    ])

    return LaunchDescription([params_arg, use_sim_time_arg, autostart_arg, nav2_group])
