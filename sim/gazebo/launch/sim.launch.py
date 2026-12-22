"""Launch Gazebo Harmonic simulation, ros2_control, bridges, laser filter, and EKF."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_gz(context, *args, **kwargs):
    pkg_gazebo = get_package_share_directory("amr_gazebo")
    world_name = LaunchConfiguration("world").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower() in ("true", "1", "yes")
    world_path = os.path.join(pkg_gazebo, "worlds", f"{world_name}.sdf")

    gz_args = f"-r -v 3 {world_path}"
    if headless:
        gz_args = f"-s --headless-rendering {gz_args}"

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )
    return [gz_sim]


def generate_launch_description():
    pkg_desc = get_package_share_directory("amr_description")
    pkg_gazebo = get_package_share_directory("amr_gazebo")

    share_parent = os.path.dirname(pkg_desc)
    existing_gz_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    gz_resource_path = f"{share_parent}:{existing_gz_path}" if existing_gz_path else share_parent

    world_arg = DeclareLaunchArgument(
        "world", default_value="indoor_room", description="World name: indoor_room or empty."
    )
    headless_arg = DeclareLaunchArgument(
        "headless", default_value="false", description="Run Gazebo server headless (no GUI)."
    )
    camera_mode_arg = DeclareLaunchArgument(
        "camera_mode", default_value="pi_cam_v2", description="Camera mode: pi_cam_v2 or realsense_d435i."
    )
    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true", description="Launch RViz2."
    )

    xacro_file = os.path.join(pkg_desc, "amr_base.urdf.xacro")
    controllers_file = os.path.join(pkg_desc, "config", "amr_controllers.yaml")
    bridge_file = os.path.join(pkg_gazebo, "config", "bridge.yaml")
    laser_filter_file = os.path.join(pkg_gazebo, "config", "laser_filter.yaml")
    ekf_file = os.path.join(pkg_gazebo, "config", "ekf.yaml")
    rviz_file = os.path.join(pkg_gazebo, "rviz", "amr_sim.rviz")

    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"), " ", xacro_file,
            " include_gazebo:=true",
            " camera_mode:=", LaunchConfiguration("camera_mode"),
            " controllers_file:=", controllers_file,
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "amr", "-x", "0.0", "-y", "0.0", "-z", "0.05"],
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[{"config_file": bridge_file, "use_sim_time": True}],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    ackermann_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["ackermann_steering_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    spawn_ackermann_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[ackermann_controller_spawner],
        )
    )

    laser_filter = Node(
        package="laser_filters",
        executable="scan_to_scan_filter_chain",
        output="screen",
        parameters=[laser_filter_file, {"use_sim_time": True}],
        remappings=[("scan", "/scan"), ("scan_filtered", "/scan_filtered")],
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_file],
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_file],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription([
        SetEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=gz_resource_path),
        world_arg,
        headless_arg,
        camera_mode_arg,
        rviz_arg,
        OpaqueFunction(function=_launch_gz),
        robot_state_publisher,
        spawn_entity,
        gz_bridge,
        joint_state_broadcaster_spawner,
        spawn_ackermann_after_jsb,
        laser_filter,
        ekf_node,
        rviz2,
    ])
