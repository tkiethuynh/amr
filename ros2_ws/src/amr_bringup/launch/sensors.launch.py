from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    lidar_port_arg = DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0')
    lidar_baud_arg = DeclareLaunchArgument('lidar_baud', default_value='115200')
    lidar_yaw_arg = DeclareLaunchArgument('lidar_yaw', default_value='0.0')
    camera_mode_arg = DeclareLaunchArgument('camera_mode', default_value='pi_cam_v2')
    use_jsp_arg = DeclareLaunchArgument('use_joint_state_publisher', default_value='true')
    enable_yolo_arg = DeclareLaunchArgument('enable_yolo', default_value='true')
    foxglove_port_arg = DeclareLaunchArgument('foxglove_port', default_value='8765')

    amr_desc_share = FindPackageShare('amr_description')
    xacro_path = PathJoinSubstitution([amr_desc_share, 'amr_base.urdf.xacro'])
    controllers_path = PathJoinSubstitution([amr_desc_share, 'config', 'amr_controllers_humble.yaml'])

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_path,
            ' include_gazebo:=false',
            ' camera_mode:=', LaunchConfiguration('camera_mode'),
            ' lidar_yaw:=', LaunchConfiguration('lidar_yaw'),
            ' controllers_file:=', controllers_path,
        ]),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_joint_state_publisher')),
    )

    lidar_node = Node(
        package='amr_bringup',
        executable='lidar_bridge',
        name='lidar_bridge',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('lidar_port'),
            'frame_id': 'laser_frame',
            'num_bins': 360,
            'range_min': 0.15,
            'range_max': 12.0,
        }],
    )

    camera_bridge_node = Node(
        package='amr_bringup',
        executable='camera_bridge',
        name='camera_bridge',
        output='screen',
        parameters=[{
            'host': '127.0.0.1',
            'port': 5800,
            'frame_id': 'camera_optical_frame',
            'width': 640,
            'height': 480,
        }],
    )

    yolo_bridge_node = Node(
        package='amr_bringup',
        executable='yolo_bridge',
        name='yolo_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_yolo')),
        parameters=[{
            'host': '127.0.0.1',
            'mjpeg_port': 5801,
            'json_port': 5802,
            'frame_id': 'camera_optical_frame',
        }],
    )

    foxglove_bridge_node = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        parameters=[{
            'port': ParameterValue(LaunchConfiguration('foxglove_port'), value_type=int),
            'address': '0.0.0.0',
            'send_buffer_limit': 10000000,
            'num_threads': 2,
        }],
    )

    return LaunchDescription([
        lidar_port_arg,
        lidar_baud_arg,
        lidar_yaw_arg,
        camera_mode_arg,
        use_jsp_arg,
        enable_yolo_arg,
        foxglove_port_arg,
        robot_state_publisher_node,
        joint_state_publisher_node,
        lidar_node,
        camera_bridge_node,
        yolo_bridge_node,
        foxglove_bridge_node,
    ])
