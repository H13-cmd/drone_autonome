import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Launch arguments
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyAMA0',
        description='Serial port connected to Pixhawk 6C TELEM2',
    )
    baudrate_arg = DeclareLaunchArgument(
        'baudrate',
        default_value='115200',
        description='Baud rate matching Pixhawk SERIAL2_BAUD',
    )
    auto_level_cal_arg = DeclareLaunchArgument(
        'auto_level_cal',
        default_value='true',
        description='Run automatic level calibration on startup (only if disarmed and tilt < 5 deg)',
    )

    # Load URDF for TF publishing
    urdf_path = os.path.join(
        get_package_share_directory('drone_description'),
        'urdf',
        'drone.urdf',
    )
    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
    )

    mavlink_bridge_node = Node(
        package='mavlink_bridge',
        executable='mavlink_node',
        name='mavlink_node',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baudrate': ParameterValue(LaunchConfiguration('baudrate'), value_type=int),
            'auto_level_cal': ParameterValue(LaunchConfiguration('auto_level_cal'), value_type=bool),
        }],
    )

    return LaunchDescription([
        port_arg,
        baudrate_arg,
        auto_level_cal_arg,
        robot_state_publisher_node,
        mavlink_bridge_node,
    ])
