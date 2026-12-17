from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    port = LaunchConfiguration('port')
    baudrate = LaunchConfiguration('baudrate')
    auto_level_cal = LaunchConfiguration('auto_level_cal')
    auto_takeoff = LaunchConfiguration('auto_takeoff')

    banc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('drone_bringup'),
                'launch',
                'banc.launch.py',
            ])
        ),
        launch_arguments={
            'port': port,
            'baudrate': baudrate,
            'auto_level_cal': auto_level_cal,
        }.items(),
    )

    guidance_node = Node(
        package='mission_guidance',
        executable='guidance_node',
        name='guidance_node',
        output='screen',
        parameters=[
            {'auto_takeoff': ParameterValue(auto_takeoff, value_type=bool)},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyAMA0'),
        DeclareLaunchArgument('baudrate', default_value='115200'),
        DeclareLaunchArgument('auto_level_cal', default_value='false'),
        DeclareLaunchArgument('auto_takeoff', default_value='false'),
        banc_launch,
        guidance_node,
    ])
