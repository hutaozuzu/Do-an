import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav_share = get_package_share_directory('ackermann_fgo_nav')

    return LaunchDescription([
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument(
            'slam_backend', default_value='fgo',
            description='SLAM backend: fgo (GTSAM iSAM2) or slam_toolbox'
        ),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_share, 'launch', 'robot_slam.launch.py')
            ),
            launch_arguments={
                'lidar_port': LaunchConfiguration('lidar_port'),
                'odom_mode': 'laser',
                'use_adis_imu': 'false',
                'slam_backend': LaunchConfiguration('slam_backend'),
                'enable_slip_factor': 'false',
                'enable_motors': 'false',
                'use_rviz': LaunchConfiguration('use_rviz'),
            }.items(),
        ),
    ])
