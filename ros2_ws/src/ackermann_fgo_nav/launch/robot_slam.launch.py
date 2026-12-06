import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = get_package_share_directory('ackermann_fgo_bringup')
    slam_share = get_package_share_directory('ackermann_fgo_slam')
    nav_share = get_package_share_directory('ackermann_fgo_nav')

    fgo_params = os.path.join(slam_share, 'config', 'fgo_slam_params.yaml')
    slam_toolbox_params = os.path.join(nav_share, 'config', 'slam_toolbox_params.yaml')
    rviz_config = os.path.join(nav_share, 'config', 'ackermann_slam.rviz')

    lidar_port = LaunchConfiguration('lidar_port')
    stm32_port = LaunchConfiguration('stm32_port')
    stm32_baud = LaunchConfiguration('stm32_baud')
    imu_port = LaunchConfiguration('imu_port')
    imu_baud = LaunchConfiguration('imu_baud')
    use_adis_imu = LaunchConfiguration('use_adis_imu')
    odom_mode = LaunchConfiguration('odom_mode')
    slam_backend = LaunchConfiguration('slam_backend')
    enable_slip_factor = LaunchConfiguration('enable_slip_factor')
    enable_motors = LaunchConfiguration('enable_motors')
    use_rviz = LaunchConfiguration('use_rviz')

    declare_args = [
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('stm32_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('stm32_baud', default_value='921600'),
        DeclareLaunchArgument('imu_port', default_value='/dev/ttyUSB2'),
        DeclareLaunchArgument('imu_baud', default_value='460800'),
        DeclareLaunchArgument('use_adis_imu', default_value='true'),
        DeclareLaunchArgument(
            'odom_mode', default_value='stm32',
            description='Odometry source: stm32 (STR_PCB USB-UART) or laser (no STM32 / LiDAR only)'
        ),
        DeclareLaunchArgument('slam_backend', default_value='fgo'),
        DeclareLaunchArgument('enable_slip_factor', default_value='true'),
        DeclareLaunchArgument('enable_motors', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
    ]

    sensors_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'sensors_and_base.launch.py')
        ),
        launch_arguments={
            'lidar_port': lidar_port,
            'stm32_port': stm32_port,
            'stm32_baud': stm32_baud,
            'imu_port': imu_port,
            'imu_baud': imu_baud,
            'use_adis_imu': use_adis_imu,
            'odom_mode': odom_mode,
            'use_deskew': 'true',
            'enable_motors': enable_motors,
        }.items(),
    )

    fgo_slam_node = Node(
        condition=IfCondition(PythonExpression(["'", slam_backend, "' == 'fgo'"])),
        package='ackermann_fgo_slam',
        executable='fgo_slam_node',
        name='fgo_slam_node',
        output='screen',
        parameters=[
            fgo_params,
            {'enable_slip_factor': ParameterValue(enable_slip_factor, value_type=bool)},
        ],
    )

    slam_toolbox_node = Node(
        condition=IfCondition(PythonExpression(["'", slam_backend, "' == 'slam_toolbox'"])),
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_toolbox_params, {'use_sim_time': False, 'autostart': True}],
    )

    slam_lifecycle = Node(
        condition=IfCondition(PythonExpression(["'", slam_backend, "' == 'slam_toolbox'"])),
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'bond_timeout': 0.0,
            'node_names': ['slam_toolbox'],
        }],
    )

    rviz_node = Node(
        condition=IfCondition(PythonExpression(["'", use_rviz, "'.lower() == 'true'"])),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': False}],
    )

    return LaunchDescription(
        declare_args + [
            sensors_base,
            fgo_slam_node,
            slam_toolbox_node,
            slam_lifecycle,
            rviz_node,
        ]
    )
