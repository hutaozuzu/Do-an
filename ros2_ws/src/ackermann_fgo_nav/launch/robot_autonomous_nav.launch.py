import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    nav_share = get_package_share_directory('ackermann_fgo_nav')
    nav2_params = os.path.join(nav_share, 'config', 'nav2_ackermann_params.yaml')
    bt_to_pose_xml = os.path.join(nav_share, 'config', 'ackermann_navigate_to_pose.xml')
    bt_through_poses_xml = os.path.join(nav_share, 'config', 'ackermann_navigate_through_poses.xml')

    lidar_port = LaunchConfiguration('lidar_port')
    stm32_port = LaunchConfiguration('stm32_port')
    stm32_baud = LaunchConfiguration('stm32_baud')
    imu_port = LaunchConfiguration('imu_port')
    imu_baud = LaunchConfiguration('imu_baud')
    use_adis_imu = LaunchConfiguration('use_adis_imu')
    odom_mode = LaunchConfiguration('odom_mode')
    slam_backend = LaunchConfiguration('slam_backend')
    enable_motors = LaunchConfiguration('enable_motors')
    enable_exploration = LaunchConfiguration('enable_exploration')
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
            description='Odometry source: stm32 or laser (run without STM32)'
        ),
        DeclareLaunchArgument('slam_backend', default_value='fgo'),
        DeclareLaunchArgument('enable_motors', default_value='true'),
        DeclareLaunchArgument('enable_exploration', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
    ]

    robot_slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'robot_slam.launch.py')
        ),
        launch_arguments={
            'lidar_port': lidar_port,
            'stm32_port': stm32_port,
            'stm32_baud': stm32_baud,
            'imu_port': imu_port,
            'imu_baud': imu_baud,
            'use_adis_imu': use_adis_imu,
            'odom_mode': odom_mode,
            'slam_backend': slam_backend,
            'enable_motors': enable_motors,
            'use_rviz': use_rviz,
        }.items(),
    )

    nav2_lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'bt_navigator',
    ]

    nav2_stack = TimerAction(
        period=3.0,
        actions=[
            GroupAction(
                actions=[
                    SetParameter('use_sim_time', False),
                    Node(
                        package='nav2_controller',
                        executable='controller_server',
                        output='screen',
                        parameters=[nav2_params],
                        remappings=[('cmd_vel', 'cmd_vel_nav')],
                    ),
                    Node(
                        package='nav2_smoother',
                        executable='smoother_server',
                        name='smoother_server',
                        output='screen',
                        parameters=[nav2_params],
                    ),
                    Node(
                        package='nav2_planner',
                        executable='planner_server',
                        name='planner_server',
                        output='screen',
                        parameters=[nav2_params],
                    ),
                    Node(
                        package='nav2_behaviors',
                        executable='behavior_server',
                        name='behavior_server',
                        output='screen',
                        parameters=[nav2_params],
                        remappings=[('cmd_vel', 'cmd_vel_nav')],
                    ),
                    Node(
                        package='nav2_velocity_smoother',
                        executable='velocity_smoother',
                        name='velocity_smoother',
                        output='screen',
                        parameters=[nav2_params],
                        remappings=[('cmd_vel', 'cmd_vel_nav')],
                    ),
                    Node(
                        package='nav2_collision_monitor',
                        executable='collision_monitor',
                        name='collision_monitor',
                        output='screen',
                        parameters=[nav2_params],
                    ),
                    Node(
                        package='nav2_bt_navigator',
                        executable='bt_navigator',
                        name='bt_navigator',
                        output='screen',
                        parameters=[
                            nav2_params,
                            {
                                'default_nav_to_pose_bt_xml': bt_to_pose_xml,
                                'default_nav_through_poses_bt_xml': bt_through_poses_xml,
                            },
                        ],
                    ),
                    Node(
                        package='nav2_lifecycle_manager',
                        executable='lifecycle_manager',
                        name='lifecycle_manager_navigation',
                        output='screen',
                        parameters=[{
                            'use_sim_time': False,
                            'autostart': True,
                            'bond_timeout': 0.0,
                            'node_names': nav2_lifecycle_nodes,
                        }],
                    ),
                ]
            )
        ],
    )

    explore_node = TimerAction(
        period=6.0,
        actions=[
            Node(
                condition=IfCondition(PythonExpression(["'", enable_exploration, "'.lower() == 'true'"])),
                package='ackermann_fgo_nav',
                executable='wavefront_frontier_node',
                name='wavefront_frontier_node',
                output='screen',
                parameters=[{'use_sim_time': False}],
            )
        ],
    )

    return LaunchDescription(
        declare_args + [
            robot_slam,
            nav2_stack,
            explore_node,
        ]
    )
