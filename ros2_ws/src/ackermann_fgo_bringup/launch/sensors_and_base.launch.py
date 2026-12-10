import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('ackermann_fgo_bringup')
    urdf_xacro = os.path.join(pkg_share, 'urdf', 'ackermann_k2022.urdf.xacro')
    ldlidar_cfg = os.path.join(pkg_share, 'config', 'ldlidar.yaml')
    stm32_cfg = os.path.join(pkg_share, 'config', 'stm32_bridge.yaml')
    imu_cfg = os.path.join(pkg_share, 'config', 'adis16488_imu.yaml')

    lidar_port = LaunchConfiguration('lidar_port')
    stm32_port = LaunchConfiguration('stm32_port')
    stm32_baud = LaunchConfiguration('stm32_baud')
    imu_port = LaunchConfiguration('imu_port')
    imu_baud = LaunchConfiguration('imu_baud')
    use_adis_imu = LaunchConfiguration('use_adis_imu')
    odom_mode = LaunchConfiguration('odom_mode')
    use_deskew = LaunchConfiguration('use_deskew')
    enable_motors = LaunchConfiguration('enable_motors')

    declare_args = [
        DeclareLaunchArgument(
            'lidar_port', default_value='/dev/ttyUSB0',
            description='Serial port for LD06/LD19/STL-27L LiDAR'
        ),
        DeclareLaunchArgument(
            'stm32_port', default_value='/dev/ttyUSB1',
            description='USB-UART or USB-CDC serial port for STM32F407 Discovery'
        ),
        DeclareLaunchArgument(
            'stm32_baud', default_value='921600',
            description='Baudrate for STM32F407 serial link (921600 default)'
        ),
        DeclareLaunchArgument(
            'imu_port', default_value='/dev/ttyUSB2',
            description='USB-RS232 serial port for ADIS16488 IMU'
        ),
        DeclareLaunchArgument(
            'imu_baud', default_value='460800',
            description='Baudrate for ADIS16488 IMU (460800 verified on hardware)'
        ),
        DeclareLaunchArgument(
            'use_adis_imu', default_value='true',
            description='Launch ADIS16488 RS232 IMU driver publishing /imu/data'
        ),
        DeclareLaunchArgument(
            'odom_mode', default_value='stm32',
            description='Odometry source: stm32 (USB-UART K2022) or laser (standalone LiDAR test)'
        ),
        DeclareLaunchArgument(
            'use_deskew', default_value='true',
            description='Enable per-ray motion deskewing on Laptop'
        ),
        DeclareLaunchArgument(
            'enable_motors', default_value='true',
            description='Enable STM32 H-bridge motor driving (false for dry-run telemetry only)'
        ),
    ]

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf_xacro]),
        value_type=str,
    )

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'robot_description': robot_description,
        }],
    )

    ldlidar_driver = Node(
        package='ackermann_fgo_bringup',
        executable='ldlidar_driver_node',
        name='ldlidar_driver_node',
        output='screen',
        parameters=[
            ldlidar_cfg,
            {'port_name': lidar_port},
        ],
    )

    stm32_bridge = Node(
        condition=IfCondition(PythonExpression(["'", odom_mode, "' == 'stm32'"])),
        package='ackermann_fgo_bringup',
        executable='stm32_serial_bridge_node',
        name='stm32_serial_bridge_node',
        output='screen',
        parameters=[
            stm32_cfg,
            {
                'port_name': stm32_port,
                'baudrate': ParameterValue(stm32_baud, value_type=int),
                'enable_motors': ParameterValue(enable_motors, value_type=bool),
            },
        ],
    )

    laser_odom = Node(
        condition=IfCondition(PythonExpression(["'", odom_mode, "' == 'laser'"])),
        package='ackermann_fgo_bringup',
        executable='laser_odom_node',
        name='laser_odom_node',
        output='screen',
        parameters=[{
            'scan_topic': '/scan',
            'odom_topic': '/odom',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            'publish_tf': True,
        }],
    )

    scan_deskew = Node(
        condition=IfCondition(PythonExpression(["'", use_deskew, "'.lower() == 'true'"])),
        package='ackermann_fgo_bringup',
        executable='scan_deskew_node',
        name='scan_deskew_node',
        output='screen',
        parameters=[{
            'input_scan_topic': '/scan',
            'output_scan_topic': '/scan_deskewed',
            'output_cloud_topic': '/scan_deskewed_cloud',
            'odom_topic': '/odom',
            'max_wait_sec': 0.035,
        }],
    )

    adis_imu = Node(
        condition=IfCondition(PythonExpression(["'", use_adis_imu, "'.lower() == 'true'"])),
        package='ackermann_fgo_bringup',
        executable='adis16488_imu_node',
        name='adis16488_imu_node',
        output='screen',
        parameters=[
            imu_cfg,
            {
                'port_name': imu_port,
                'baudrate': ParameterValue(imu_baud, value_type=int),
            },
        ],
    )

    return LaunchDescription(
        declare_args + [
            robot_state_pub,
            ldlidar_driver,
            stm32_bridge,
            laser_odom,
            scan_deskew,
            adis_imu,
        ]
    )
