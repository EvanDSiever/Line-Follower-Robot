"""Full end-to-end simulation launch for the vision-based line follower robot."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Launch Gazebo circuit, robot, OpenCV detector, PID controller, telemetry, and RViz2."""
    pkg_share = get_package_share_directory('line_follower_sim')
    params_file = os.path.join(pkg_share, 'config', 'line_follower_params.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'line_follower.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    enable_telemetry = LaunchConfiguration('enable_telemetry')
    spawn_x = LaunchConfiguration('x')
    spawn_y = LaunchConfiguration('y')
    spawn_z = LaunchConfiguration('z')
    spawn_yaw = LaunchConfiguration('yaw')

    circuit_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'circuit_world.launch.py')
        ),
        launch_arguments={
            'gui': gui,
            'x': spawn_x,
            'y': spawn_y,
            'z': spawn_z,
            'yaw': spawn_yaw,
        }.items(),
    )

    line_detector = Node(
        package='line_follower_sim',
        executable='line_detector',
        name='line_detector_node',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    pid_controller = Node(
        package='line_follower_sim',
        executable='pid_controller',
        name='pid_controller_node',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    telemetry_logger = Node(
        package='line_follower_sim',
        executable='telemetry_logger',
        name='telemetry_logger_node',
        output='screen',
        condition=IfCondition(enable_telemetry),
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(rviz),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('enable_telemetry', default_value='true'),
        DeclareLaunchArgument('x', default_value='-1.30'),
        DeclareLaunchArgument('y', default_value='-3.20'),
        DeclareLaunchArgument('z', default_value='0.02'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        circuit_world,
        line_detector,
        pid_controller,
        telemetry_logger,
        rviz_node,
    ])
