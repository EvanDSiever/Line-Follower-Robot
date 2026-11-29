"""Launch Gazebo Classic 11 with the 5-Zone Diagnostic Circuit and spawned robot."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Launch diagnostic_circuit.world and spawn line_follower_bot at Zone 1 start."""
    pkg_share = get_package_share_directory('line_follower_sim')
    models_dir = os.path.join(pkg_share, 'models')
    default_world = os.path.join(pkg_share, 'worlds', 'diagnostic_circuit.world')

    gui = LaunchConfiguration('gui')
    spawn_x = LaunchConfiguration('x')
    spawn_y = LaunchConfiguration('y')
    spawn_z = LaunchConfiguration('z')
    spawn_yaw = LaunchConfiguration('yaw')

    set_gazebo_model_path = AppendEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=models_dir,
    )

    spawn_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'robot_spawn.launch.py')
        ),
        launch_arguments={
            'world': default_world,
            'gui': gui,
            'x': spawn_x,
            'y': spawn_y,
            'z': spawn_z,
            'yaw': spawn_yaw,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('x', default_value='-1.30'),
        DeclareLaunchArgument('y', default_value='-3.20'),
        DeclareLaunchArgument('z', default_value='0.02'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        set_gazebo_model_path,
        spawn_launch,
    ])
