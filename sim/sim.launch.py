"""Run Gazebo physics and its ROS bridge in the simulation container."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).parent
    gui = os.environ.get('SIM_GUI') == '1'
    flags = '-r -v 3' if gui else '-r -s --headless-rendering -v 3'
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory('ros_gz_sim')) / 'launch/gz_sim.launch.py'
        )),
        launch_arguments={
            'gz_args': f'{flags} {root / "world.sdf"}',
            'on_exit_shutdown': 'true',
        }.items(),
    )
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='simulation_bridge', output='screen',
        parameters=[{'config_file': str(root / 'bridge.yaml')}],
    )
    return LaunchDescription([
        gazebo, bridge,
        RegisterEventHandler(OnProcessExit(
            target_action=bridge,
            on_exit=[EmitEvent(event=Shutdown(reason='ROS/Gazebo bridge exited'))],
        )),
    ])
