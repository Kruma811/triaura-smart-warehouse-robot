"""Start Gazebo with the TRIAURA room, the robot and the ROS bridge."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    here = get_package_share_directory('triaura_gazebo')
    description = get_package_share_directory('triaura_description')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    model = os.path.join(here, 'urdf', 'triaura_sim.urdf.xacro')
    world = os.path.join(here, 'worlds', 'triaura_room.sdf')

    robot_description = ParameterValue(
        Command(['xacro ', model, ' use_camera:=', LaunchConfiguration('camera')]),
        value_type=str)

    # -r starts the clock at once; -s runs the server without a window
    gz_args = [
        PythonExpression(["'-r ' if '", LaunchConfiguration('gui'),
                          "' == 'true' else '-r -s '"]),
        world,
    ]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false'],
                              description='Show the Gazebo window'),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false'],
                              description='Simulate the camera; false is lighter for a VM'),
        # With VirtualBox 3D graphics every LiDAR range comes back as the minimum (0.15 m)
        DeclareLaunchArgument('software_rendering', default_value='true',
                              choices=['true', 'false'],
                              description='CPU graphics; needed in VirtualBox, or the LiDAR fails'),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1',
                               condition=IfCondition(LaunchConfiguration('software_rendering'))),
        # Lets Gazebo resolve package://triaura_description/meshes/...
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(description)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
             output='screen'),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'triaura_room', '-name', 'triaura',
                        '-topic', 'robot_description', '-z', '0.01']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(here, 'config', 'bridge.yaml'),
                          'use_sim_time': True}]),
    ])
