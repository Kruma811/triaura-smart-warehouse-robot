"""Full simulation: Gazebo room, robot, sensors, control node and RViz."""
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
    here = get_package_share_directory('triaura_bringup')
    gazebo = get_package_share_directory('triaura_gazebo')
    control = get_package_share_directory('triaura_control')
    navigation = get_package_share_directory('triaura_navigation')
    flags = ['true', 'false']
    doorway = PythonExpression(["'", LaunchConfiguration('mode'), "' == 'doorway'"])
    # The doorway node sends requests through the control node, which still limits them
    control_mode = PythonExpression([
        "'auto' if '", LaunchConfiguration('mode'), "' == 'auto' else 'manual'"])
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='auto', choices=['auto', 'manual', 'doorway'],
                              description='auto: avoid obstacles; manual: keyboard driving; '
                                          'doorway: find a doorway and drive through it'),
        DeclareLaunchArgument('start_enabled', default_value='false', choices=flags,
                              description='Drive at once instead of waiting for /triaura/enable'),
        DeclareLaunchArgument('gui', default_value='true', choices=flags),
        DeclareLaunchArgument('rviz', default_value='true', choices=flags),
        DeclareLaunchArgument('camera', default_value='true', choices=flags),
        DeclareLaunchArgument('software_rendering', default_value='true', choices=flags),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo, 'launch', 'gazebo.launch.py')),
            launch_arguments={name: LaunchConfiguration(name)
                              for name in ('gui', 'camera', 'software_rendering')}.items()),
        Node(package='triaura_control', executable='control_node', name='triaura_control',
             output='screen',
             parameters=[os.path.join(control, 'config', 'control.yaml'), {
                 'use_sim_time': True,
                 'mode': control_mode,
                 'start_enabled': ParameterValue(LaunchConfiguration('start_enabled'),
                                                 value_type=bool)}]),
        Node(package='triaura_navigation', executable='doorway_node', name='triaura_doorway',
             output='screen', condition=IfCondition(doorway),
             parameters=[os.path.join(navigation, 'config', 'doorway.yaml'),
                         {'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(here, 'rviz', 'simulation.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])