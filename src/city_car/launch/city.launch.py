import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration as Arg, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


def generate_launch_description():
    share = get_package_share_directory('city_car')
    webots = WebotsLauncher(world=PathJoinSubstitution([share, 'worlds', Arg('world')]))

    def plugin(name):
        return WebotsController(robot_name=name, respawn=True, parameters=[
            {'robot_description': os.path.join(share, 'resource', name + '.urdf')}])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='city.wbt', description='city or town, also with _fog or _night, .wbt'),
        DeclareLaunchArgument('goals', default_value='', description='junctions to visit, in order; empty: a full lap'),
        DeclareLaunchArgument('mode', default_value='classic', description='classic or rl'),
        DeclareLaunchArgument('yolo', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('drive', default_value='true', description='false: only the city and sensors'),
        SetEnvironmentVariable('CITY_MAP', Arg('world')),     # maps.py reads it
        # Before webots: its launcher replaces the 'world' argument with a temporary file path
        Node(package='city_car', executable='evaluator', output='screen', condition=IfCondition(Arg('drive')),
             parameters=[{'label': [Arg('mode'), ' ', Arg('world')]}]),
        webots, plugin('car'), plugin('traffic'),
        Node(package='city_car', executable='perception', output='screen',
             parameters=[{'yolo': ParameterValue(Arg('yolo'), value_type=bool)}]),
        Node(package='city_car', executable='driver', output='screen', condition=IfCondition(Arg('drive')),
             parameters=[{'goals': ParameterValue(Arg('goals'), value_type=str), 'mode': Arg('mode')}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '2.05', '--z', '0.25', '--frame-id', 'base_link', '--child-frame-id', 'lidar']),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(Arg('rviz')),
             arguments=['-d', os.path.join(share, 'rviz', 'city.rviz')]),
        RegisterEventHandler(OnProcessExit(target_action=webots, on_exit=[EmitEvent(event=Shutdown())])),
    ])
