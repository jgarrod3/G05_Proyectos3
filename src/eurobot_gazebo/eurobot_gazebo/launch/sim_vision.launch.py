"""PBI 4.3 en simulación: mundo Eurobot + cámara cenital (PBI 4.1) + navegación por visión.

    ros2 launch eurobot_gazebo sim_vision.launch.py
    ros2 launch eurobot_gazebo sim_vision.launch.py world:=false   # mundo ya abierto
    ros2 launch eurobot_gazebo sim_vision.launch.py tour:=false    # solo PBI 4.1

Sin Nav2 ni odometría: el robot se guía solo con lo que publica la cámara cenital en
/overhead_camera/aruco_<ID>.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    eurobot = os.path.join(get_package_share_directory('eurobot_gazebo'), 'launch')
    aruco = LaunchConfiguration('aruco')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='true',
                              description='Lanzar Gazebo con el mundo Eurobot'),
        DeclareLaunchArgument('tour', default_value='true',
                              description='Lanzar el nodo vision_tour'),
        DeclareLaunchArgument('aruco', default_value='51',
                              description='ArUco del robot (51-59)'),
        DeclareLaunchArgument('show_image', default_value='true',
                              description='Ventana con lo que ve la cámara cenital'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(eurobot, 'eurobot_world.launch.py')),
            launch_arguments={'aruco': aruco}.items(),
            condition=IfCondition(LaunchConfiguration('world'))),

        Node(package='g05_prii3_vision', executable='overhead_camera', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'source': 'topic',
                 'robot_marker_height': 0.15,   # ArUco encima del TurtleBot3 simulado
                 'show_image': LaunchConfiguration('show_image'),
             }]),

        Node(package='eurobot_gazebo', executable='vision_tour', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'robot_id': aruco,
                 'robot_yaw_offset': 3.14159265,
                 'marker_offset': -0.05,
             }],
             condition=IfCondition(LaunchConfiguration('tour'))),
    ])
