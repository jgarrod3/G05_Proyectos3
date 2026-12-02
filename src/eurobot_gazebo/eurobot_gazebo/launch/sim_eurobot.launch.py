"""Sprint 4 en simulación: tablero Eurobot en Gazebo + la demo elegida.

    ros2 launch eurobot_gazebo sim_eurobot.launch.py demo:=odometria   # PBI 4.2
    ros2 launch eurobot_gazebo sim_eurobot.launch.py demo:=vision      # PBI 4.1 + 4.3

  odometria  Nav2 (sin AMCL) + RViz + aruco_tour: recorre los ArUco enviando objetivos a Nav2.
             La TF map -> odom es fija (identidad): la odometría de Gazebo da la pose en el
             frame del mundo = 'map'.
  vision     cámara cenital (overhead_camera, topics /overhead_camera/aruco_<ID>) +
             vision_tour: recorre los ArUco solo con la cámara, sin Nav2 ni odometría.

Otros argumentos: world:=false (mundo ya abierto), tour:=false (sin el nodo del recorrido),
aruco:=51..59 (ArUco que lleva el robot), rviz:=false, show_image:=false.
El robot aparece en el centro del tablero (1.5, 1.0) mirando a x = 0.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('eurobot_gazebo')
    launch_dir = os.path.join(share, 'launch')
    demo = LaunchConfiguration('demo')
    tour = LaunchConfiguration('tour')
    aruco = LaunchConfiguration('aruco')

    def when(value, extra=None):
        """Condición: demo == value (y, si se da, también extra == true)."""
        expr = ["'", demo, "' == '", value, "'"]
        if extra is not None:
            expr += [" and '", extra, "' == 'true'"]
        return IfCondition(PythonExpression(expr))

    return LaunchDescription([
        DeclareLaunchArgument('demo', default_value='odometria',
                              choices=['odometria', 'vision'],
                              description='odometria (PBI 4.2) o vision (PBI 4.1 + 4.3)'),
        DeclareLaunchArgument('world', default_value='true',
                              description='Lanzar Gazebo con el mundo Eurobot'),
        DeclareLaunchArgument('tour', default_value='true',
                              description='Lanzar el nodo del recorrido'),
        DeclareLaunchArgument('aruco', default_value='51',
                              description='ArUco del robot (51-59)'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz (odometria)'),
        DeclareLaunchArgument('show_image', default_value='true',
                              description='Ventana con lo que ve la cámara cenital (vision)'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'eurobot_world.launch.py')),
            launch_arguments={'aruco': aruco}.items(),
            condition=IfCondition(LaunchConfiguration('world'))),

        # ---------------------------------------------------- PBI 4.2: odometría + Nav2
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation.launch.py')),
            # map y params_file explícitos: gzserver.launch.py declara 'params_file' vacío
            # y, al compartir launch, se colaría en Nav2
            launch_arguments={
                'use_sim_time': 'true',
                'rviz': LaunchConfiguration('rviz'),
                'map': os.path.join(share, 'maps', 'eurobot.yaml'),
                'params_file': os.path.join(share, 'config', 'nav2_params.yaml'),
            }.items(),
            condition=when('odometria')),

        # El nodo espera solo a que /navigate_to_pose esté disponible
        Node(package='eurobot_gazebo', executable='aruco_tour', output='screen',
             parameters=[{'use_sim_time': True}],
             condition=when('odometria', tour)),

        # ------------------------------------------- PBI 4.1 + 4.3: cámara cenital
        Node(package='g05_prii3_vision', executable='overhead_camera', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'source': 'topic',
                 'robot_marker_height': 0.15,   # ArUco encima del TurtleBot3 simulado
                 'show_image': LaunchConfiguration('show_image'),
             }],
             condition=when('vision')),

        Node(package='eurobot_gazebo', executable='vision_tour', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'robot_id': aruco,
                 'robot_yaw_offset': 3.14159265,
                 'marker_offset': -0.05,
             }],
             condition=when('vision', tour)),
    ])
