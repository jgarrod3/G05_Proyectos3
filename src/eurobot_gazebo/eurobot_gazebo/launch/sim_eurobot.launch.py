"""Sprint 4 en simulación: tablero Eurobot en Gazebo + la demo elegida.

    ros2 launch eurobot_gazebo sim_eurobot.launch.py demo:=odometria   # PBI 4.2
    ros2 launch eurobot_gazebo sim_eurobot.launch.py demo:=vision      # PBI 4.1 + 4.3
    ros2 launch eurobot_gazebo sim_eurobot.launch.py demo:=vision_nav2 # PBI 4.3 con Nav2

  odometria  Nav2 (sin AMCL) + RViz + aruco_tour: recorre los ArUco enviando objetivos a Nav2.
             La TF map -> odom es fija (identidad): la odometría de Gazebo da la pose en el
             frame del mundo = 'map'.
  vision     cámara cenital (overhead_camera, topics /overhead_camera/aruco_<ID>) +
             vision_tour: recorre los ArUco solo con la cámara, sin Nav2 ni odometría.
  vision_nav2  cámara cenital + Nav2 + aruco_tour: el mismo recorrido que odometria, pero la
             TF map -> odom la calcula camera_localizer con la pose que da la cámara (la
             cámara hace de localización de Nav2, como AMCL).

Otros argumentos: world:=false (mundo ya abierto), tour:=false (sin el nodo del recorrido),
aruco:=51..59 (ArUco que lleva el robot), rviz:=false, visor:=false (sin el visor de la cámara).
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
    vision_share = get_package_share_directory('g05_prii3_vision')
    launch_dir = os.path.join(share, 'launch')
    demo = LaunchConfiguration('demo')
    tour = LaunchConfiguration('tour')
    aruco = LaunchConfiguration('aruco')

    def when(value, extra=None):
        """Condición: demo == value (y, si se da, también extra == true)."""
        values = tuple(value) if isinstance(value, (list, tuple)) else (value,)
        expr = ["'", demo, "' in ", repr(values)]
        if extra is not None:
            expr += [" and '", extra, "' == 'true'"]
        return IfCondition(PythonExpression(expr))

    return LaunchDescription([
        DeclareLaunchArgument('demo', default_value='odometria',
                              choices=['odometria', 'vision', 'vision_nav2'],
                              description='odometria (PBI 4.2), vision (PBI 4.1 + 4.3) o '
                                          'vision_nav2 (PBI 4.3 con Nav2)'),
        DeclareLaunchArgument('world', default_value='true',
                              description='Lanzar Gazebo con el mundo Eurobot'),
        DeclareLaunchArgument('tour', default_value='true',
                              description='Lanzar el nodo del recorrido'),
        DeclareLaunchArgument('aruco', default_value='51',
                              description='ArUco del robot (51-59)'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz (odometria)'),
        DeclareLaunchArgument('visor', default_value='true',
                              description='Visor de la cámara cenital, ver_camara (vision)'),
        DeclareLaunchArgument('altura_camara', default_value='0.15',
                              description='Altura (m) a la que la cámara sitúa el ArUco del '
                                          'robot. El real está a 0.15; 0.45 = como la torre '
                                          'del laboratorio (vision_tour lo corrige)'),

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
                # vision_nav2: map -> odom la publica camera_localizer, no la TF fija
                'localization': PythonExpression(["'true' if '", demo,
                                                  "' == 'odometria' else 'false'"]),
            }.items(),
            condition=when(['odometria', 'vision_nav2'])),

        # El nodo espera solo a que /navigate_to_pose esté disponible
        Node(package='eurobot_gazebo', executable='aruco_tour', output='screen',
             parameters=[{'use_sim_time': True}],
             condition=when(['odometria', 'vision_nav2'], tour)),

        # ------------------------------------------- PBI 4.1 + 4.3: cámara cenital
        # El mismo nodo que en la cámara real, leyendo la cámara cenital de Gazebo. Sin fichero
        # de calibración: estima la focal con los cuatro ArUco del tablero (como con una USB).
        Node(package='g05_prii3_vision', executable='overhead_camera', name='overhead_camera',
             output='screen',
             parameters=[
                 os.path.join(vision_share, 'config', 'overhead_camera.yaml'),
                 {
                     'source': 'topic',
                     'image_topic': '/overhead_camera/image_raw',
                     'robot_marker_height': LaunchConfiguration('altura_camara'),
                 }],
             condition=when(['vision', 'vision_nav2'])),

        Node(package='g05_prii3_vision', executable='ver_camara', name='ver_camara',
             output='screen',
             condition=when(['vision', 'vision_nav2'], LaunchConfiguration('visor'))),

        Node(package='eurobot_gazebo', executable='vision_tour', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'robot_id': aruco,
                 'robot_yaw_offset': 3.14159265,
                 'marker_offset': -0.05,
                 'marker_height': 0.15,     # ArUco encima del TurtleBot3 simulado
                 'camera_marker_height': LaunchConfiguration('altura_camara'),
             }],
             condition=when('vision', tour)),

        # ---------------------------------- PBI 4.3 con Nav2: la cámara localiza a Nav2
        Node(package='eurobot_gazebo', executable='camera_localizer', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'robot_id': aruco,
                 'x': 1.5, 'y': 1.0, 'yaw': 3.14159265,   # donde aparece el robot
                 'calibrate_yaw': True,
                 'marker_offset': -0.05,
                 'marker_height': 0.15,     # ArUco encima del TurtleBot3 simulado
                 'camera_marker_height': LaunchConfiguration('altura_camara'),
             }],
             condition=when('vision_nav2')),
    ])
