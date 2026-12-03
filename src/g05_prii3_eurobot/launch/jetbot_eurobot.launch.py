"""Sprint 4 con el JetBot real: driver + la demo elegida.

    ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=odometria   # PBI 4.2
    ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=vision      # PBI 4.1 + 4.3
    ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py use_driver:=false  # driver aparte
    ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py tour:=false        # sin recorrido

demo:=vision: cámara cenital (overhead_camera.launch.py de g05_prii3_vision: busca sola la
cámara USB o la de la torre y abre el visor) + vision_tour, sin Nav2 ni odometría. Se lanza en
el ordenador que tiene la cámara, con use_driver:=false y el driver en el JetBot. Si la cámara
cenital ya está publicando en otro ordenador (camara.sh), añadir camara_cenital:=false.

demo:=odometria: mapa del tablero + Nav2 (sin AMCL) + RViz + aruco_tour.

Localización solo por odometría: el lidar pasa por encima de la valla, así que no hay AMCL.
La odometría del JetBot empieza en (0, 0, 0) donde arranca el driver, por eso se publica una
TF fija map -> odom con la pose en la que se coloca el robot sobre el tablero (argumentos
x, y, yaw; por defecto el centro mirando hacia x = 0, igual que en la simulación).
Colocar el robot ANTES de arrancar el driver (o reiniciar el driver tras colocarlo).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

PKG = 'g05_prii3_eurobot'


def generate_launch_description():
    pkg = get_package_share_directory(PKG)
    nav2 = get_package_share_directory('nav2_bringup')
    vision = get_package_share_directory('g05_prii3_vision')
    params = {'use_sim_time': False}
    demo = LaunchConfiguration('demo')

    def when(value, extra=None):
        """Condición: demo == value (y, si se da, también extra == true)."""
        expr = ["'", demo, "' == '", value, "'"]
        if extra is not None:
            expr += [" and '", extra, "' == 'true'"]
        return IfCondition(PythonExpression(expr))

    odom = when('odometria')

    ld = LaunchDescription([
        DeclareLaunchArgument('demo', default_value='odometria',
                              choices=['odometria', 'vision'],
                              description='odometria (PBI 4.2) o vision (PBI 4.1 + 4.3)'),
        DeclareLaunchArgument('use_driver', default_value='true',
                              description='Lanzar el driver jetbot_pro_ros2 (si está instalado)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('tour', default_value='true',
                              description='Lanzar el nodo aruco_tour'),
        DeclareLaunchArgument('x', default_value='1.5', description='x inicial del robot (m)'),
        DeclareLaunchArgument('y', default_value='1.0', description='y inicial del robot (m)'),
        DeclareLaunchArgument('yaw', default_value='3.14159',
                              description='Orientación inicial del robot (rad)'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'eurobot.yaml'),
                              description='Mapa del tablero'),
        # Por defecto, los parámetros de serie de Nav2 (nav2_bringup/params/nav2_params.yaml,
        # controlador DWB). navigation_launch.py sobreescribe su use_sim_time con 'false'.
        # Alternativa: params_file:=<share>/g05_prii3_eurobot/config/nav2_params_jetbot.yaml
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(nav2, 'params', 'nav2_params.yaml'),
                              description='Parámetros de Nav2 (por defecto, los de nav2_bringup)'),

        # demo:=vision. PENDIENTE de medir en el JetBot: altura del ArUco sobre el suelo,
        # giro del marcador respecto al frente del robot y su distancia al eje de las ruedas.
        DeclareLaunchArgument('aruco', default_value='51', description='ArUco del JetBot (51-59)'),
        DeclareLaunchArgument('camara_cenital', default_value='true',
                              description='Arrancar la cámara cenital (false si ya corre en '
                                          'otro ordenador)'),
        DeclareLaunchArgument('camara', default_value='auto',
                              description='Cámara cenital: auto | usb | torre'),
        DeclareLaunchArgument('camera_index', default_value='-1',
                              description='Cámara USB (/dev/videoN); -1 = la primera'),
        DeclareLaunchArgument('visor', default_value='true',
                              description='Visor de la cámara cenital (ver_camara)'),
        DeclareLaunchArgument('robot_marker_height', default_value='0.10',
                              description='Altura (m) del ArUco del JetBot sobre el suelo'),
        DeclareLaunchArgument('robot_yaw_offset', default_value='0.0',
                              description='Orientación del robot = yaw del ArUco + esto (rad)'),
        DeclareLaunchArgument('marker_offset', default_value='0.0',
                              description='Distancia (m) del ArUco al centro del robot, '
                                          '+ si está por delante'),

        # Mapa del tablero (/map)
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[{'yaml_filename': LaunchConfiguration('map'), **params}],
             condition=odom),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map', output='screen',
             parameters=[{**params, 'autostart': True, 'node_names': ['map_server']}],
             condition=odom),

        # map -> odom fija = pose inicial del robot en el tablero (en vez de AMCL)
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='map_to_odom', output='screen',
             arguments=['--x', LaunchConfiguration('x'), '--y', LaunchConfiguration('y'),
                        '--yaw', LaunchConfiguration('yaw'),
                        '--frame-id', 'map', '--child-frame-id', 'odom'],
             condition=odom),

        # Servidores de Nav2 (planner, controller, behaviors, bt_navigator, ...), sin AMCL
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'navigation_launch.py')),
            launch_arguments={'use_sim_time': 'false',
                              'params_file': LaunchConfiguration('params_file'),
                              'autostart': 'true'}.items(),
            condition=odom),

        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', os.path.join(nav2, 'rviz', 'nav2_default_view.rviz')],
             condition=when('odometria', LaunchConfiguration('rviz'))),

        Node(package=PKG, executable='aruco_tour', output='screen', parameters=[params],
             condition=when('odometria', LaunchConfiguration('tour'))),

        # ------------------------------------------- PBI 4.1 + 4.3: cámara cenital
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(vision, 'launch', 'overhead_camera.launch.py')),
            launch_arguments={
                'camara': LaunchConfiguration('camara'),
                'camera_index': LaunchConfiguration('camera_index'),
                'robot_marker_height': LaunchConfiguration('robot_marker_height'),
                'visor': LaunchConfiguration('visor'),
            }.items(),
            condition=when('vision', LaunchConfiguration('camara_cenital'))),

        Node(package=PKG, executable='vision_tour', output='screen',
             parameters=[{
                 'robot_id': LaunchConfiguration('aruco'),
                 'robot_yaw_offset': LaunchConfiguration('robot_yaw_offset'),
                 'marker_offset': LaunchConfiguration('marker_offset'),
             }],
             condition=when('vision', LaunchConfiguration('tour'))),
    ])

    # El driver solo existe en el JetBot: se incluye si está instalado y use_driver:=true
    try:
        jetbot = get_package_share_directory('jetbot_pro_ros2')
        ld.add_action(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(jetbot, 'launch', 'jetbot.py')),
            condition=IfCondition(LaunchConfiguration('use_driver'))))
    except Exception:
        print(f'[{PKG}] jetbot_pro_ros2 no encontrado: se lanza sin driver')

    return ld
