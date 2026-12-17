"""Sprint 4 con el JetBot real: driver + la demo elegida, todo bajo el namespace /g05.

    ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=odometria   # PBI 4.2
    ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=vision      # PBI 4.1 + 4.3
    ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=vision_nav2 # PBI 4.3 con Nav2
    ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py use_driver:=false  # driver aparte
    ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py tour:=false        # sin recorrido

Dominio: todo se lanza con ROS_DOMAIN_ID=28, el del laboratorio (argumento domain_id).

Namespace: todos los robots del laboratorio comparten ROS_DOMAIN_ID, así que lo de nuestro
robot (driver, Nav2, mapa, nodos del recorrido) se publica bajo /g05: /g05/cmd_vel, /g05/odom,
/g05/scan, /g05/navigate_to_pose... Las TF también: /tf y /tf_static se remapean a /g05/tf y
/g05/tf_static, para que nuestro árbol (map -> odom -> base_link) no se mezcle con el de los
otros robots, que usan los mismos nombres de frames. La cámara cenital NO va en el namespace:
publica en /overhead_camera/aruco_<ID>, como pide el enunciado.
El driver tiene que estar también en /g05: lanzarlo con este launch en el JetBot
(use_driver:=true, por defecto). Con use_driver:=false se supone que ya corre en /g05.

demo:=vision: cámara cenital (overhead_camera.launch.py de g05_prii3_vision: busca sola la
cámara USB o la de la torre y abre el visor) + vision_tour, sin Nav2 ni odometría. Si la
cámara cenital ya está publicando en otro ordenador (camara.sh), añadir camara_cenital:=false.

demo:=odometria: mapa del tablero + Nav2 (sin AMCL) + RViz + aruco_tour.
Localización solo por odometría: el lidar pasa por encima de la valla, así que no hay AMCL.
La odometría del JetBot empieza en (0, 0, 0) donde arranca el driver, por eso se publica una
TF fija map -> odom con la pose en la que se coloca el robot sobre el tablero (argumentos
x, y, yaw; por defecto el centro mirando hacia x = 0, igual que en la simulación).
Colocar el robot ANTES de arrancar el driver (o reiniciar el driver tras colocarlo).

demo:=vision_nav2: como odometria (mapa + Nav2 + aruco_tour), pero sin la TF fija: la
map -> odom la publica camera_localizer con la pose del robot que da la cámara cenital, así
que la cámara hace de localización de Nav2 (como AMCL). El robot empieza parado en la pose
inicial (x, y, yaw): ahí mide el giro del ArUco. El desplazamiento del ArUco respecto al
centro del robot se pasa con marker_offset y marker_offset_y (los da la autocalibración de
demo:=vision). Con camara_cenital:=false si la torre ya está publicando.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from nav2_common.launch import RewrittenYaml

PKG = 'g05_prii3_eurobot'


def generate_launch_description():
    pkg = get_package_share_directory(PKG)
    nav2 = get_package_share_directory('nav2_bringup')
    vision = get_package_share_directory('g05_prii3_vision')
    sim_time = LaunchConfiguration('use_sim_time')
    params = {'use_sim_time': sim_time}
    demo = LaunchConfiguration('demo')
    namespace = LaunchConfiguration('namespace')

    def metros(nombre):
        """Altura en m y siempre con decimales: acepta 0.19, 19 (cm) o 0.2."""
        v = LaunchConfiguration(nombre)
        return PythonExpression(['str(float(', v, ') / (100.0 if float(', v,
                                 ') > 2 else 1.0))'])
    altura = metros('robot_marker_height')

    def when(value, extra=None):
        """Condición: demo == value (y, si se da, también extra == true)."""
        values = tuple(value) if isinstance(value, (list, tuple)) else (value,)
        expr = ["'", demo, "' in ", repr(values)]
        if extra is not None:
            expr += [" and '", extra, "' == 'true'"]
        return IfCondition(PythonExpression(expr))

    odom = when(['odometria', 'vision_nav2'])     # mapa + Nav2

    # Los parámetros de Nav2 usan /odom (absoluto) en bt_navigator: se pasa a relativo para
    # que se resuelva dentro del namespace. El resto, en config/nav2_params_jetbot.yaml.
    nav2_params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={'odom_topic': 'odom'},
        convert_types=True)

    # Lo que va dentro del namespace del robot
    robot = [
        PushRosNamespace(namespace),
        SetRemap('/tf', 'tf'),
        SetRemap('/tf_static', 'tf_static'),

        # ---------------------------------------------- PBI 4.2: odometría + Nav2
        # Mapa del tablero (/g05/map)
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
             condition=when('odometria')),

        # Servidores de Nav2 (planner, controller, behaviors, bt_navigator, ...), sin AMCL.
        # 'namespace' sirve para que navigation_launch.py coloque los parámetros bajo /g05.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'navigation_launch.py')),
            launch_arguments={'namespace': namespace,
                              'use_sim_time': sim_time,
                              'params_file': nav2_params,
                              'autostart': 'true'}.items(),
            condition=odom),

        Node(package=PKG, executable='aruco_tour', output='screen', parameters=[params],
             condition=when(['odometria', 'vision_nav2'], LaunchConfiguration('tour'))),

        # ------------------------------ PBI 4.3 con Nav2: la cámara localiza a Nav2
        # Publica map -> odom (en /g05/tf) a partir de /overhead_camera/aruco_<ID>
        Node(package=PKG, executable='camera_localizer', output='screen',
             parameters=[{
                 **params,
                 'robot_id': LaunchConfiguration('aruco'),
                 'x': LaunchConfiguration('x'),
                 'y': LaunchConfiguration('y'),
                 'yaw': LaunchConfiguration('yaw'),
                 'calibrate_yaw': True,
                 'marker_offset': LaunchConfiguration('marker_offset'),
                 'marker_offset_y': LaunchConfiguration('marker_offset_y'),
                 'marker_height': altura,
                 'camera_marker_height': PythonExpression([
                     '(', altura, ") if '",
                     LaunchConfiguration('camara_cenital'), "'.lower() == 'true' else (",
                     metros('altura_camara'), ')']),
             }],
             condition=when('vision_nav2')),

        # ---------------------------------------------- PBI 4.3: guiado por visión
        # Lee /overhead_camera/aruco_<ID> (fuera del namespace) y publica en /g05/cmd_vel
        Node(package=PKG, executable='vision_tour', output='screen',
             parameters=[{
                 'robot_id': LaunchConfiguration('aruco'),
                 'auto_calibrate': LaunchConfiguration('calibrar'),
                 'cal_speed': LaunchConfiguration('min_linear'),
                 'robot_yaw_offset': LaunchConfiguration('robot_yaw_offset'),
                 'marker_offset': LaunchConfiguration('marker_offset'),
                 'marker_offset_y': LaunchConfiguration('marker_offset_y'),
                 'min_linear': LaunchConfiguration('min_linear'),
                 'max_linear': LaunchConfiguration('max_linear'),
                 'min_angular': LaunchConfiguration('min_angular'),
                 'goal_tolerance': LaunchConfiguration('tolerancia'),
                 'final_tolerance': PythonExpression([LaunchConfiguration('tolerancia'),
                                                      ' + 0.01']),
                 # Corrección de altura: la cámara cenital sitúa el ArUco del robot a
                 # camera_marker_height (la nuestra, si la arranca este launch; la de la torre,
                 # altura_camara, si no) y en realidad está a robot_marker_height
                 'marker_height': altura,
                 'camera_marker_height': PythonExpression([
                     '(', altura, ") if '",
                     LaunchConfiguration('camara_cenital'), "'.lower() == 'true' else (",
                     metros('altura_camara'), ')']),
             }],
             condition=when('vision', LaunchConfiguration('tour'))),
    ]

    # El driver solo existe en el JetBot: se incluye si está instalado y use_driver:=true
    try:
        jetbot = get_package_share_directory('jetbot_pro_ros2')
        robot.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(jetbot, 'launch', 'jetbot.py')),
            condition=IfCondition(LaunchConfiguration('use_driver'))))
    except Exception:
        print(f'[{PKG}] jetbot_pro_ros2 no encontrado: se lanza sin driver')

    return LaunchDescription([
        # Dominio ROS del laboratorio: todo lo que lanza este fichero va en él, aunque la
        # terminal no tenga ROS_DOMAIN_ID. Para ver los topics desde otra terminal:
        # export ROS_DOMAIN_ID=28
        DeclareLaunchArgument('domain_id', default_value='28',
                              description='ROS_DOMAIN_ID del laboratorio'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain_id')),

        DeclareLaunchArgument('namespace', default_value='g05',
                              description='Namespace del robot (todos comparten ROS_DOMAIN_ID)'),
        DeclareLaunchArgument('demo', default_value='odometria',
                              choices=['odometria', 'vision', 'vision_nav2'],
                              description='odometria (PBI 4.2), vision (PBI 4.1 + 4.3) o '
                                          'vision_nav2 (PBI 4.3 con Nav2)'),
        DeclareLaunchArgument('use_driver', default_value='true',
                              description='Lanzar el driver jetbot_pro_ros2 (si está instalado)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('tour', default_value='true',
                              description='Lanzar el nodo del recorrido'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true solo para probar este launch contra Gazebo '
                                          '(eurobot_gazebo jetbot_sim_bridge)'),
        DeclareLaunchArgument('x', default_value='1.5', description='x inicial del robot (m)'),
        DeclareLaunchArgument('y', default_value='1.0', description='y inicial del robot (m)'),
        DeclareLaunchArgument('yaw', default_value='3.14159',
                              description='Orientación inicial del robot (rad)'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'eurobot.yaml'),
                              description='Mapa del tablero'),
        # Parámetros de Nav2 para el JetBot: controlador Regulated Pure Pursuit (no DWB) y
        # costmaps solo con el mapa (sin lidar). DWB frena al acercarse al objetivo por debajo
        # de la zona muerta de los motores del JetBot y se quedaba a 10-25 cm sin llegar;
        # RPP tiene velocidad mínima de aproximación y gira en el sitio a velocidad fija.
        # Probado contra Gazebo con la zona muerta simulada (eurobot_gazebo jetbot_sim_bridge).
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config',
                                                         'nav2_params_jetbot.yaml'),
                              description='Parámetros de Nav2 (por defecto, RPP para el JetBot)'),

        # demo:=vision. Altura del ArUco del JetBot medida en el laboratorio: 0,19 m.
        # El giro del marcador y su desplazamiento respecto al centro del robot los mide
        # vision_tour al arrancar (calibrar:=true); calibrar:=false usa los tres de abajo.
        DeclareLaunchArgument('aruco', default_value='52', description='ArUco del JetBot (51-59)'),
        DeclareLaunchArgument('calibrar', default_value='true',
                              description='Al arrancar, avanzar, volver y dar una vuelta para '
                                          'medir cómo está pegado el ArUco'),
        DeclareLaunchArgument('camara_cenital', default_value='true',
                              description='Arrancar la cámara cenital (false si ya corre en '
                                          'otro ordenador)'),
        DeclareLaunchArgument('camara', default_value='auto',
                              description='Cámara cenital: auto | usb | torre'),
        DeclareLaunchArgument('camera_index', default_value='-1',
                              description='Cámara USB (/dev/videoN); -1 = la primera'),
        DeclareLaunchArgument('visor', default_value='true',
                              description='Visor de la cámara cenital (ver_camara)'),
        DeclareLaunchArgument('robot_marker_height', default_value='0.19',
                              description='Altura (m, o cm si es > 2) del ArUco del JetBot sobre el suelo. '
                                          '(medida: 0.19). De ella depende dónde para el robot'),
        DeclareLaunchArgument('altura_camara', default_value='0.45',
                              description='robot_marker_height con el que corre la cámara de '
                                          'la torre (camara_cenital:=false); 0.45 por defecto'),
        DeclareLaunchArgument('robot_yaw_offset', default_value='0.0',
                              description='Orientación del robot = yaw del ArUco + esto (rad)'),
        DeclareLaunchArgument('marker_offset', default_value='0.0',
                              description='Distancia (m) del ArUco al centro del robot, '
                                          '+ si está por delante'),
        DeclareLaunchArgument('marker_offset_y', default_value='0.0',
                              description='Distancia (m) del ArUco al eje del robot, '
                                          '+ si está a la izquierda'),
        DeclareLaunchArgument('min_linear', default_value='0.08',
                              description='Velocidad mínima de avance (m/s): por debajo, '
                                          'las ruedas del JetBot no giran'),
        DeclareLaunchArgument('max_linear', default_value='0.18',
                              description='Velocidad máxima de avance (m/s)'),
        DeclareLaunchArgument('min_angular', default_value='0.0',
                              description='Velocidad mínima de giro sobre sí mismo (rad/s): '
                                          'subirla si el robot se queda atascado girando'),
        DeclareLaunchArgument('tolerancia', default_value='0.02',
                              description='Distancia (m) a la que para en cada objetivo; el '
                                          'error final se acepta hasta tolerancia + 1 cm'),

        GroupAction(robot),

        # RViz con la vista de Nav2 para un robot con namespace (topics y TF de /g05)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'rviz_launch.py')),
            launch_arguments={'namespace': namespace, 'use_namespace': 'true'}.items(),
            condition=when(['odometria', 'vision_nav2'], LaunchConfiguration('rviz'))),

        # ------------------------------------- PBI 4.1: cámara cenital (sin namespace)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(vision, 'launch', 'overhead_camera.launch.py')),
            launch_arguments={
                'camara': LaunchConfiguration('camara'),
                'camera_index': LaunchConfiguration('camera_index'),
                'robot_marker_height': altura,
                'visor': LaunchConfiguration('visor'),
            }.items(),
            condition=when(['vision', 'vision_nav2'], LaunchConfiguration('camara_cenital'))),
    ])
