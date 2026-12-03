"""Cámara cenital: un topic /overhead_camera/aruco_<ID> por ArUco detectado (PBI 4.1).

    ros2 launch g05_prii3_vision overhead_camera.launch.py

Busca sola la cámara: la primera USB que haya y, si no hay ninguna, la IMX477 de la torre (CSI).
Abre el visor (ver_camara: lo que ve la cámara y lo que se publica); al cerrarlo (q) se para todo.
Argumentos (todos opcionales):
    camara:=auto|usb|torre      robot_marker_height:=0.20      visor:=false (sin ventana)
    camera_index:=N (USB)       calibration_file:=ruta.yaml
"""
import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


def camaras():
    """(índices de las cámaras USB que capturan, hay CSI) según /sys/class/video4linux."""
    usb, csi = [], False
    for d in sorted(glob.glob('/sys/class/video4linux/video*')):
        disp = os.path.realpath(os.path.join(d, 'device'))
        try:
            indice = open(os.path.join(d, 'index')).read().strip()
        except OSError:
            indice = '0'
        if '/usb' in disp:
            if indice == '0':   # cada cámara USB crea dos /dev/video: el de índice 0 es el de imagen
                usb.append(int(d.rsplit('video', 1)[1]))
        elif 'tegra-capture-vi' in disp:
            csi = True
    return usb, csi


def lanzar(context):
    a = lambda n: context.launch_configurations[n]
    share = get_package_share_directory('g05_prii3_vision')
    camara, indice = a('camara'), int(a('camera_index'))
    usb, csi = camaras()
    if camara == 'auto':
        camara = 'usb' if (usb or indice >= 0) else 'torre' if csi else 'usb'
    if camara == 'usb' and indice < 0:
        indice = usb[0] if usb else 0
    extra = {'robot_marker_height': float(a('robot_marker_height')), 'show': a('show').lower() == 'true'}
    if camara == 'usb':
        extra['camera_index'] = indice
    if a('calibration_file'):
        extra['calibration_file'] = a('calibration_file')
    texto = f'Cámara: {camara}' + (f' (/dev/video{indice})' if camara == 'usb' else ' (IMX477 por CSI)') + \
        f' · USB vistas: {usb or "ninguna"} · marcador del robot a {extra["robot_marker_height"]} m'
    acciones = [LogInfo(msg=texto),
                Node(package='g05_prii3_vision', executable='overhead_camera', name='overhead_camera', output='screen',
                     parameters=[os.path.join(share, 'config', 'overhead_camera.yaml'),
                                 os.path.join(share, 'config', f'{camara}.yaml'), extra])]
    if a('visor').lower() == 'true':
        visor = Node(package='g05_prii3_vision', executable='ver_camara', name='ver_camara', output='screen')
        # Cerrar el visor (q, Esc, la X) para todo; si falla al abrir (sin pantalla), la cámara sigue publicando
        acciones += [visor, RegisterEventHandler(OnProcessExit(
            target_action=visor,
            on_exit=lambda ev, ctx: [EmitEvent(event=Shutdown(reason='visor cerrado'))] if ev.returncode == 0 else
            [LogInfo(msg='Visor sin pantalla: overhead_camera sigue publicando (Ctrl+C para parar)')]))]
    return acciones


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camara', default_value='auto', description='auto | usb | torre'),
        DeclareLaunchArgument('camera_index', default_value='-1', description='/dev/videoN de la USB; -1 = la primera'),
        DeclareLaunchArgument('robot_marker_height', default_value='0.45',
                              description='m, cara de arriba del marcador del robot. MEDIRLO'),
        DeclareLaunchArgument('calibration_file', default_value='', description="'' = la de la cámara elegida"),
        DeclareLaunchArgument('show', default_value='false', description='ventana simple de OpenCV (mejor el visor)'),
        DeclareLaunchArgument('visor', default_value='true', description='ver_camara: imagen, tablero y ArUco'),
        OpaqueFunction(function=lanzar),
    ])
