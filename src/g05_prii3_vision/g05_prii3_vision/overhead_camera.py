#!/usr/bin/env python3
"""PBI 4.1 - ArUcos del tablero Eurobot vistos por la cámara cenital.

Por cada ArUco detectado (DICT_4X4_100) publica en /overhead_camera/aruco_<ID>
(std_msgs/String, JSON) su id y sus coordenadas:

    {"id": 51, "x": 1.548, "y": 0.996, "yaw": -0.01, "u": 644.2, "v": 341.0}

  x, y  posición en metros en el frame del tablero (reglamento Eurobot: origen en la
        esquina del lado amarillo, tablero de 3 x 2 m, centro en (1.5, 1.0)).
  yaw   orientación (rad) del eje x del marcador (esquina 0 -> esquina 1).
  u, v  centro del marcador en la imagen (píxeles).

Si un ArUco deja de verse durante 'lost_timeout' segundos se deja de publicar y su topic
desaparece (ros2 topic list); vuelve a aparecer al detectarlo otra vez.

Cómo se pasa de píxeles a metros: los ArUco fijos 20-23 están en posiciones conocidas del
tablero. Con ellos y los parámetros intrínsecos de la cámara, solvePnP da la pose de la
cámara respecto al tablero (se calcula una vez: la cámara está fija). Cada marcador se
sitúa cortando el rayo de la cámara que pasa por él con el plano horizontal de su altura:
z = 0 para los del tablero y z = robot_marker_height para los de los robots (51-59), que
van encima del robot. Sin esa corrección de altura el robot aparecería desplazado
(paralaje) unos 10 cm.

Fuente de imagen (parámetro 'source'):
  topic  imagen ROS (simulación: /overhead_camera/image_raw + camera_info)
  usb    cámara USB con OpenCV (robot real), intrínsecos del fichero de calibración
"""
import json
import math
import os

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

# Posición (x, y) en metros de los ArUco fijos del tablero Eurobot
BOARD_ARUCOS = {
    20: (0.6, 1.4),
    21: (2.4, 1.4),
    22: (0.6, 0.6),
    23: (2.4, 0.6),
}
ROBOT_IDS = range(51, 60)


def load_calibration(path):
    """K y D de un yaml de calibración: formato OpenCV (cv2.FileStorage) o ROS."""
    with open(path) as f:
        first = f.readline()
    if first.startswith('%YAML'):
        fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
        K = D = None
        for k_name, d_name in (('camera_matrix', 'distortion_coefficients'),
                               ('matriz_camara', 'distorsion')):
            if not fs.getNode(k_name).empty():
                K = fs.getNode(k_name).mat()
                D = fs.getNode(d_name).mat()
                break
        fs.release()
        if K is None:
            raise ValueError('no hay camera_matrix ni matriz_camara')
    else:
        with open(path) as f:
            data = yaml.safe_load(f)
        K = np.array(data['camera_matrix']['data'], dtype=np.float64).reshape(3, 3)
        D = np.array(data['distortion_coefficients']['data'], dtype=np.float64)
    return K.astype(np.float64), D.astype(np.float64).ravel()


def default_calib_path():
    config = os.path.join(get_package_share_directory('g05_prii3_vision'), 'config')
    for name in ('camera_calibration.yaml', 'camera_calibration.yml'):
        path = os.path.join(config, name)
        if os.path.exists(path):
            return path
    return ''


def line_intersection(c):
    """Centro del marcador = cruce de sus diagonales (exacto en perspectiva, a diferencia
    de la media de las esquinas)."""
    p = [np.append(x, 1.0) for x in c]
    x = np.cross(np.cross(p[0], p[2]), np.cross(p[1], p[3]))
    return x[:2] / x[2]


def image_to_bgr(msg):
    """sensor_msgs/Image -> imagen BGR de OpenCV (sin cv_bridge)."""
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(
            msg.height, msg.width, 3)
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img
    if msg.encoding == 'mono8':
        img = buf.reshape(msg.height, msg.step)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    raise ValueError(f'codificación no soportada: {msg.encoding}')


class OverheadCamera(Node):

    def __init__(self):
        super().__init__('overhead_camera')
        self.declare_parameter('source', 'topic')            # topic | usb
        self.declare_parameter('image_topic', '/overhead_camera/image_raw')
        self.declare_parameter('camera_info_topic', '/overhead_camera/camera_info')
        self.declare_parameter('camera_index', 4)            # /dev/video4 (USB)
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('fps', 15.0)
        self.declare_parameter('calib_file', '')             # vacío = config/ del paquete
        self.declare_parameter('robot_marker_height', 0.15)  # m (TurtleBot3 simulado)
        self.declare_parameter('lost_timeout', 1.0)          # s sin verlo -> topic fuera
        self.declare_parameter('show_image', True)

        self.robot_h = float(self.get_parameter('robot_marker_height').value)
        self.lost_timeout = float(self.get_parameter('lost_timeout').value)
        self.show = bool(self.get_parameter('show_image').value)

        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
        if hasattr(cv2.aruco, 'ArucoDetector'):      # OpenCV >= 4.7
            detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
            self.detect = detector.detectMarkers
        else:
            params = cv2.aruco.DetectorParameters_create()
            self.detect = lambda img: cv2.aruco.detectMarkers(img, dictionary, parameters=params)

        self.K = None          # intrínsecos (para el tamaño de imagen real)
        self.D = None
        self.R = None          # rotación tablero -> cámara (de solvePnP)
        self.cam = None        # posición de la cámara en el frame del tablero
        self.pubs = {}         # id -> publisher
        self.last_seen = {}    # id -> instante (s)

        if self.get_parameter('source').value == 'usb':
            self.setup_usb()
        else:
            self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                     self.info_cb, qos_profile_sensor_data)
            self.create_subscription(Image, self.get_parameter('image_topic').value,
                                     self.image_cb, qos_profile_sensor_data)
            self.min_period = 1.0 / float(self.get_parameter('fps').value)
            self.last_t = 0.0
        self.create_timer(0.2, self.drop_lost)
        self.get_logger().info('Publicando en /overhead_camera/aruco_<ID>')

    # ------------------------------------------------------------- fuentes de imagen
    def setup_usb(self):
        cam = self.get_parameter('camera_index').value
        self.cap = cv2.VideoCapture(cam, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.get_logger().error(f'No se pudo abrir la cámara {cam}')
            raise SystemExit(1)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.get_parameter('width').value)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.get_parameter('height').value)
        self.calib = None
        path = self.get_parameter('calib_file').value or default_calib_path()
        if path:
            try:
                self.calib = load_calibration(path)
                self.get_logger().info(f'Calibración: {path}')
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'Calibración no válida ({e})')
        self.create_timer(1.0 / float(self.get_parameter('fps').value), self.usb_loop)

    def usb_loop(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Frame no leído', throttle_duration_sec=2.0)
            return
        if self.K is None:
            self.K, self.D = self.usb_intrinsics(frame.shape[1], frame.shape[0])
        self.process(frame)

    def usb_intrinsics(self, w, h):
        if self.calib is not None:
            K, D = self.calib
            # La calibración puede estar hecha a otra resolución: se escala K con el
            # centro óptico (cx ~ (ancho - 1) / 2 en la imagen de la calibración).
            s = w / (2.0 * (K[0, 2] + 0.5))
            K = K.copy()
            K[:2] *= s
            if abs(s - 1.0) > 0.05:
                self.get_logger().info(f'Calibración reescalada x{s:.2f} a {w}x{h}')
            return K, D
        self.get_logger().warn('Sin calibración: intrínsecos aproximados (FOV ~ 65 grados)')
        f = 0.8 * w
        return np.array([[f, 0, w / 2.0], [0, f, h / 2.0], [0, 0, 1]]), np.zeros(5)

    def info_cb(self, msg):
        if self.K is None and msg.k[0] > 0:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d, dtype=np.float64) if len(msg.d) else np.zeros(5)

    def image_cb(self, msg):
        now = self.now()
        if self.K is None or now - self.last_t < self.min_period:
            return
        self.last_t = now
        try:
            frame = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        self.process(frame)

    # ------------------------------------------------------------------- geometría
    def undistort(self, pts):
        """Píxeles -> píxeles sin distorsión (misma K)."""
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
        if not np.any(self.D):
            return pts.reshape(-1, 2)
        return cv2.undistortPoints(pts, self.K, self.D, P=self.K).reshape(-1, 2)

    def locate_camera(self, centers):
        """Pose de la cámara a partir de los cuatro ArUco fijos del tablero."""
        ids = sorted(BOARD_ARUCOS)
        obj = np.array([[*BOARD_ARUCOS[i], 0.0] for i in ids])
        img = np.array([centers[i] for i in ids])
        ok, rvec, tvec = cv2.solvePnP(obj, img, self.K, None, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return
        self.R, _ = cv2.Rodrigues(rvec)
        self.cam = (-self.R.T @ tvec).ravel()
        self.Kinv = np.linalg.inv(self.K)
        x, y, z = self.cam
        self.get_logger().info(
            f'Cámara localizada en el tablero: ({x:.3f}, {y:.3f}, {z:.3f}) m')

    def to_plane(self, uv, height):
        """Punto del plano z = height que se ve en el píxel uv (ya sin distorsión)."""
        ray = self.R.T @ self.Kinv @ np.array([uv[0], uv[1], 1.0])
        s = (height - self.cam[2]) / ray[2]
        return self.cam + s * ray

    # ------------------------------------------------------------------ detección
    def process(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detect(gray)
        found = {}
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                c = self.undistort(c.reshape(4, 2))
                found[int(i)] = (c, line_intersection(c))

        if self.R is None:
            if all(i in found for i in BOARD_ARUCOS):
                self.locate_camera({i: found[i][1] for i in BOARD_ARUCOS})
            else:
                missing = [i for i in BOARD_ARUCOS if i not in found]
                self.get_logger().warn(f'Esperando a ver los ArUco del tablero (faltan '
                                       f'{missing})', throttle_duration_sec=3.0)

        now = self.now()
        for i, (c, center) in found.items():
            data = {'id': i}
            if self.R is not None:
                h = self.robot_h if i in ROBOT_IDS else 0.0
                p = self.to_plane(center, h)
                c0, c1 = self.to_plane(c[0], h), self.to_plane(c[1], h)
                data.update(x=round(float(p[0]), 3), y=round(float(p[1]), 3),
                            yaw=round(math.atan2(c1[1] - c0[1], c1[0] - c0[0]), 3))
            data.update(u=round(float(center[0]), 1), v=round(float(center[1]), 1))
            self.publish(i, data)
            self.last_seen[i] = now
            if self.show:
                self.draw(frame, c, data)

        if self.show:
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            cv2.imshow('overhead_camera', frame)
            cv2.waitKey(1)

    def draw(self, frame, c, data):
        if 'x' not in data:
            return
        u, v = int(data['u']), int(data['v'])
        cv2.putText(frame, f"({data['x']:.2f}, {data['y']:.2f})", (u - 45, v + 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)

    def publish(self, i, data):
        if i not in self.pubs:
            self.pubs[i] = self.create_publisher(String, f'/overhead_camera/aruco_{i}', 10)
            self.get_logger().info(f'ArUco {i} detectado: /overhead_camera/aruco_{i}')
        msg = String()
        msg.data = json.dumps(data)
        self.pubs[i].publish(msg)

    def drop_lost(self):
        now = self.now()
        for i in [i for i, t in self.last_seen.items() if now - t > self.lost_timeout]:
            self.destroy_publisher(self.pubs.pop(i))
            del self.last_seen[i]
            self.get_logger().info(f'ArUco {i} perdido: se retira su topic')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def destroy_node(self):
        if hasattr(self, 'cap'):
            self.cap.release()
        if self.show:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OverheadCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
