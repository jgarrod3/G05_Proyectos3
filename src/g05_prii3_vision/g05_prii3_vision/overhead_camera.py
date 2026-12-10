#!/usr/bin/env python3
"""
overhead_camera — ArUco vistos por la cámara cenital, uno por topic (PBI 4.1, Sprint 4).

Publica /overhead_camera/aruco_<ID>  std_msgs/String con JSON:
    {"id": 51, "x": 1.548, "y": 0.996, "yaw": -0.01, "u": 644.2, "v": 341.0}
    x, y: m sobre el tablero (marco del reglamento: origen en una esquina, x 0–3, y 0–2)
    yaw:  orientación del marcador en el tablero (rad; lado superior del marcador, esquina 0 → 1)
    u, v: centro del marcador en la imagen (px)
Si un ArUco deja de verse `marker_timeout` s (1 s), su publisher se destruye y el topic desaparece de
`ros2 topic list`; vuelve a aparecer al detectarlo de nuevo.

Píxeles → metros (como camara_cenital de la torre):
  1. solvePnP con las esquinas de los ArUco del tablero (20–23, posiciones conocidas) → R, t de la cámara.
     Se recalcula en cada imagen en la que se ven al menos `min_board_markers`; si no, se usa la última buena
     (la cámara está quieta y los robots pueden tapar alguno).
  2. Cada marcador: su rayo (píxel sin distorsión) se corta con el plano de su altura: z = 0 para los del tablero
     y z = `robot_marker_height` para los de los robots (51–59), que van encima del robot. Sin eso, con la cámara
     inclinada, un marcador alto saldría desplazado decenas de cm.

Fuente de imagen (`source`):
  usb    cv2.VideoCapture(camera_index)          ros2 run g05_prii3_vision overhead_camera --ros-args -p source:=usb -p camera_index:=4
  csi    nvarguscamerasrc (Jetson, como camara_torre)
  topic  sensor_msgs/Image de `image_topic`
  video  fichero `video_path` (pruebas sin cámara)

Intrínseca: `calibration_file` (YAML de camera_calibration / ~/.ros/torre/imx477_1920x1080.yaml). Sin ella, la
focal se estima con los 4 ArUco del tablero en una sola vista (centro óptico en el centro de la imagen, sin
distorsión); si no sale, con `hfov_deg`. Para precisión en los marcadores de los robots, calibrar.
"""
import json
import math
import os
import signal
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

DICCIONARIOS = {n: getattr(cv2.aruco, n) for n in dir(cv2.aruco) if n.startswith('DICT_')}


class DetectorAruco:
    """Mismo uso con la API de OpenCV < 4.7 (detectMarkers) y ≥ 4.7 (ArucoDetector)."""

    def __init__(self, nombre_dic, margen_celda):
        dic = cv2.aruco.getPredefinedDictionary(DICCIONARIOS[nombre_dic])
        if hasattr(cv2.aruco, 'ArucoDetector'):
            p = cv2.aruco.DetectorParameters()
        else:
            p = cv2.aruco.DetectorParameters_create()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.perspectiveRemoveIgnoredMarginPerCell = margen_celda  # marcadores pequeños y en escorzo
        if hasattr(cv2.aruco, 'ArucoDetector'):
            det = cv2.aruco.ArucoDetector(dic, p)
            self._detectar = lambda g: det.detectMarkers(g)
        else:
            self._detectar = lambda g: cv2.aruco.detectMarkers(g, dic, parameters=p)

    def __call__(self, gris):
        esquinas, ids, _ = self._detectar(gris)
        if ids is None:
            return [], []
        return [c.reshape(4, 2).astype(np.float64) for c in esquinas], ids.flatten().tolist()


class OverheadCamera(Node):
    def __init__(self):
        super().__init__('overhead_camera')
        p = self.declare_parameter
        # Fuente de imagen
        p('source', 'usb')                 # usb | csi | topic | video
        p('camera_index', 0)
        p('width', 1280)
        p('height', 720)
        p('fps', 30)
        p('fourcc', 'MJPG')                # USB: MJPG da más fps a alta resolución; '' = el de la cámara
        p('sensor_id', 0)                  # csi
        p('flip_method', 0)                # csi: 2 = girada 180°
        p('image_topic', '/camera/image_raw')
        p('video_path', '')
        # Calibración
        p('calibration_file', '')
        p('hfov_deg', 70.0)                # solo sin calibración y si no se puede estimar la focal
        # ArUco
        p('dictionary', 'DICT_4X4_100')
        p('cell_margin', 0.3)
        p('board_ids', [20, 21, 22, 23])
        p('board_x', [0.6, 2.4, 0.6, 2.4])   # m: centros en el tablero (reglamento Eurobot)
        p('board_y', [1.4, 1.4, 0.6, 0.6])
        p('board_marker_size', 0.10)          # m
        p('min_board_markers', 2)
        p('max_reprojection_px', 8.0)         # solvePnP con más error que esto no se acepta
        p('robot_ids', [51, 52, 53, 54, 55, 56, 57, 58, 59])
        p('robot_marker_height', 0.45)        # m: cara de arriba del marcador del robot. MEDIRLO con nuestros robots
        p('marker_timeout', 1.0)              # s sin verlo: su topic desaparece
        p('min_detections', 3)                # imágenes seguidas antes de crear su topic (falsos positivos de 1 imagen)
        p('topic_prefix', '/overhead_camera/aruco_')
        # Tablero fijo / robot lo más rápido posible
        p('fix_camera_pose', True)            # la cámara está quieta: pose fija tras pose_frames imágenes
        p('pose_frames', 30)                  # imágenes cuyas esquinas del tablero se juntan para fijarla
        p('roi_tracking', True)               # buscar los robots solo alrededor de donde estaban
        p('full_period', 0.25)                # s entre búsquedas en la imagen entera (tablero, robots nuevos)
        p('roi_margin', 2.5)                  # media ventana = roi_margin × lado del marcador en px
        # Depuración
        p('debug_image', True)                # /overhead_camera/image_debug (solo si alguien se suscribe)
        p('debug_hz', 5.0)
        p('show', False)                      # ventana de OpenCV
        p('view_width', 960)                  # /overhead_camera/image para el visor (ver_camara): el ancho al que lo pinta

        g = self.g = lambda n: self.get_parameter(n).value
        self.detectar = DetectorAruco(g('dictionary'), g('cell_margin'))
        m = g('board_marker_size') / 2
        # Esquinas de cada ArUco del tablero (z = 0) en el orden de OpenCV (sup-izq, sup-der, inf-der, inf-izq).
        # En el tablero están derechos: "arriba" del marcador es +y.
        self.tablero = {int(i): np.array([[x - m, y + m, 0], [x + m, y + m, 0], [x + m, y - m, 0], [x - m, y - m, 0]])
                        for i, x, y in zip(g('board_ids'), g('board_x'), g('board_y'))}
        self.robots = set(int(i) for i in g('robot_ids'))

        self.K = self.D = None
        self.calib = self.cargar_calibracion(g('calibration_file'))
        self.R = self.t = self.C = None   # mesa → cámara, y centro de la cámara en la mesa
        self.err_px = float('nan')

        self.cerrojo = threading.Lock()
        self.pubs = {}       # id → publisher
        self.visto = {}      # id → time.monotonic()
        self.rachas = {}     # id → imágenes seguidas en las que se ha visto (aún sin topic)
        self.parar = threading.Event()
        self.hilo = None
        self.pub_debug = self.create_publisher(Image, '/overhead_camera/image_debug', 1)
        # Para el visor (ver_camara): la imagen y, de cada imagen, calibración, pose de la cámara y detecciones
        self.pub_img = self.create_publisher(Image, '/overhead_camera/image', 1)
        self.pub_estado = self.create_publisher(String, '/overhead_camera/estado', 1)
        self.fps, self.t_img = 0.0, None
        self.t_debug = 0.0
        self.bridge = None
        self.n_img = 0
        self.n_pose = 0
        # Pose de la cámara fija (tablero quieto) y seguimiento de los robots por ventanas
        self.pose_fija = False
        self.pose_acum = []      # [(obj, img)] de los ArUco del tablero mientras se fija la pose
        self.rvec = None
        self.track = {}          # id de robot → (u, v, lado en px, time.monotonic())
        self.t_full = 0.0        # última búsqueda en la imagen entera
        self.tablero_cache = ([], [], [])   # esquinas, ids y medidas del tablero (última imagen entera)
        self.n_roi = 0

        self.create_timer(0.1, self.limpiar)
        self.create_timer(5.0, self.informe)

        fuente = g('source')
        if fuente == 'topic':
            self.create_subscription(Image, g('image_topic'), self.imagen_cb, 1)
        elif fuente in ('usb', 'csi', 'video'):
            self.cap = self.abrir(fuente)
            self.hilo = threading.Thread(target=self.bucle_captura, daemon=True)
            self.hilo.start()
        else:
            raise ValueError(f"source '{fuente}': usb | csi | topic | video")
        self.get_logger().info(f'overhead_camera: fuente {fuente}, {g("dictionary")}, tablero {sorted(self.tablero)}, '
                               f'robots {min(self.robots)}–{max(self.robots)} a {g("robot_marker_height")} m')

    # ───────── Imágenes ─────────
    def abrir(self, fuente):
        g = self.g
        if fuente == 'usb':
            cap = cv2.VideoCapture(int(g('camera_index')), cv2.CAP_V4L2)
            if g('fourcc'):
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*g('fourcc')))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, g('width'))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, g('height'))
            cap.set(cv2.CAP_PROP_FPS, g('fps'))
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        elif fuente == 'csi':
            w, h, f = g('width'), g('height'), g('fps')
            tuberia = (f'nvarguscamerasrc sensor-id={g("sensor_id")} ! video/x-raw(memory:NVMM), width={w}, height={h}, '
                       f'framerate={f}/1 ! nvvidconv flip-method={g("flip_method")} ! video/x-raw, format=BGRx ! '
                       'videoconvert ! video/x-raw, format=BGR ! appsink drop=true max-buffers=1')
            cap = cv2.VideoCapture(tuberia, cv2.CAP_GSTREAMER)
        else:
            cap = cv2.VideoCapture(os.path.expanduser(g('video_path')))
        if not cap.isOpened():
            self.get_logger().error(f'No se puede abrir la cámara ({fuente}, índice {g("camera_index")}). '
                                    'Mirar `v4l2-ctl --list-devices`')
        else:
            self.get_logger().info(f'Cámara abierta: {int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))}×'
                                   f'{int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}')
        return cap

    def bucle_captura(self):
        fuente = self.g('source')
        fallos = 0
        while rclpy.ok() and not self.parar.is_set():
            ok, img = self.cap.read()
            if not ok:
                if fuente == 'video':   # en bucle
                    self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                fallos += 1
                if fallos % 30 == 1:
                    self.get_logger().warn('No llegan imágenes de la cámara: reabriendo')
                    self.cap.release()
                    time.sleep(1.0)
                    self.cap = self.abrir(fuente)
                time.sleep(0.03)
                continue
            fallos = 0
            if self.parar.is_set():
                break
            try:
                self.procesar(img)
            except Exception:
                if self.parar.is_set() or not rclpy.ok():   # ROS ya apagado (Ctrl+C) a mitad de imagen
                    break
                raise
            if fuente == 'video':
                time.sleep(1.0 / max(self.g('fps'), 1))

    def imagen_cb(self, msg):
        if self.bridge is None:
            from cv_bridge import CvBridge
            self.bridge = CvBridge()
        self.procesar(self.bridge.imgmsg_to_cv2(msg, 'bgr8'))

    # ───────── Calibración ─────────
    def cargar_calibracion(self, ruta):
        """(K, D, ancho, alto) del YAML de camera_calibration, o None."""
        ruta = os.path.expanduser(ruta)
        if not ruta:
            return None
        try:
            with open(ruta) as f:
                c = yaml.safe_load(f)
            K = np.array(c['camera_matrix']['data'], float).reshape(3, 3)
            D = np.array(c['distortion_coefficients']['data'], float)
            self.get_logger().info(f'Intrínseca de {ruta}: f = {K[0, 0]:.1f} px')
            return K, D, c.get('image_width'), c.get('image_height')
        except Exception as e:
            self.get_logger().error(f'No se puede leer la calibración {ruta}: {e}. Se estima la focal')
            return None

    def preparar_intrinseca(self, w, h, esquinas, ids):
        """K y D para imágenes de w × h. Devuelve False si todavía no se pueden tener."""
        if self.calib is not None:
            K, D, cw, ch = self.calib
            K = K.copy()
            if cw and ch and (cw, ch) != (w, h):   # misma cámara a otra resolución: se escala
                K[0] *= w / cw
                K[1] *= h / ch
                self.get_logger().warn(f'Calibración de {cw}×{ch} escalada a {w}×{h}', once=True)
            self.K, self.D = K, D
            return True
        # Sin calibración: focal con los ArUco del tablero (una vista, plano inclinado). Hacen falta los 4
        obj = [self.tablero[i] for i in ids if i in self.tablero]
        img = [c for c, i in zip(esquinas, ids) if i in self.tablero]
        f = None
        if len(obj) == len(self.tablero):
            K0 = np.array([[w, 0, (w - 1) / 2], [0, w, (h - 1) / 2], [0, 0, 1]], float)
            banderas = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_ASPECT_RATIO |
                        cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3)
            try:
                rms, K1, _, _, _ = cv2.calibrateCamera([np.vstack(obj).astype(np.float32)],
                                                       [np.vstack(img).astype(np.float32)], (w, h), K0,
                                                       np.zeros(5), flags=banderas)
                if 0.3 * w < K1[0, 0] < 3 * w and rms < 3.0:
                    f = K1[0, 0]
                    self.get_logger().info(f'Sin calibración: focal estimada con el tablero {f:.0f} px '
                                           f'(error {rms:.2f} px). Mejor calibrar la cámara')
            except cv2.error:
                pass
        if f is None:
            if len(obj) < len(self.tablero):
                self.get_logger().warn('Sin calibración: esperando ver los 4 ArUco del tablero para estimar la focal',
                                       throttle_duration_sec=5.0)
                return False
            f = (w / 2) / math.tan(math.radians(self.g('hfov_deg')) / 2)
            self.get_logger().warn(f'Sin calibración ni estimación: focal de hfov_deg = {f:.0f} px')
        self.K = np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1]], float)
        self.D = np.zeros(5)
        return True

    # ───────── Pose de la cámara y marcadores ─────────
    def pose_camara(self, esquinas, ids):
        """solvePnP con los ArUco del tablero vistos. Actualiza R, t, C si sale bien.

        Con fix_camera_pose, las esquinas de pose_frames imágenes se juntan en un solo solvePnP
        (menos ruido) y la pose queda fija: el tablero ya no se vuelve a calcular. Solo se
        comprueba que sigue cuadrando; si no (han movido la cámara), se vuelve a calcular."""
        vistos = [(self.tablero[i], c) for c, i in zip(esquinas, ids) if i in self.tablero]
        if len(vistos) < self.g('min_board_markers'):
            return False
        obj = np.vstack([o for o, _ in vistos])
        img = np.vstack([c for _, c in vistos])
        if self.pose_fija:
            proy, _ = cv2.projectPoints(obj, self.rvec, self.t, self.K, self.D)
            err = float(np.sqrt(np.mean(np.sum((proy.reshape(-1, 2) - img) ** 2, axis=1))))
            if err > self.g('max_reprojection_px'):
                self.get_logger().warn(f'El tablero ya no cuadra con la pose fija ({err:.1f} px): '
                                       '¿se ha movido la cámara? Se vuelve a calcular')
                self.pose_fija, self.pose_acum = False, []
            else:
                return True
        if self.g('fix_camera_pose') and self.R is not None:
            self.pose_acum.append((obj, img))
            if len(self.pose_acum) >= self.g('pose_frames'):
                return self.fijar_pose()
        ok, rvec, tvec = cv2.solvePnP(obj, img, self.K, self.D, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return False
        if self.R is not None:   # afinar desde la última buena
            ok, rvec, tvec = cv2.solvePnP(obj, img, self.K, self.D, rvec, tvec, True, cv2.SOLVEPNP_ITERATIVE)
        proy, _ = cv2.projectPoints(obj, rvec, tvec, self.K, self.D)
        err = float(np.sqrt(np.mean(np.sum((proy.reshape(-1, 2) - img) ** 2, axis=1))))
        R, _ = cv2.Rodrigues(rvec)
        t = tvec.reshape(3)
        C = -R.T @ t
        if err > self.g('max_reprojection_px') or C[2] <= 0:   # mala, o la cámara "debajo" del tablero
            return False
        self.R, self.t, self.C, self.err_px = R, t, C, err
        self.rvec = rvec.reshape(3)
        self.n_pose += 1
        return True

    def fijar_pose(self):
        """Un solvePnP con las esquinas del tablero de las últimas pose_frames imágenes."""
        obj = np.vstack([o for o, _ in self.pose_acum])
        img = np.vstack([c for _, c in self.pose_acum])
        self.pose_acum = []
        ok, rvec, tvec = cv2.solvePnP(obj, img, self.K, self.D, self.rvec.reshape(3, 1).copy(),
                                      self.t.reshape(3, 1).copy(), True, cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return False
        proy, _ = cv2.projectPoints(obj, rvec, tvec, self.K, self.D)
        err = float(np.sqrt(np.mean(np.sum((proy.reshape(-1, 2) - img) ** 2, axis=1))))
        R, _ = cv2.Rodrigues(rvec)
        self.R, self.t, self.rvec, self.err_px = R, tvec.reshape(3), rvec.reshape(3), err
        self.C = -R.T @ self.t
        self.pose_fija = True
        self.get_logger().info(f'Pose de la cámara fijada con {self.g("pose_frames")} imágenes: '
                               f'({self.C[0]:.3f}, {self.C[1]:.3f}, {self.C[2]:.3f}) m, '
                               f'reproyección {err:.2f} px. El tablero ya no se recalcula')
        return True

    def detectar_robots_roi(self, gris):
        """Busca cada robot seguido solo en una ventana alrededor de su última posición."""
        h, w = gris.shape[:2]
        ahora, lim = time.monotonic(), self.g('marker_timeout')
        esquinas, ids = [], []
        for i, (u, v, lado, t) in list(self.track.items()):
            if ahora - t > lim:
                del self.track[i]
                continue
            m = max(60, int(self.g('roi_margin') * lado))
            x0, y0 = max(0, int(u) - m), max(0, int(v) - m)
            x1, y1 = min(w, int(u) + m), min(h, int(v) + m)
            if x1 - x0 < 20 or y1 - y0 < 20:
                continue
            for c, j in zip(*self.detectar(gris[y0:y1, x0:x1])):
                if j == i and j not in ids:
                    esquinas.append(c + np.array([x0, y0], float))
                    ids.append(j)
        return esquinas, ids

    def a_tablero(self, px, z):
        """Píxeles (N×2) → puntos (N×2) del plano z del tablero: rayo de la cámara cortado con el plano."""
        n = cv2.undistortPoints(px.reshape(-1, 1, 2), self.K, self.D).reshape(-1, 2)
        rayos = self.R.T @ np.column_stack([n, np.ones(len(n))]).T   # 3×N, en el marco del tablero
        s = (z - self.C[2]) / rayos[2]
        return (self.C[:, None] + s * rayos)[:2].T

    def medir(self, c, i):
        z = self.g('robot_marker_height') if i in self.robots else 0.0
        q = self.a_tablero(c, z)
        x, y = q.mean(0)
        v = q[1] - q[0]   # lado superior del marcador: su eje x
        u, vv = c.mean(0)
        return {'id': int(i), 'x': round(float(x), 3), 'y': round(float(y), 3),
                'yaw': round(math.atan2(v[1], v[0]), 3), 'u': round(float(u), 1), 'v': round(float(vv), 1)}

    def procesar(self, img):
        self.n_img += 1
        gris = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        ahora = time.monotonic()
        # Imagen entera solo cada full_period (tablero, robots nuevos) o si se pierde un robot;
        # el resto de imágenes, solo las ventanas de los robots: más rápido, menos retraso.
        entera = (not self.g('roi_tracking') or not self.pose_fija or not self.track
                  or ahora - self.t_full >= self.g('full_period'))
        if not entera:
            esquinas, ids = self.detectar_robots_roi(gris)
            if len(ids) < len(self.track):   # alguno no está en su ventana: imagen entera
                entera = True
        if entera:
            esquinas, ids = self.detectar(gris)
            self.t_full = ahora
        else:
            self.n_roi += 1
        h, w = gris.shape[:2]
        if self.K is None and not self.preparar_intrinseca(w, h, esquinas, ids):
            self.depurar(img, esquinas, ids, [])
            return
        if entera:
            self.pose_camara(esquinas, ids)
        medidas = []
        if self.R is None:
            self.get_logger().warn(f'Sin pose de la cámara: hacen falta {self.g("min_board_markers")} ArUco del tablero '
                                   f'{sorted(self.tablero)} a la vista', throttle_duration_sec=5.0)
        else:
            ahora = time.monotonic()
            vistos = set()
            for c, i in zip(esquinas, ids):
                if i in vistos:   # el mismo ID dos veces en la imagen: se publica el primero
                    continue
                vistos.add(i)
                m = self.medir(c, i)
                medidas.append(m)
                with self.cerrojo:
                    if i not in self.pubs:
                        self.rachas[i] = self.rachas.get(i, 0) + 1
                        if self.rachas[i] < self.g('min_detections'):
                            continue
                        del self.rachas[i]
                        self.pubs[i] = self.create_publisher(String, f'{self.g("topic_prefix")}{i}', 10)
                        self.get_logger().info(f'ArUco {i} detectado: {self.g("topic_prefix")}{i}')
                    self.visto[i] = ahora
                    self.pubs[i].publish(String(data=json.dumps(m)))
            for c, i in zip(esquinas, ids):   # ventana de búsqueda de cada robot
                if i in self.robots:
                    lado = float(np.mean(np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1)))
                    u, v = c.mean(0)
                    self.track[i] = (u, v, lado, ahora)
            if entera:
                with self.cerrojo:   # la racha de un ID sin topic se corta si no sale en esta imagen
                    for i in [i for i in self.rachas if i not in vistos]:
                        del self.rachas[i]
        if entera:
            tab = [(c, i, m) for c, i in zip(esquinas, ids) if i not in self.robots
                   for m in [next((m for m in medidas if m['id'] == i), None)]]
            self.tablero_cache = ([c for c, _, _ in tab], [i for _, i, _ in tab],
                                  [m for _, _, m in tab if m is not None])
        else:   # el visor sigue mostrando el tablero de la última imagen entera
            ce, ci, cm = self.tablero_cache
            esquinas, ids, medidas = esquinas + ce, ids + ci, medidas + cm
        self.depurar(img, esquinas, ids, medidas)
        self.publicar_vista(img, esquinas, ids, medidas)

    def publicar_vista(self, img, esquinas, ids, medidas):
        """Imagen (reducida a view_width) y estado para ver_camara; solo si alguien los escucha."""
        ahora = time.monotonic()
        if self.t_img is not None:
            self.fps = 0.9 * self.fps + 0.1 / max(ahora - self.t_img, 1e-3)
        self.t_img = ahora
        if self.pub_img.get_subscription_count() == 0 and self.pub_estado.get_subscription_count() == 0:
            return
        if self.bridge is None:
            from cv_bridge import CvBridge
            self.bridge = CvBridge()
        h, w = img.shape[:2]
        e = min(1.0, self.g('view_width') / w) if self.g('view_width') > 0 else 1.0
        vista = cv2.resize(img, (round(w * e), round(h * e)), interpolation=cv2.INTER_AREA) if e < 1.0 else img
        msg = self.bridge.cv2_to_imgmsg(vista, 'bgr8' if vista.ndim == 3 else 'mono8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'overhead_camera'
        med = {m['id']: m for m in medidas}
        with self.cerrojo:
            publicados = set(self.pubs)
        det = []
        for c, i in zip(esquinas, ids):
            d = {'id': int(i), 'esquinas': (c * e).round(1).tolist(), 'topic': i in publicados}
            if i in med:
                d.update(med[i], z=self.g('robot_marker_height') if i in self.robots else 0.0)
            det.append(d)
        K = None
        if self.K is not None:
            K = self.K.copy()
            K[:2] *= e
        estado = {
            'stamp': [msg.header.stamp.sec, msg.header.stamp.nanosec], 'ancho': vista.shape[1], 'alto': vista.shape[0],
            'K': None if K is None else K.flatten().tolist(), 'D': None if self.D is None else self.D.tolist(),
            'rvec': None if self.R is None else cv2.Rodrigues(self.R)[0].flatten().tolist(),
            'tvec': None if self.t is None else self.t.tolist(),
            'camara': None if self.C is None else [round(float(v), 3) for v in self.C],
            'err_px': None if math.isnan(self.err_px) else round(self.err_px, 2), 'fps': round(self.fps, 1),
            'fuente': self.g('source'), 'calibrada': self.calib is not None,
            'tablero': {str(i): [float(x), float(y)] for i, x, y in zip(self.g('board_ids'), self.g('board_x'), self.g('board_y'))},
            'lado_tablero': self.g('board_marker_size'), 'robots': sorted(self.robots),
            'altura_robot': self.g('robot_marker_height'), 'detecciones': det}
        self.pub_img.publish(msg)
        self.pub_estado.publish(String(data=json.dumps(estado)))

    def cerrar(self):
        """Para el hilo de captura y suelta la cámara antes de cerrar ROS (si no, GStreamer aborta)."""
        # Con ros2 launch, Ctrl+C llega dos veces (terminal y launch): el segundo no puede cortar el cierre
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        self.parar.set()
        if self.hilo is not None:
            fin = time.monotonic() + 3.0
            while self.hilo.is_alive() and time.monotonic() < fin:
                try:
                    self.hilo.join(timeout=0.1)
                except KeyboardInterrupt:
                    pass
            self.cap.release()
        if self.g('show'):
            cv2.destroyAllWindows()

    def limpiar(self):
        """Destruye el publisher (y con él el topic) de los ArUco que llevan marker_timeout s sin verse."""
        ahora, limite = time.monotonic(), self.g('marker_timeout')
        with self.cerrojo:
            for i in [i for i, t in self.visto.items() if ahora - t > limite]:
                self.destroy_publisher(self.pubs.pop(i))
                del self.visto[i]
                self.get_logger().info(f'ArUco {i} perdido: {self.g("topic_prefix")}{i} eliminado')

    # ───────── Depuración ─────────
    def depurar(self, img, esquinas, ids, medidas):
        quiere_topic = self.g('debug_image') and self.pub_debug.get_subscription_count() > 0
        if not (quiere_topic or self.g('show')):
            return
        ahora = time.monotonic()
        if ahora - self.t_debug < 1.0 / max(self.g('debug_hz'), 0.1):
            return
        self.t_debug = ahora
        out = img.copy() if img.ndim == 3 else cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        if ids:
            cv2.aruco.drawDetectedMarkers(out, [c.reshape(1, 4, 2).astype(np.float32) for c in esquinas],
                                          np.array(ids).reshape(-1, 1))
        for m in medidas:
            color = (0, 200, 255) if m['id'] in self.robots else (0, 255, 0)
            cv2.putText(out, f'{m["id"]}: ({m["x"]:.3f}, {m["y"]:.3f}) {math.degrees(m["yaw"]):.0f} deg',
                        (int(m['u']) + 15, int(m['v']) + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        estado = 'SIN POSE DE CAMARA' if self.R is None else f'reproyeccion {self.err_px:.2f} px'
        cv2.putText(out, estado, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255) if self.R is None else (0, 255, 0), 2)
        if quiere_topic:
            if self.bridge is None:
                from cv_bridge import CvBridge
                self.bridge = CvBridge()
            self.pub_debug.publish(self.bridge.cv2_to_imgmsg(out, 'bgr8'))
        if self.g('show'):
            cv2.imshow('overhead_camera', out)
            cv2.waitKey(1)

    def informe(self):
        with self.cerrojo:
            activos = sorted(self.pubs)
        cam = ('sin pose' if self.C is None else
               f'cámara en ({self.C[0]:.2f}, {self.C[1]:.2f}, {self.C[2]:.2f}) m, reproyección {self.err_px:.2f} px')
        self.get_logger().info(f'{self.n_img / 5:.1f} img/s ({self.n_roi / 5:.1f} solo con ventanas) · '
                               f'{"pose fija" if self.pose_fija else f"pose con el tablero en {self.n_pose}"} · '
                               f'{cam} · ArUco publicados: {activos}')
        self.n_img = self.n_pose = self.n_roi = 0


def main():
    rclpy.init()
    nodo = OverheadCamera()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.cerrar()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
