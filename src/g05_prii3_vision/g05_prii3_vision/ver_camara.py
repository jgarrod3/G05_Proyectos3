#!/usr/bin/env python3
"""
ver_camara — ventana con lo que ve la cámara cenital y lo que publica overhead_camera (como el visor de la torre).

  ┌───────────────────────────────┬──────────────┐
  │                               │ ArUco        │   imagen 960×540: por defecto corregida (sin la distorsión de
  │           CÁMARA              │ publicados   │   la lente) y con el zoom justo para el tablero, con el tablero
  │                               │ (id, x, y,   │   dibujado encima (bordes, rejilla de 0,5 m, ArUco 20–23) y cada
  ├───────────────────────────────┤  yaw)        │   ArUco detectado: contorno, flecha de su yaw y (x, y)
  │ cámara  |  calibración  |  fps    │              │
  └───────────────────────────────┴──────────────┘

Lee /overhead_camera/image y /overhead_camera/estado (los publica overhead_camera solo si alguien los escucha).
Colores: tablero en verde, robots (51–59) en naranja, otros en cian; en gris, detectado pero aún sin topic.
Teclas: r = corregida / en bruto, m = tablero sí/no, c = solo la cámara (toda la ventana),
        f = foto (~/.ros/g05_prii3/foto_<fecha>.png), q / Esc = salir.
Sale con código 0 al cerrarlo (q, Esc o la X): el launch lo usa para pararlo todo.
"""
import json
import math
import os
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

VENTANA = (1280, 720)
CAMARA = (960, 540)              # zona de la imagen, arriba a la izquierda
COL_X = CAMARA[0]                # columna derecha: 320 de ancho
NOMBRE = 'overhead_camera'
DIR_FOTOS = os.path.expanduser('~/.ros/g05_prii3')
VERDE, NARANJA, CIAN, GRIS, ROJO, AMARILLO, BLANCO = ((0, 220, 0), (0, 150, 255), (255, 220, 0), (150, 150, 150),
                                                      (0, 0, 255), (0, 220, 255), (235, 235, 235))
FONDO, TARJETA = (22, 17, 15), (40, 32, 29)
FUENTE = cv2.FONT_HERSHEY_SIMPLEX


def texto(img, t, xy, escala=0.55, color=BLANCO, grosor=1, sombra=False):
    if sombra:
        cv2.putText(img, t, xy, FUENTE, escala, (0, 0, 0), grosor + 3, cv2.LINE_AA)
    cv2.putText(img, t, xy, FUENTE, escala, color, grosor, cv2.LINE_AA)


class Visor(Node):
    def __init__(self):
        super().__init__('ver_camara')
        self.bridge = CvBridge()
        self.img = None           # (imagen BGR, n)
        self.estado = None        # último /overhead_camera/estado (dict) y hora de llegada
        self.t_estado = 0.0
        self.n_img = 0
        self.mapa = None          # (clave, mapa de remap, Kc) de la imagen corregida
        self.fps, self.t_pintada = 0.0, time.time()
        self.create_subscription(Image, '/overhead_camera/image', self.cb_img, 1)
        self.create_subscription(String, '/overhead_camera/estado', self.cb_estado, 1)

    def cb_img(self, m):
        self.img = self.bridge.imgmsg_to_cv2(m, 'bgr8')
        self.n_img += 1

    def cb_estado(self, m):
        try:
            self.estado, self.t_estado = json.loads(m.data), time.time()
        except ValueError:
            pass

    # ───────── Geometría ─────────
    def calibrada(self):
        e = self.estado
        return e is not None and e.get('K') and e.get('rvec') and e.get('tvec')

    def preparar_mapa(self, forma):
        """Imagen corregida: K nueva sin distorsión con el zoom justo para el tablero (como ver_camara de la torre).
        Se rehace solo si cambia la calibración o la cámara se mueve."""
        e = self.estado
        K, D = np.array(e['K'], float).reshape(3, 3), np.array(e['D'], float)
        rvec, t = np.array(e['rvec'], float), np.array(e['tvec'], float)
        clave = (tuple(np.round(K.flatten(), 1)), tuple(np.round(D, 4)), tuple(np.round(t, 2)), forma)
        if self.mapa is not None and self.mapa[0] == clave:
            return
        R, _ = cv2.Rodrigues(rvec)
        esq = np.array([[x, y, 0.0] for x in (-0.05, 3.05) for y in (-0.05, 2.05)])
        cam = esq @ R.T + t
        n = cam[:, :2] / cam[:, 2:]
        W, H = CAMARA
        margen = 15
        f = min((W - 2 * margen) / np.ptp(n[:, 0]), (H - 2 * margen) / np.ptp(n[:, 1]))
        Kc = np.array([[f, 0, W / 2 - f * (n[:, 0].max() + n[:, 0].min()) / 2],
                       [0, f, H / 2 - f * (n[:, 1].max() + n[:, 1].min()) / 2], [0, 0, 1]])
        self.mapa = (clave, cv2.initUndistortRectifyMap(K, D, None, Kc, (W, H), cv2.CV_16SC2), Kc)

    def vista(self, corr):
        """(imagen a CAMARA, función píxeles de la imagen publicada → pantalla, K y D para proyectar en pantalla)."""
        img = self.img
        h, w = img.shape[:2]
        e = self.estado if self.calibrada() else None
        if corr and e is not None:
            self.preparar_mapa((w, h))
            _, (m1, m2), Kc = self.mapa
            K, D = np.array(e['K'], float).reshape(3, 3), np.array(e['D'], float)
            a_pant = lambda px: cv2.undistortPoints(np.asarray(px, np.float64).reshape(-1, 1, 2), K, D, P=Kc).reshape(-1, 2)
            return cv2.remap(img, m1, m2, cv2.INTER_LINEAR), a_pant, Kc, np.zeros(5)
        sx, sy = CAMARA[0] / w, CAMARA[1] / h
        a_pant = lambda px: np.asarray(px, np.float64).reshape(-1, 2) * [sx, sy]
        if e is None:
            return cv2.resize(img, CAMARA, interpolation=cv2.INTER_AREA), a_pant, None, None
        K = np.array(e['K'], float).reshape(3, 3)
        K[0] *= sx
        K[1] *= sy
        return cv2.resize(img, CAMARA, interpolation=cv2.INTER_AREA), a_pant, K, np.array(e['D'], float)

    def proyectar(self, pts, K, D):
        e = self.estado
        return cv2.projectPoints(np.asarray(pts, float).reshape(-1, 3), np.array(e['rvec'], float),
                                 np.array(e['tvec'], float), K, D)[0].reshape(-1, 2)

    # ───────── Dibujo ─────────
    def tablero(self, vis, K, D):
        """Bordes (3 × 2 m), rejilla de 0,5 m y los ArUco del tablero donde deberían estar. Cada línea en tramos,
        para que en bruto siga la curva de la lente."""
        capa = vis.copy()
        linea = lambda a, b, color, g: cv2.polylines(
            capa, [np.int32(self.proyectar(np.linspace(a, b, 30), K, D))], False, color, g, cv2.LINE_AA)
        for x in np.arange(0.5, 3.0, 0.5):
            linea([x, 0, 0], [x, 2, 0], (90, 160, 90), 1)
        for y in np.arange(0.5, 2.0, 0.5):
            linea([0, y, 0], [3, y, 0], (90, 160, 90), 1)
        for a, b in (([0, 0, 0], [3, 0, 0]), ([3, 0, 0], [3, 2, 0]), ([3, 2, 0], [0, 2, 0]), ([0, 2, 0], [0, 0, 0])):
            linea(a, b, VERDE, 2)
        m = self.estado['lado_tablero'] / 2
        for i, (x, y) in self.estado['tablero'].items():
            q = self.proyectar([[x - m, y + m, 0], [x + m, y + m, 0], [x + m, y - m, 0], [x - m, y - m, 0]], K, D)
            cv2.polylines(capa, [np.int32(q)], True, (0, 120, 0), 1, cv2.LINE_AA)
        # Ejes del marco del tablero, en el origen
        o, ex, ey = self.proyectar([[0, 0, 0], [0.3, 0, 0], [0, 0.3, 0]], K, D)
        cv2.arrowedLine(capa, tuple(np.int32(o)), tuple(np.int32(ex)), ROJO, 2, tipLength=0.2)
        cv2.arrowedLine(capa, tuple(np.int32(o)), tuple(np.int32(ey)), VERDE, 2, tipLength=0.2)
        texto(capa, 'x', tuple(np.int32(ex) + [4, 4]), 0.5, ROJO, 1, True)
        texto(capa, 'y', tuple(np.int32(ey) + [4, 4]), 0.5, VERDE, 1, True)
        cv2.addWeighted(capa, 0.7, vis, 0.3, 0, vis)

    def marcadores(self, vis, a_pant, K, D):
        e = self.estado
        robots = set(e['robots'])
        for d in e['detecciones']:
            i = d['id']
            color = (VERDE if str(i) in e['tablero'] else NARANJA if i in robots else CIAN) if d['topic'] else GRIS
            q = a_pant(d['esquinas'])
            cv2.polylines(vis, [np.int32(q)], True, color, 2, cv2.LINE_AA)
            cv2.circle(vis, tuple(np.int32(q[0])), 3, ROJO, -1)   # esquina 0 (sup-izq del marcador)
            c = q.mean(0)
            if 'x' in d and K is not None:
                x, y, yaw, z = d['x'], d['y'], d['yaw'], d['z']
                a, b = self.proyectar([[x, y, z], [x + 0.12 * math.cos(yaw), y + 0.12 * math.sin(yaw), z]], K, D)
                cv2.arrowedLine(vis, tuple(np.int32(a)), tuple(np.int32(b)), color, 2, cv2.LINE_AA, tipLength=0.3)
                etiqueta = f'{i}  ({x:.3f}, {y:.3f})  {int(round(math.degrees(yaw)))} deg'
            else:
                etiqueta = str(i)
            texto(vis, etiqueta, (int(c[0]) + 14, int(c[1]) - 12), 0.5, color, 1, True)

    def panel(self, ventana, ahora, corr, con_mesa):
        e = self.estado
        vivo = e is not None and ahora - self.t_estado < 1.0
        # Columna derecha: ArUco con topic
        cv2.rectangle(ventana, (COL_X + 8, 8), (VENTANA[0] - 8, VENTANA[1] - 8), TARJETA, -1)
        texto(ventana, 'ArUco publicados', (COL_X + 20, 36), 0.65, BLANCO, 2)
        texto(ventana, '/overhead_camera/aruco_<ID>', (COL_X + 20, 58), 0.45, GRIS)
        y = 90
        dets = sorted((d for d in e['detecciones'] if d['topic'] and 'x' in d), key=lambda d: d['id']) if vivo else []
        robots = set(e['robots']) if e else set()
        if not dets:
            texto(ventana, 'ninguno', (COL_X + 20, y), 0.5, GRIS)
        for d in dets:
            if y > VENTANA[1] - 40:
                break
            color = VERDE if str(d['id']) in e['tablero'] else NARANJA if d['id'] in robots else CIAN
            texto(ventana, f'aruco_{d["id"]}', (COL_X + 20, y), 0.6, color, 2)
            texto(ventana, f'x {d["x"]:.3f}  y {d["y"]:.3f}  yaw {d["yaw"]:+.2f}', (COL_X + 20, y + 22), 0.48, BLANCO)
            texto(ventana, f'u {d["u"]:.0f}  v {d["v"]:.0f} px', (COL_X + 20, y + 42), 0.45, GRIS)
            y += 62
        # Franja de abajo: cámara, calibración, fps y teclas
        cv2.rectangle(ventana, (8, CAMARA[1] + 8), (COL_X - 8, VENTANA[1] - 8), TARJETA, -1)
        x0, y0 = 22, CAMARA[1] + 40
        if not vivo:
            texto(ventana, 'Esperando a overhead_camera...', (x0, y0), 0.7, AMARILLO, 2)
        else:
            if e.get('camara'):
                cx, cy, cz = e['camara']
                texto(ventana, f'Camara en ({cx:.2f}, {cy:.2f}, {cz:.2f}) m   reproyeccion {e["err_px"]:.2f} px',
                      (x0, y0), 0.6, VERDE, 2)
            else:
                texto(ventana, 'SIN POSE DE CAMARA: faltan ArUco del tablero (20-23) a la vista', (x0, y0), 0.6, ROJO, 2)
            cal = 'calibrada' if e['calibrada'] else 'sin calibrar (focal estimada)'
            texto(ventana, f'Fuente {e["fuente"]}  |  {cal}  |  marcador de robot a {e["altura_robot"]:.2f} m',
                  (x0, y0 + 32), 0.5, BLANCO)
            n = len(e['detecciones'])
            texto(ventana, f'{n} ArUco en la imagen  |  deteccion {e["fps"]:.0f} fps  |  visor {self.fps:.0f} fps',
                  (x0, y0 + 60), 0.5, BLANCO)
        modo = 'corregida' if corr else 'en bruto'
        texto(ventana, f'r: {modo}   m: tablero {"si" if con_mesa else "no"}   c: solo camara   f: foto   q: salir',
              (x0, VENTANA[1] - 26), 0.5, GRIS)

    def pintar(self, corr, con_mesa, con_panel):
        ahora = time.time()
        self.fps = 0.9 * self.fps + 0.1 / max(ahora - self.t_pintada, 1e-3)
        self.t_pintada = ahora
        vis, a_pant, K, D = self.vista(corr)
        vivo = self.estado is not None and ahora - self.t_estado < 1.0
        if self.calibrada() and K is not None:
            if con_mesa:
                self.tablero(vis, K, D)
        if vivo:
            self.marcadores(vis, a_pant, K if self.calibrada() else None, D)
        if not con_panel:
            return cv2.resize(vis, VENTANA, interpolation=cv2.INTER_LINEAR)
        ventana = np.full((VENTANA[1], VENTANA[0], 3), FONDO, np.uint8)
        ventana[:CAMARA[1], :CAMARA[0]] = vis
        self.panel(ventana, ahora, corr and self.calibrada(), con_mesa)
        return ventana


def main():
    rclpy.init()
    v = Visor()
    try:
        cv2.namedWindow(NOMBRE, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(NOMBRE, *VENTANA)
    except cv2.error as e:
        v.get_logger().error(f'No se puede abrir la ventana (¿sin pantalla? DISPLAY={os.environ.get("DISPLAY")}): {e}')
        v.destroy_node()
        rclpy.try_shutdown()
        sys.exit(2)   # ≠ 0: el launch no lo toma por «cerrado con q» y sigue publicando
    corr, con_mesa, con_panel = True, True, True
    pintada = -1
    espera = np.full((VENTANA[1], VENTANA[0], 3), FONDO, np.uint8)
    texto(espera, 'Esperando la imagen de overhead_camera...', (60, 360), 1.0, AMARILLO, 2)
    cv2.imshow(NOMBRE, espera)
    try:
        while rclpy.ok():
            rclpy.spin_once(v, timeout_sec=0.01)
            if v.img is not None and v.n_img != pintada:
                pintada = v.n_img
                cv2.imshow(NOMBRE, v.pintar(corr, con_mesa, con_panel))
            k = cv2.waitKey(1) & 0xFF
            # Con OpenCV + GTK la propiedad da -1 mientras está abierta: solo < 0,5 y ≥ 0 es ventana cerrada con la X
            if k in (ord('q'), 27) or 0 <= cv2.getWindowProperty(NOMBRE, cv2.WND_PROP_VISIBLE) < 0.5:
                break
            if k == ord('r'):
                corr = not corr
            elif k == ord('m'):
                con_mesa = not con_mesa
            elif k == ord('c'):
                con_panel = not con_panel
            elif k == ord('f') and v.img is not None:
                os.makedirs(DIR_FOTOS, exist_ok=True)
                ruta = os.path.join(DIR_FOTOS, time.strftime('foto_%Y%m%d_%H%M%S.png'))
                cv2.imwrite(ruta, v.img)
                v.get_logger().info(f'Foto: {ruta}')
    except KeyboardInterrupt:
        pass
    signal.signal(signal.SIGINT, signal.SIG_IGN)   # con ros2 launch, Ctrl+C llega dos veces: no cortar el cierre
    cv2.destroyAllWindows()
    try:   # con Ctrl+C, ROS ya puede estar apagado
        v.destroy_node()
    except Exception:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
