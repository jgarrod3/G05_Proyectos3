# PBI 4.3 - Navegación guiada por visión en el tablero Eurobot.
# Desde el centro, lleva el robot uno detrás de otro a los cuatro ArUco del tablero y lo
# devuelve al centro usando SOLO lo que publica la cámara cenital (PBI 4.1):
#   /overhead_camera/aruco_<robot_id>  pose del robot (su ArUco, encima del robot)
#   /overhead_camera/aruco_20..23      posición de cada objetivo
# El centro del tablero es el punto medio de los cuatro ArUco fijos. No se usan ni la
# odometría ni el mapa: el control (girar hacia el objetivo y avanzar corrigiendo el rumbo)
# se cierra con la pose que da la cámara, y se publica directamente en cmd_vel.
# Versión de simulación (la del JetBot real está en g05_prii3_eurobot).
#
# El ArUco puede estar pegado girado y desplazado respecto al robot. Esa relación se da con
# robot_yaw_offset y marker_offset(_y), o se mide sola al arrancar (auto_calibrate:=true):
#   1. Avanza cal_distance en línea recta y vuelve. El ArUco se desplaza hacia el frente del
#      robot: esa dirección menos el yaw del ArUco es robot_yaw_offset.
#   2. Gira una vuelta sobre sí mismo. El ArUco describe un círculo alrededor del centro de
#      giro del robot; ajustándolo por mínimos cuadrados sale su desplazamiento (adelante y
#      a un lado) respecto a ese centro.
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

BOARD_IDS = [20, 21, 22, 23]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def homografia(src, dst):
    """Homografía (3x3) que lleva los 4 puntos src (píxeles) a dst (m en el suelo)."""
    a, b = [], []
    for (u, v), (x, y) in zip(src, dst):
        a.append([u, v, 1, 0, 0, 0, -u * x, -v * x])
        a.append([0, 0, 0, u, v, 1, -u * y, -v * y])
        b += [x, y]
    h = np.linalg.solve(np.array(a, float), np.array(b, float))
    return np.append(h, 1.0).reshape(3, 3)


def aplicar(H, u, v):
    p = H @ np.array([u, v, 1.0])
    return p[0] / p[2], p[1] / p[2]


def clamp(x, lim):
    return max(-lim, min(lim, x))


class VisionTour(Node):

    def __init__(self):
        super().__init__('vision_tour')
        self.declare_parameter('robot_id', 51)
        self.declare_parameter('tour', [22, 20, 21, 23])
        # Orientación del robot = yaw del ArUco + robot_yaw_offset (depende de cómo esté
        # pegado el marcador). En el TurtleBot3 simulado el eje x del ArUco apunta hacia
        # atrás: pi.
        self.declare_parameter('robot_yaw_offset', math.pi)
        # Posición (m) del ArUco respecto al centro de giro del robot, en ejes del robot:
        # marker_offset hacia delante (+) / atrás (-), marker_offset_y hacia la izquierda (+).
        self.declare_parameter('marker_offset', -0.05)
        self.declare_parameter('marker_offset_y', 0.0)
        # Autocalibración al arrancar (ver arriba); sustituye a los tres parámetros anteriores
        self.declare_parameter('auto_calibrate', False)
        self.declare_parameter('cal_distance', 0.15)         # m que avanza (y luego vuelve)
        self.declare_parameter('cal_speed', 0.10)            # m/s
        self.declare_parameter('cal_angular', 0.8)           # rad/s en la vuelta
        # Precisión en cada objetivo: se para al entrar en goal_tolerance (o al pasar por el
        # punto más cercano), espera settle_time quieto, promedia settle_samples lecturas y, si
        # el error real supera final_tolerance, corrige (hasta max_corrections veces).
        self.declare_parameter('goal_tolerance', 0.02)       # m
        self.declare_parameter('final_tolerance', 0.03)      # m, medido con el robot quieto
        self.declare_parameter('approach_distance', 0.10)    # m: últimos cm a min_linear
        self.declare_parameter('settle_time', 0.6)           # s
        self.declare_parameter('settle_samples', 5)
        self.declare_parameter('max_corrections', 2)
        self.declare_parameter('max_linear', 0.18)           # m/s
        self.declare_parameter('min_linear', 0.03)           # m/s (zona muerta motores)
        self.declare_parameter('max_angular', 1.0)           # rad/s
        self.declare_parameter('min_angular', 0.0)           # rad/s al girar sobre sí mismo
        #                                                      (zona muerta motores)
        self.declare_parameter('k_linear', 0.8)
        self.declare_parameter('k_angular', 2.0)
        self.declare_parameter('turn_in_place', 0.35)        # rad: más error -> solo gira
        self.declare_parameter('pose_timeout', 0.5)          # s sin ver el robot -> parar
        self.declare_parameter('pause', 1.0)                 # s parado en cada ArUco
        self.declare_parameter('cmd_vel_topic', 'cmd_vel')   # relativo: /<namespace>/cmd_vel
        # Los ArUco del tablero no se mueven: su posición es la media de sus primeras
        # board_samples lecturas y después se deja de escuchar su topic
        self.declare_parameter('board_samples', 10)
        # Paralaje: la cámara sitúa el ArUco del robot cortando su rayo a la altura
        # camera_marker_height (la que tenga configurada, 0.45 m por defecto en la torre). Si
        # el ArUco del robot está a otra altura (marker_height, medida a mano), su posición
        # sale desplazada. vision_tour la corrige: con los píxeles de los ArUco del tablero
        # sabe dónde cae en el suelo el píxel del robot; la recta suelo -> punto publicado es
        # el rayo, y se corta a marker_height. marker_height < 0: sin corrección.
        self.declare_parameter('camera_marker_height', 0.45)  # m
        self.declare_parameter('marker_height', -1.0)         # m

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.robot_id = int(p('robot_id'))
        self.tour = [int(i) for i in p('tour')]
        self.yaw_offset = float(p('robot_yaw_offset'))
        self.off = (float(p('marker_offset')), float(p('marker_offset_y')))
        self.auto_cal = bool(p('auto_calibrate'))
        self.cal_dist = float(p('cal_distance'))
        self.cal_v = float(p('cal_speed'))
        self.cal_w = float(p('cal_angular'))
        self.tol = float(p('goal_tolerance'))
        self.tol_final = float(p('final_tolerance'))
        self.approach = float(p('approach_distance'))
        self.settle_time = float(p('settle_time'))
        self.settle_n = int(p('settle_samples'))
        self.max_corr = int(p('max_corrections'))
        self.v_max, self.v_min = float(p('max_linear')), float(p('min_linear'))
        self.w_max, self.w_min = float(p('max_angular')), float(p('min_angular'))
        self.kv, self.kw = float(p('k_linear')), float(p('k_angular'))
        self.turn_th = float(p('turn_in_place'))
        self.pose_timeout = float(p('pose_timeout'))
        self.pause = float(p('pause'))
        self.board_n = int(p('board_samples'))
        self.h_cam = float(p('camera_marker_height'))
        self.h_real = float(p('marker_height'))
        self.corregir = self.h_real >= 0.0 and abs(self.h_real - self.h_cam) > 1e-3

        self.raw = None            # ArUco del robot: (x, y, yaw, instante)
        self.markers = {}          # id -> (x, y) fijo de cada ArUco del tablero
        self.lecturas = {}         # id -> [(x, y, u, v)] hasta tener board_samples
        self.pixeles = {}          # id -> (u, v) fijo de cada ArUco del tablero
        self.H = None              # homografía píxel -> suelo (z = 0)
        self.raw_cam = None        # última posición del robot tal cual la publica la cámara
        self.subs = {i: self.create_subscription(String, f'/overhead_camera/aruco_{i}',
                                                 lambda m, i=i: self.marker_cb(i, m), 10)
                     for i in set(BOARD_IDS + self.tour)}
        self.create_subscription(String, f'/overhead_camera/aruco_{self.robot_id}',
                                 self.robot_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, p('cmd_vel_topic'), 10)

        self.goals = [('ArUco %d' % i, i) for i in self.tour] + [('centro', 'center')]
        self.k = 0
        # wait | cal_fwd | cal_back | cal_rot | cal_settle | go | settle | pause | done
        self.state = 'wait'
        self.t_state = self.now()
        self.cal = {}              # datos de la autocalibración
        self.best = math.inf       # distancia mínima al objetivo en este intento
        self.corr = 0              # correcciones hechas en este objetivo
        self.samples = []          # poses con el robot quieto (estado settle)
        self.results = []          # (nombre, ok, error en m)
        self.create_timer(0.05, self.step)
        self.get_logger().info(f'Robot: ArUco {self.robot_id}. Recorrido: {self.tour} + centro'
                               + ('. Autocalibración al arrancar' if self.auto_cal else ''))

    # -------------------------------------------------------------------- entradas
    def marker_cb(self, i, msg):
        d = json.loads(msg.data)
        if 'x' not in d or i in self.markers:
            return
        lec = self.lecturas.setdefault(i, [])
        lec.append((d['x'], d['y'], d.get('u'), d.get('v')))
        if len(lec) >= self.board_n:
            x = sum(q[0] for q in lec) / len(lec)
            y = sum(q[1] for q in lec) / len(lec)
            self.markers[i] = (x, y)
            if all(q[2] is not None for q in lec):
                self.pixeles[i] = (sum(q[2] for q in lec) / len(lec),
                                   sum(q[3] for q in lec) / len(lec))
            self.destroy_subscription(self.subs.pop(i))
            self.get_logger().info(f'ArUco {i} fijado en ({x:.3f}, {y:.3f}) m con {len(lec)} '
                                   'lecturas; ya no se lee más')
            if self.corregir and self.H is None and all(j in self.pixeles for j in BOARD_IDS):
                self.H = homografia([self.pixeles[j] for j in BOARD_IDS],
                                    [self.markers[j] for j in BOARD_IDS])
                self.get_logger().info(
                    f'Corrección de altura: la cámara pone el ArUco del robot a '
                    f'{self.h_cam:.2f} m y está a {self.h_real:.2f} m')

    def robot_cb(self, msg):
        d = json.loads(msg.data)
        if 'x' in d:
            x, y = d['x'], d['y']
            self.raw_cam = (x, y)
            if self.corregir:
                if self.H is None or 'u' not in d:
                    return             # hasta tener el tablero no se puede corregir
                x0, y0 = aplicar(self.H, d['u'], d['v'])   # donde el rayo toca el suelo
                f = self.h_real / self.h_cam
                x, y = x0 + (x - x0) * f, y0 + (y - y0) * f
            self.raw = (x, y, d['yaw'], self.now())
            if self.state == 'cal_rot':
                self.cal['rot'].append(self.raw[:3])
            elif self.state == 'settle' and self.now() - self.t_state >= self.settle_time:
                self.samples.append(self.robot_pose()[:2])

    def robot_pose(self):
        """(x, y, yaw) del centro de giro del robot a partir de su ArUco."""
        mx, my, myaw, _ = self.raw
        h = wrap(myaw + self.yaw_offset)
        c, s = math.cos(h), math.sin(h)
        dx, dy = self.off
        return mx - (c * dx - s * dy), my - (s * dx + c * dy), h

    def target(self, key):
        if key == 'center':
            if not all(i in self.markers for i in BOARD_IDS):
                return None
            return (sum(self.markers[i][0] for i in BOARD_IDS) / 4.0,
                    sum(self.markers[i][1] for i in BOARD_IDS) / 4.0)
        return self.markers.get(key)

    # ------------------------------------------------------------ autocalibración
    def cal_step(self, now):
        """Maniobras de la autocalibración. Devuelve True mientras no haya terminado."""
        t = now - self.t_state
        cmd = Twist()
        st = self.state
        if st == 'cal_fwd':
            if t < self.cal_dist / self.cal_v:
                cmd.linear.x = self.cal_v
            else:
                self.set_state('cal_settle', then='after_fwd')
        elif st == 'cal_back':
            if t < self.cal_dist / self.cal_v:
                cmd.linear.x = -self.cal_v
            else:
                self.set_state('cal_settle', then='rot')
        elif st == 'cal_rot':
            if t < 2.0 * math.pi / self.cal_w * 1.05:
                cmd.angular.z = self.cal_w
            else:
                self.set_state('cal_settle', then='after_rot')
        elif st == 'cal_settle':
            # Parado un momento para que la cámara dé una lectura con el robot quieto
            if t >= 0.8 and self.raw is not None and self.raw[3] > self.t_state + 0.3:
                nxt = self.cal['then']
                if nxt == 'after_fwd':
                    if not self.cal_heading():
                        return self.cal_done(ok=False)
                    self.set_state('cal_back')
                elif nxt == 'rot':
                    self.cal['rot'] = []
                    self.set_state('cal_rot')
                else:
                    return self.cal_done(ok=self.cal_center())
        self.cmd_pub.publish(cmd)
        return True

    def cal_heading(self):
        x0, y0, a0 = self.cal['start']
        x1, y1, a1, _ = self.raw
        d = math.hypot(x1 - x0, y1 - y0)
        if d < 0.4 * self.cal_dist:
            self.get_logger().error(f'Autocalibración: el ArUco solo se ha movido {d * 100:.1f} cm '
                                    'al avanzar (¿el robot no se mueve? ¿cmd_vel equivocado?)')
            return False
        chord = math.atan2(y1 - y0, x1 - x0)
        # Si el robot se ha torcido un poco, la cuerda va a mitad de giro: media de yaws
        mean_yaw = math.atan2(math.sin(a0) + math.sin(a1), math.cos(a0) + math.cos(a1))
        self.yaw_offset = wrap(chord - mean_yaw)
        self.get_logger().info(f'Autocalibración: avanzó {d * 100:.1f} cm; el frente del robot '
                               f'está a {math.degrees(self.yaw_offset):.0f} grados del eje x '
                               'del ArUco')
        return True

    def cal_center(self):
        """Ajuste del círculo de la vuelta: m_i = c + R(h_i) (dx, dy), con c, dx, dy fijos."""
        s = self.cal.get('rot', [])
        if len(s) < 10:
            self.get_logger().error(f'Autocalibración: solo {len(s)} lecturas en la vuelta')
            return False
        h = np.unwrap([a for _, _, a in s])
        if h.max() - h.min() < math.pi:
            self.get_logger().error('Autocalibración: el robot no ha girado lo suficiente '
                                    f'({math.degrees(h.max() - h.min()):.0f} grados)')
            return False
        A, b = [], []
        for (mx, my, a) in s:
            c, sn = math.cos(a + self.yaw_offset), math.sin(a + self.yaw_offset)
            A += [[1, 0, c, -sn], [0, 1, sn, c]]
            b += [mx, my]
        sol, res, _, _ = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)
        dx, dy = float(sol[2]), float(sol[3])
        rms = math.sqrt(float(res[0]) / len(b)) if len(res) else 0.0
        if math.hypot(dx, dy) > 0.25:
            self.get_logger().error(f'Autocalibración: desplazamiento del ArUco absurdo '
                                    f'({dx:.2f}, {dy:.2f}) m')
            return False
        self.off = (dx, dy)
        self.get_logger().info(f'Autocalibración: ArUco a {dx * 100:+.1f} cm hacia delante y '
                               f'{dy * 100:+.1f} cm a la izquierda del centro de giro '
                               f'(ajuste {rms * 100:.1f} cm, {len(s)} lecturas)')
        return True

    def cal_done(self, ok):
        self.stop()
        dx, dy = self.off
        if ok:
            self.get_logger().info(
                'Autocalibración terminada. Para no repetirla: auto_calibrate:=false '
                f'robot_yaw_offset:={self.yaw_offset:.3f} marker_offset:={dx:.3f} '
                f'marker_offset_y:={dy:.3f}')
        else:
            self.get_logger().warn(
                f'Autocalibración incompleta: se usa robot_yaw_offset={self.yaw_offset:.3f}, '
                f'marker_offset=({dx:.3f}, {dy:.3f})')
        self.start_goal()
        return False

    def set_state(self, state, then=None):
        self.state, self.t_state = state, self.now()
        if then is not None:
            self.cal['then'] = then

    # --------------------------------------------------------------------- control
    def step(self):
        now = self.now()
        robot_ok = self.raw is not None and now - self.raw[3] < self.pose_timeout

        if self.state == 'done':
            return
        if self.state == 'wait':
            if robot_ok and all(i in self.markers for i in BOARD_IDS):
                self.get_logger().info('Robot y ArUco del tablero localizados. Arrancando.')
                cx, cy = self.raw_cam
                self.get_logger().info(
                    f'ArUco del robot en ({self.raw[0]:.3f}, {self.raw[1]:.3f}) m'
                    + (f' (la cámara lo publica en ({cx:.3f}, {cy:.3f}))' if self.corregir
                       else ''))
                if self.auto_cal:
                    self.cal = {'start': self.raw[:3]}
                    self.get_logger().info('Autocalibración: avanza, vuelve y da una vuelta')
                    self.set_state('cal_fwd')
                else:
                    self.start_goal()
            else:
                falta = [i for i in BOARD_IDS if i not in self.markers]
                if not robot_ok:
                    falta.append(self.robot_id)
                self.get_logger().info(
                    f'Esperando a la cámara cenital: no llegan /overhead_camera/aruco_<ID> de '
                    f'{falta}', throttle_duration_sec=3.0)
            return
        if self.state.startswith('cal_'):
            self.cal_step(now)
            return
        if self.state == 'settle':
            self.settle_step(now)
            return
        if self.state == 'pause':
            if now - self.t_state >= self.pause:
                self.k += 1
                if self.k < len(self.goals):
                    self.start_goal()
                else:
                    self.finish()
            return

        # state == 'go'
        if not robot_ok:
            self.stop()
            self.get_logger().warn('Robot fuera de la vista de la cámara: parado',
                                   throttle_duration_sec=2.0)
            return
        name, key = self.goals[self.k]
        tgt = self.target(key)
        x, y, yaw = self.robot_pose()
        dx, dy = tgt[0] - x, tgt[1] - y
        dist = math.hypot(dx, dy)
        # Parar al entrar en la tolerancia, o al empezar a alejarse en la aproximación final
        # (ha pasado por el punto más cercano: seguir solo lo empeora)
        if dist < self.tol or (dist < self.approach and dist > self.best + 0.01):
            self.stop()
            self.samples = []
            self.state, self.t_state = 'settle', now
            return
        self.best = min(self.best, dist)

        err = wrap(math.atan2(dy, dx) - yaw)
        # Si se ha pasado y el objetivo queda detrás y cerca, retrocede en vez de dar la vuelta
        reverse = dist < self.approach and abs(err) > math.pi / 2
        if reverse:
            err = wrap(err - math.pi)
        cmd = Twist()
        w = clamp(self.kw * err, self.w_max)
        if abs(err) >= self.turn_th:
            # Solo gira, con al menos min_angular para que las ruedas se muevan
            if abs(w) < self.w_min:
                w = math.copysign(self.w_min, err)
        else:
            # Avanza más despacio cuanto más desalineado va; los últimos cm, a min_linear
            v = self.v_min if dist < self.approach else self.kv * dist * math.cos(err)
            v = max(self.v_min, min(self.v_max, v))
            cmd.linear.x = -v if reverse else v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'  {name}: a {dist:.2f} m, error de rumbo '
                               f'{math.degrees(err):.0f} grados', throttle_duration_sec=2.0)

    def settle_step(self, now):
        """Robot parado: error real = media de varias lecturas; corregir si hace falta."""
        self.stop()
        name, key = self.goals[self.k]
        if len(self.samples) < self.settle_n:
            if now - self.t_state < self.settle_time + 3.0:
                return
            if not self.samples:   # no se ve el robot: se da por bueno lo último
                self.samples = [self.robot_pose()[:2]] if self.raw else [(math.inf, math.inf)]
        tgt = self.target(key)
        x = sum(p[0] for p in self.samples) / len(self.samples)
        y = sum(p[1] for p in self.samples) / len(self.samples)
        err = math.hypot(tgt[0] - x, tgt[1] - y)
        if err <= self.tol_final or self.corr >= self.max_corr:
            ok = err <= self.tol_final
            self.get_logger().info(
                f'{name}: ALCANZADO, error {err * 100:.1f} cm'
                + ('' if not self.corr else f' tras {self.corr} corrección(es)')
                + ('' if ok else f' (más de {self.tol_final * 100:.0f} cm)'))
            self.results.append((name, ok, err))
            self.state, self.t_state = 'pause', now
            return
        self.corr += 1
        self.get_logger().info(f'{name}: parado a {err * 100:.1f} cm, corrigiendo '
                               f'({self.corr}/{self.max_corr})')
        self.best = math.inf
        self.state, self.t_state = 'go', now

    def start_goal(self):
        name, key = self.goals[self.k]
        tgt = self.target(key)
        self.get_logger().info(f'-> {name}: ({tgt[0]:.2f}, {tgt[1]:.2f})')
        self.best, self.corr = math.inf, 0
        self.state, self.t_state = 'go', self.now()

    def finish(self):
        self.stop()
        self.state = 'done'
        self.get_logger().info('===== Resumen =====')
        for name, ok, err in self.results:
            self.get_logger().info(f'  {name:9s}: {"ALCANZADO" if ok else "IMPRECISO"} '
                                   f'(error {err * 100:.1f} cm)')
        errs = [e for _, _, e in self.results]
        self.get_logger().info(f'{sum(ok for ok in (r[1] for r in self.results))}/'
                               f'{len(self.goals)} objetivos alcanzados; error medio '
                               f'{sum(errs) / len(errs) * 100:.1f} cm, máximo '
                               f'{max(errs) * 100:.1f} cm')

    def stop(self):
        self.cmd_pub.publish(Twist())

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = VisionTour()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
