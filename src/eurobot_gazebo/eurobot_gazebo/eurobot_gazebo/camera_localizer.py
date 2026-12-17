# PBI 4.3 con Nav2 (demo:=vision_nav2): la cámara cenital como localización de Nav2.
# En el PBI 4.2 la TF map -> odom es fija y la posición es solo la odometría de las ruedas,
# que deriva. Este nodo la sustituye: con la pose del robot que da la cámara cenital
# (/overhead_camera/aruco_<robot_id>) y la odometría (TF odom -> base_link) calcula
#     map -> odom = (map -> base_link según la cámara) * (odom -> base_link)^-1
# y la publica, como haría AMCL. Nav2 y aruco_tour no cambian: siguen navegando en 'map',
# pero ahora el frame 'map' lo corrige la cámara en todo momento.
#
# Pose del robot a partir de su ArUco (como vision_tour):
#   - Corrección de altura: la cámara sitúa el ArUco a camera_marker_height y está a
#     marker_height; con los píxeles de los ArUco del tablero se corrige (homografía).
#   - Orientación = yaw del ArUco + robot_yaw_offset. Con calibrate_yaw:=true se mide al
#     arrancar: el robot empieza parado en la pose inicial (x, y, yaw) del launch, así que
#     robot_yaw_offset = yaw - (yaw medio del ArUco).
#   - Posición = ArUco - (marker_offset, marker_offset_y) girados con la orientación.
# Versión de simulación (la del JetBot real está en g05_prii3_eurobot).
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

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


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class CameraLocalizer(Node):

    def __init__(self):
        super().__init__('camera_localizer')
        self.declare_parameter('robot_id', 51)
        self.declare_parameter('x', 1.5)                     # pose inicial del robot en 'map'
        self.declare_parameter('y', 1.0)
        self.declare_parameter('yaw', math.pi)
        self.declare_parameter('calibrate_yaw', True)        # robot_yaw_offset desde la pose inicial
        self.declare_parameter('init_samples', 15)           # lecturas con el robot parado
        self.declare_parameter('robot_yaw_offset', math.pi)  # si calibrate_yaw:=false
        self.declare_parameter('marker_offset', 0.0)         # m, ArUco por delante del centro (+)
        self.declare_parameter('marker_offset_y', 0.0)       # m, ArUco a la izquierda (+)
        self.declare_parameter('marker_height', -1.0)        # m; < 0 = sin corrección de altura
        self.declare_parameter('camera_marker_height', 0.45)  # m, la que usa la cámara
        self.declare_parameter('board_samples', 10)
        self.declare_parameter('camera_latency', 0.1)        # s: la imagen es de hace esto
        self.declare_parameter('alpha', 0.3)                 # filtro: peso de cada lectura nueva
        self.declare_parameter('max_jump', 0.30)             # m: lectura más lejos = se ignora
        self.declare_parameter('rate', 20.0)                 # Hz de la TF map -> odom
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.robot_id = int(p('robot_id'))
        self.pose0 = (float(p('x')), float(p('y')), float(p('yaw')))
        self.calibrar = bool(p('calibrate_yaw'))
        self.init_n = int(p('init_samples'))
        self.yaw_offset = None if self.calibrar else float(p('robot_yaw_offset'))
        self.off = (float(p('marker_offset')), float(p('marker_offset_y')))
        self.h_real = float(p('marker_height'))
        self.h_cam = float(p('camera_marker_height'))
        self.corregir = self.h_real >= 0.0 and abs(self.h_real - self.h_cam) > 1e-3
        self.board_n = int(p('board_samples'))
        self.latency = float(p('camera_latency'))
        self.alpha = float(p('alpha'))
        self.max_jump = float(p('max_jump'))
        self.map_frame, self.odom_frame = p('map_frame'), p('odom_frame')
        self.base_frame = p('base_frame')

        # map -> odom: hasta tener la cámara, la que pone el robot en la pose inicial (lo mismo
        # que la TF fija del 4.2). Se calcula con la primera odometría que llegue.
        self.map_odom = None
        self.listo = False
        self.yaws = []             # yaw del ArUco con el robot parado al arrancar
        self.markers, self.pixeles, self.lecturas = {}, {}, {}
        self.H = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_pub = TransformBroadcaster(self)
        self.subs = {}
        if self.corregir:
            self.subs = {i: self.create_subscription(
                String, f'/overhead_camera/aruco_{i}', lambda m, i=i: self.board_cb(i, m), 10)
                for i in BOARD_IDS}
        self.create_subscription(String, f'/overhead_camera/aruco_{self.robot_id}',
                                 self.robot_cb, 10)
        self.create_timer(1.0 / float(p('rate')), self.publish_tf)
        self.get_logger().info(
            f'Localización con la cámara cenital: ArUco {self.robot_id}. Mientras no lo vea, '
            f'el robot está en la pose inicial ({self.pose0[0]:.2f}, {self.pose0[1]:.2f}, '
            f'{math.degrees(self.pose0[2]):.0f}°)'
            + ('. No mover el robot hasta que mida el giro del ArUco' if self.calibrar else ''))

    # ------------------------------------------------------------------ cámara
    def board_cb(self, i, msg):
        d = json.loads(msg.data)
        if 'u' not in d or i in self.markers:
            return
        lec = self.lecturas.setdefault(i, [])
        lec.append((d['x'], d['y'], d['u'], d['v']))
        if len(lec) < self.board_n:
            return
        self.markers[i] = (sum(q[0] for q in lec) / len(lec), sum(q[1] for q in lec) / len(lec))
        self.pixeles[i] = (sum(q[2] for q in lec) / len(lec), sum(q[3] for q in lec) / len(lec))
        self.destroy_subscription(self.subs.pop(i))
        if all(j in self.pixeles for j in BOARD_IDS):
            self.H = homografia([self.pixeles[j] for j in BOARD_IDS],
                                [self.markers[j] for j in BOARD_IDS])
            self.get_logger().info(f'Corrección de altura lista: ArUco del robot a '
                                   f'{self.h_real:.2f} m (la cámara lo pone a {self.h_cam:.2f} m)')

    def robot_cb(self, msg):
        d = json.loads(msg.data)
        if 'x' not in d:
            return
        stamp = self.get_clock().now() - Duration(seconds=self.latency)
        x, y = d['x'], d['y']
        if self.corregir:
            if self.H is None or 'u' not in d:
                return
            x0, y0 = aplicar(self.H, d['u'], d['v'])
            f = self.h_real / self.h_cam
            x, y = x0 + (x - x0) * f, y0 + (y - y0) * f

        if self.yaw_offset is None:          # medir el giro del ArUco con el robot parado
            self.yaws.append(d['yaw'])
            if len(self.yaws) >= self.init_n:
                m = math.atan2(sum(math.sin(a) for a in self.yaws),
                               sum(math.cos(a) for a in self.yaws))
                self.yaw_offset = wrap(self.pose0[2] - m)
                self.get_logger().info(
                    f'Giro del ArUco medido: robot_yaw_offset = {self.yaw_offset:.3f} rad. '
                    'Ya se puede mover el robot')
            return

        h = wrap(d['yaw'] + self.yaw_offset)
        c, s = math.cos(h), math.sin(h)
        bx = x - (c * self.off[0] - s * self.off[1])
        by = y - (s * self.off[0] + c * self.off[1])

        # odom -> base_link en el instante de la imagen (o la última, si no hay historia)
        try:
            ox, oy, oyaw = self.odom_base(Time(nanoseconds=stamp.nanoseconds,
                                               clock_type=stamp.clock_type))
        except Exception:
            try:
                ox, oy, oyaw = self.odom_base()
            except Exception as e:
                self.get_logger().warn(f'Sin TF {self.odom_frame} -> {self.base_frame}: {e}',
                                       throttle_duration_sec=2.0)
                return

        # map -> odom = map->base * (odom->base)^-1
        myaw = wrap(h - oyaw)
        cm, sm = math.cos(myaw), math.sin(myaw)
        nuevo = (bx - (cm * ox - sm * oy), by - (sm * ox + cm * oy), myaw)

        if not self.listo or self.map_odom is None:
            self.map_odom, self.listo = nuevo, True
            self.get_logger().info(f'Robot localizado por la cámara en ({bx:.3f}, {by:.3f}) m, '
                                   f'{math.degrees(h):.0f}°')
            return
        px, py, pyaw = self.map_odom
        if math.hypot(nuevo[0] - px, nuevo[1] - py) > self.max_jump:
            self.get_logger().warn('Lectura de la cámara demasiado lejos de la anterior: se ignora',
                                   throttle_duration_sec=2.0)
            return
        a = self.alpha
        self.map_odom = (px + a * (nuevo[0] - px), py + a * (nuevo[1] - py),
                         wrap(pyaw + a * wrap(nuevo[2] - pyaw)))

    # -------------------------------------------------------------------- TF
    def odom_base(self, when=None):
        """(x, y, yaw) de base_link en odom, en el instante 'when' (None = la última)."""
        t = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame,
                                            when if when is not None else Time())
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def publish_tf(self):
        if self.map_odom is None:
            try:
                ox, oy, oyaw = self.odom_base()
            except Exception:
                return              # aún sin odometría
            x0, y0, yaw0 = self.pose0
            myaw = wrap(yaw0 - oyaw)
            cm, sm = math.cos(myaw), math.sin(myaw)
            self.map_odom = (x0 - (cm * ox - sm * oy), y0 - (sm * ox + cm * oy), myaw)
        x, y, yaw = self.map_odom
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf_pub.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = CameraLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
