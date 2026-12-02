# PBI 4.3 - Navegación guiada por visión en el tablero Eurobot.
# Desde el centro, lleva el robot uno detrás de otro a los cuatro ArUco del tablero y lo
# devuelve al centro usando SOLO lo que publica la cámara cenital (PBI 4.1):
#   /overhead_camera/aruco_<robot_id>  pose del robot (su ArUco, encima del robot)
#   /overhead_camera/aruco_20..23      posición de cada objetivo
# El centro del tablero es el punto medio de los cuatro ArUco fijos. No se usan ni la
# odometría ni el mapa: el control (girar hacia el objetivo y avanzar corrigiendo el rumbo)
# se cierra con la pose que da la cámara, y se publica directamente en /cmd_vel.
# Versión de simulación (la del JetBot real está en g05_prii3_eurobot).
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

BOARD_IDS = [20, 21, 22, 23]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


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
        # Distancia (m) del ArUco al centro de giro, positiva si está por delante.
        self.declare_parameter('marker_offset', -0.05)
        self.declare_parameter('goal_tolerance', 0.04)       # m
        self.declare_parameter('max_linear', 0.18)           # m/s
        self.declare_parameter('min_linear', 0.03)           # m/s (zona muerta motores)
        self.declare_parameter('max_angular', 1.0)           # rad/s
        self.declare_parameter('k_linear', 0.8)
        self.declare_parameter('k_angular', 2.0)
        self.declare_parameter('turn_in_place', 0.35)        # rad: más error -> solo gira
        self.declare_parameter('pose_timeout', 0.5)          # s sin ver el robot -> parar
        self.declare_parameter('pause', 1.0)                 # s parado en cada ArUco
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.robot_id = int(p('robot_id'))
        self.tour = [int(i) for i in p('tour')]
        self.yaw_offset = float(p('robot_yaw_offset'))
        self.marker_offset = float(p('marker_offset'))
        self.tol = float(p('goal_tolerance'))
        self.v_max, self.v_min = float(p('max_linear')), float(p('min_linear'))
        self.w_max = float(p('max_angular'))
        self.kv, self.kw = float(p('k_linear')), float(p('k_angular'))
        self.turn_th = float(p('turn_in_place'))
        self.pose_timeout = float(p('pose_timeout'))
        self.pause = float(p('pause'))

        self.robot = None          # (x, y, yaw, instante)
        self.markers = {}          # id -> (x, y): última posición vista (el robot puede
        #                            taparlo al pasar por encima)
        for i in set(BOARD_IDS + self.tour):
            self.create_subscription(String, f'/overhead_camera/aruco_{i}',
                                     lambda m, i=i: self.marker_cb(i, m), 10)
        self.create_subscription(String, f'/overhead_camera/aruco_{self.robot_id}',
                                 self.robot_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, p('cmd_vel_topic'), 10)

        self.goals = [('ArUco %d' % i, i) for i in self.tour] + [('centro', 'center')]
        self.k = 0
        self.state = 'wait'        # wait | go | pause | done
        self.t_state = self.now()
        self.results = []
        self.create_timer(0.05, self.step)
        self.get_logger().info(f'Robot: ArUco {self.robot_id}. Recorrido: {self.tour} + centro')

    # -------------------------------------------------------------------- entradas
    def marker_cb(self, i, msg):
        d = json.loads(msg.data)
        if 'x' in d:
            self.markers[i] = (d['x'], d['y'])

    def robot_cb(self, msg):
        d = json.loads(msg.data)
        if 'x' not in d:
            return
        yaw = wrap(d['yaw'] + self.yaw_offset)
        x = d['x'] - self.marker_offset * math.cos(yaw)
        y = d['y'] - self.marker_offset * math.sin(yaw)
        self.robot = (x, y, yaw, self.now())

    def target(self, key):
        if key == 'center':
            if not all(i in self.markers for i in BOARD_IDS):
                return None
            return (sum(self.markers[i][0] for i in BOARD_IDS) / 4.0,
                    sum(self.markers[i][1] for i in BOARD_IDS) / 4.0)
        return self.markers.get(key)

    # --------------------------------------------------------------------- control
    def step(self):
        now = self.now()
        robot_ok = self.robot is not None and now - self.robot[3] < self.pose_timeout

        if self.state == 'done':
            return
        if self.state == 'wait':
            if robot_ok and all(i in self.markers for i in BOARD_IDS):
                self.get_logger().info('Robot y ArUco del tablero localizados. Arrancando.')
                self.start_goal()
            else:
                self.get_logger().info('Esperando a la cámara cenital (robot y ArUco '
                                       '20-23)...', throttle_duration_sec=3.0)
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
        x, y, yaw, _ = self.robot
        dx, dy = tgt[0] - x, tgt[1] - y
        dist = math.hypot(dx, dy)
        if dist < self.tol:
            self.stop()
            self.get_logger().info(f'{name}: ALCANZADO (error {dist * 100:.1f} cm)')
            self.results.append((name, True))
            self.state, self.t_state = 'pause', now
            return

        err = wrap(math.atan2(dy, dx) - yaw)
        cmd = Twist()
        cmd.angular.z = clamp(self.kw * err, self.w_max)
        if abs(err) < self.turn_th:
            # Avanza más despacio cuanto más desalineado va
            v = self.kv * dist * math.cos(err)
            cmd.linear.x = max(self.v_min, min(self.v_max, v))
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'  {name}: a {dist:.2f} m, error de rumbo '
                               f'{math.degrees(err):.0f} grados', throttle_duration_sec=2.0)

    def start_goal(self):
        name, key = self.goals[self.k]
        tgt = self.target(key)
        self.get_logger().info(f'-> {name}: ({tgt[0]:.2f}, {tgt[1]:.2f})')
        self.state, self.t_state = 'go', self.now()

    def finish(self):
        self.stop()
        self.state = 'done'
        self.get_logger().info('===== Resumen =====')
        for name, ok in self.results:
            self.get_logger().info(f'  {name:9s}: {"ALCANZADO" if ok else "FALLADO"}')
        self.get_logger().info(f'{sum(ok for _, ok in self.results)}/{len(self.goals)} '
                               'objetivos alcanzados')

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
