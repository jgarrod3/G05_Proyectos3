#!/usr/bin/env python3
"""Puente para probar el launch del JetBot real (g05_prii3_eurobot jetbot_eurobot.launch.py,
demo:=odometria) contra Gazebo, haciendo que el TurtleBot3 simulado se comporte como el
JetBot:

- Namespace: pasa /odom, /scan, /tf y /tf_static de Gazebo a /g05/..., y /g05/cmd_vel a
  /cmd_vel, como si fuera el driver del JetBot.
- Odometría: la de Gazebo es la posición real en el mundo; la del JetBot empieza en (0, 0, 0)
  donde arranca el driver. El puente publica la del JetBot (relativa a la pose inicial), así
  que el launch se prueba con su TF map -> odom de verdad (x, y, yaw del centro).
- Motores: el JetBot no se mueve con órdenes pequeñas (zona muerta). Si |v| < min_linear y
  |w| < min_angular, el robot se queda quieto; si solo gira con |w| < min_angular, tampoco.
- Error real: cada vez que el robot se para tras moverse, escribe su posición real (Gazebo)
  y la distancia al ArUco más cercano.

    ros2 launch eurobot_gazebo eurobot_world.launch.py
    ros2 run eurobot_gazebo jetbot_sim_bridge --ros-args -p use_sim_time:=true
    ros2 launch g05_prii3_eurobot jetbot_eurobot.launch.py demo:=odometria use_driver:=false \\
        use_sim_time:=true rviz:=false
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

PUNTOS = {'ArUco 20': (0.6, 1.4), 'ArUco 21': (2.4, 1.4), 'ArUco 22': (0.6, 0.6),
          'ArUco 23': (2.4, 0.6), 'centro': (1.5, 1.0)}


def yaw_de(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class JetbotSimBridge(Node):
    def __init__(self):
        super().__init__('jetbot_sim_bridge')
        self.declare_parameter('namespace', 'g05')
        self.declare_parameter('min_linear', 0.06)     # m/s: zona muerta de avance
        self.declare_parameter('min_angular', 0.4)     # rad/s: zona muerta de giro en el sitio
        ns = '/' + self.get_parameter('namespace').value.strip('/')
        self.v_min = float(self.get_parameter('min_linear').value)
        self.w_min = float(self.get_parameter('min_angular').value)

        static = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            reliability=ReliabilityPolicy.RELIABLE)
        sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.odom_pub = self.create_publisher(Odometry, ns + '/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, ns + '/scan', sensor)
        self.tf_pub = self.create_publisher(TFMessage, ns + '/tf', 50)
        self.tfs_pub = self.create_publisher(TFMessage, ns + '/tf_static', static)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_pub.publish, sensor)
        self.create_subscription(TFMessage, '/tf', self.tf_cb, 50)
        self.create_subscription(TFMessage, '/tf_static', self.tfs_pub.publish, static)
        self.create_subscription(Twist, ns + '/cmd_vel', self.cmd_cb, 10)

        self.origen = None        # pose real (x, y, yaw) donde arrancó el robot
        self.real = None
        self.moviendo = False
        self.t_parado = None
        self.get_logger().info(f'Puente Gazebo -> {ns}: zona muerta {self.v_min} m/s, '
                               f'{self.w_min} rad/s')

    def relativa(self, x, y, a):
        ox, oy, oa = self.origen
        dx, dy = x - ox, y - oy
        c, s = math.cos(-oa), math.sin(-oa)
        return c * dx - s * dy, s * dx + c * dy, math.atan2(math.sin(a - oa), math.cos(a - oa))

    def odom_cb(self, msg):
        p = msg.pose.pose
        a = yaw_de(p.orientation)
        if self.origen is None:
            self.origen = (p.position.x, p.position.y, a)
            self.get_logger().info(f'Pose inicial real: ({p.position.x:.3f}, '
                                   f'{p.position.y:.3f}, {math.degrees(a):.1f} grados)')
        self.real = (p.position.x, p.position.y, a)
        x, y, h = self.relativa(*self.real)
        out = msg
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
        self.odom_pub.publish(out)
        t = TransformStamped()
        t.header = msg.header
        t.child_frame_id = msg.child_frame_id
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(h / 2), math.cos(h / 2)
        self.tf_pub.publish(TFMessage(transforms=[t]))
        self.vigilar(msg)

    def vigilar(self, msg):
        v = abs(msg.twist.twist.linear.x) + abs(msg.twist.twist.angular.z)
        now = self.get_clock().now().nanoseconds * 1e-9
        if v > 0.02:
            self.moviendo, self.t_parado = True, None
        elif self.moviendo:
            if self.t_parado is None:
                self.t_parado = now
            elif now - self.t_parado > 0.8:
                self.moviendo = False
                x, y, a = self.real
                nombre, (px, py) = min(PUNTOS.items(),
                                       key=lambda kv: math.hypot(kv[1][0] - x, kv[1][1] - y))
                self.get_logger().info(
                    f'PARADO en ({x:.3f}, {y:.3f}, {math.degrees(a):.0f} grados) reales: '
                    f'a {100 * math.hypot(px - x, py - y):.1f} cm de {nombre}')

    def tf_cb(self, msg):
        # La TF odom -> base_footprint de Gazebo (pose del mundo) la sustituye odom_cb
        resto = [t for t in msg.transforms if t.header.frame_id != 'odom']
        if resto:
            self.tf_pub.publish(TFMessage(transforms=resto))

    def cmd_cb(self, msg):
        v, w = msg.linear.x, msg.angular.z
        out = Twist()
        if abs(v) >= self.v_min:
            out.linear.x, out.angular.z = v, w
        elif abs(w) >= self.w_min:
            out.angular.z = w
        self.cmd_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = JetbotSimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
