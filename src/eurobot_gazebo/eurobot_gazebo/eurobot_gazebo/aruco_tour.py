# PBI 4.2 - Navegación guiada por odometría en el tablero Eurobot.
# Desde el centro, lleva el robot uno detrás de otro a los cuatro ArUco del tablero y lo
# devuelve al centro, con la API de Nav2 para Python (nav2_simple_commander.BasicNavigator):
# cada objetivo se envía en el frame 'map' y se espera a que termine antes del siguiente.
# Solo odometría: no hay AMCL (la TF map -> odom es fija), así que no se espera a 'amcl'
# sino al map_server. Versión de simulación (la del JetBot real está en g05_prii3_eurobot).
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

# Coordenadas del reglamento Eurobot (frame 'map'): tablero de 0-3 x 0-2 m.
CENTER = (1.5, 1.0)
ARUCOS = {  # id: (x, y)
    22: (0.6, 0.6),
    20: (0.6, 1.4),
    21: (2.4, 1.4),
    23: (2.4, 0.6),
}
TOUR = [22, 20, 21, 23]  # recorrido en sentido horario visto desde arriba
FINAL_YAW = math.pi      # al volver al centro, misma orientación que al empezar


def build_goals():
    """Lista de (nombre, x, y, yaw). Cada ArUco se alcanza mirando hacia el siguiente tramo,
    así el robot no tiene que girar al llegar y otra vez al salir."""
    points = [('ArUco %d' % i, ARUCOS[i]) for i in TOUR] + [('centro', CENTER)]
    goals = []
    for k, (name, p) in enumerate(points):
        q = points[k + 1][1] if k + 1 < len(points) else None
        yaw = math.atan2(q[1] - p[1], q[0] - p[0]) if q else FINAL_YAW
        goals.append((name, p[0], p[1], yaw))
    return goals


def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def main(args=None):
    rclpy.init(args=args)
    nav = BasicNavigator(node_name='aruco_tour')
    nav.waitUntilNav2Active(localizer='map_server')

    results = []
    for name, x, y, yaw in build_goals():
        nav.info(f'-> {name}: ({x:.2f}, {y:.2f})')
        nav.goToPose(make_pose(nav, x, y, yaw))
        while not nav.isTaskComplete():       # isTaskComplete() ya hace spin (0,1 s)
            fb = nav.getFeedback()
            if fb:
                nav.get_logger().info(f'  distancia restante: {fb.distance_remaining:.2f} m',
                                      throttle_duration_sec=2.0)
        ok = nav.getResult() == TaskResult.SUCCEEDED
        nav.info(f'{name}: {"ALCANZADO" if ok else "FALLADO"}')
        results.append((name, ok))

    nav.info('===== Resumen =====')
    for name, ok in results:
        nav.info(f'  {name:9s}: {"ALCANZADO" if ok else "FALLADO"}')
    nav.info(f'{sum(ok for _, ok in results)}/{len(results)} objetivos alcanzados')
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
