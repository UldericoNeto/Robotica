#!/usr/bin/env python3
"""Explorador reativo para mapeamento (nao depende do Nav2).

Segue uma lista de waypoints usando a pose do SLAM (TF map -> base_footprint)
e desvia de obstaculos com o LiDAR (campo potencial simples):
  - atracao para o waypoint;
  - repulsao dos pontos do scan mais proximos que `influence` metros.
Se nao progride por `stuck_time` segundos, pula para o proximo waypoint.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

WAYPOINTS = [
    # Area da missao (todas as estacoes ficam em y < 1.5). Percurso em laco
    # passando duas vezes perto de HOME para o slam_toolbox fechar o loop.
    (0.0, -2.0), (-2.5, -1.0), (-3.9, -0.96), (-2.5, -4.0), (-2.5, -7.0),
    (0.0, -6.0), (1.5, -7.6), (2.5, -8.6), (3.2, -6.7), (3.2, -4.0),
    (3.2, -1.2), (1.5, 0.8), (-1.0, 0.8), (0.0, -3.0), (0.8, -0.8), (0.0, 0.0),
]


class ReactiveMapper(Node):
    def __init__(self):
        super().__init__('reactive_mapper')
        self.max_v = self.declare_parameter('max_v', 0.35).value
        self.influence = self.declare_parameter('influence', 0.8).value
        self.stuck_time = self.declare_parameter('stuck_time', 60.0).value
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.scan = None
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.idx = 0
        self.wp_start = None
        self.best_dist = float('inf')
        self.create_timer(0.1, self.step)

    def on_scan(self, msg):
        self.scan = msg

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def step(self):
        p = self.pose()
        if p is None or self.scan is None:
            return
        if self.idx >= len(WAYPOINTS):
            self.pub.publish(Twist())
            return
        x, y, yaw = p
        gx, gy = WAYPOINTS[self.idx]
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.wp_start is None:
            self.wp_start, self.best_dist = now, float('inf')
        dist = math.hypot(gx - x, gy - y)
        if dist < self.best_dist - 0.2:
            self.best_dist, self.wp_start = dist, now
        if dist < 0.4 or now - self.wp_start > self.stuck_time:
            self.get_logger().info('waypoint %d (%.1f, %.1f): %s' % (
                self.idx, gx, gy, 'ok' if dist < 0.4 else 'pulado'))
            self.idx += 1
            self.wp_start = None
            return

        # Vetor de atracao no frame do robo
        ang_goal = math.atan2(gy - y, gx - x) - yaw
        fx, fy = math.cos(ang_goal), math.sin(ang_goal)
        # Repulsao dos obstaculos
        s = self.scan
        front_min = float('inf')
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < s.range_min:
                continue
            a = s.angle_min + i * s.angle_increment
            if abs(a) < 0.5:
                front_min = min(front_min, r)
            if r < self.influence:
                k = 0.04 * (1.0 / r - 1.0 / self.influence)
                fx -= k * math.cos(a)
                fy -= k * math.sin(a)
        heading = math.atan2(fy, fx)
        cmd = Twist()
        cmd.angular.z = max(-1.2, min(1.2, 2.0 * heading))
        speed = self.max_v * max(0.0, math.cos(heading))
        if front_min < 0.45:
            speed = 0.0
            cmd.angular.z = 0.8 if fy >= 0 else -0.8
        cmd.linear.x = speed * min(1.0, (front_min - 0.35) / 0.6) if front_min < 0.95 else speed
        cmd.linear.x = max(0.0, cmd.linear.x)
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = ReactiveMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.pub.publish(Twist())
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
