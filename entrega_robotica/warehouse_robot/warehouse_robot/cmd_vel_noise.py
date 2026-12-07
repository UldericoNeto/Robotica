#!/usr/bin/env python3
"""Ruido de atuacao: /cmd_vel (Nav2) -> /cmd_vel_actual (plugin diff_drive).

Simula motores imperfeitos: cada comando recebe erro multiplicativo e aditivo,
de modo que o robo nao executa exatamente a velocidade pedida. Se nenhum
comando chega por `timeout` segundos, publica zero (seguranca).
"""
import random

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class CmdVelNoise(Node):
    def __init__(self):
        super().__init__('cmd_vel_noise')
        self.sigma_v = self.declare_parameter('sigma_v_rel', 0.05).value
        self.sigma_w = self.declare_parameter('sigma_w_rel', 0.08).value
        self.sigma_w_abs = self.declare_parameter('sigma_w_abs', 0.03).value
        self.enabled = self.declare_parameter('enabled', True).value
        self.timeout = self.declare_parameter('timeout', 0.5).value
        self.pub = self.create_publisher(Twist, 'cmd_vel_actual', 10)
        self.create_subscription(Twist, 'cmd_vel', self.cb, 10)
        self.last_rx = self.get_clock().now()
        self.idle = True
        self.create_timer(0.1, self.watchdog)

    def cb(self, msg):
        self.last_rx = self.get_clock().now()
        self.idle = False
        out = Twist()
        out.linear.x = msg.linear.x
        out.angular.z = msg.angular.z
        if self.enabled and (abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3):
            out.linear.x *= 1.0 + random.gauss(0.0, self.sigma_v)
            out.angular.z = out.angular.z * (1.0 + random.gauss(0.0, self.sigma_w)) + random.gauss(0.0, self.sigma_w_abs)
        self.pub.publish(out)

    def watchdog(self):
        if not self.idle and (self.get_clock().now() - self.last_rx).nanoseconds * 1e-9 > self.timeout:
            self.pub.publish(Twist())
            self.idle = True


def main():
    rclpy.init()
    node = CmdVelNoise()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
