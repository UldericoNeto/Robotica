#!/usr/bin/env python3
"""Odometria ruidosa (dead reckoning degradado).

Le a odometria ideal do plugin diff_drive (/odom_ideal), extrai apenas as
velocidades no corpo do robo (v, w), adiciona erro e integra a pose:

  v_med = v * (1 + N(0, sigma_v)) + N(0, sigma_v_abs)
  w_med = w * (1 + N(0, sigma_w)) + bias_w + N(0, sigma_w_abs)

O vies do giro (bias_w) segue um passeio aleatorio, de modo que a pose
estimada deriva com o tempo, como num robo real. A pose integrada e publicada
em /odom e na TF odom -> base_footprint. A correcao da deriva fica a cargo do
AMCL (localizacao com o mapa do SLAM).
"""
import math
import random

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class OdomNoise(Node):
    def __init__(self):
        super().__init__('odom_noise')
        self.sigma_v = self.declare_parameter('sigma_v_rel', 0.06).value
        self.sigma_w = self.declare_parameter('sigma_w_rel', 0.08).value
        self.sigma_v_abs = self.declare_parameter('sigma_v_abs', 0.01).value
        self.sigma_w_abs = self.declare_parameter('sigma_w_abs', 0.02).value
        self.bias_walk = self.declare_parameter('gyro_bias_walk', 0.002).value
        self.bias_max = self.declare_parameter('gyro_bias_max', 0.02).value
        self.enabled = self.declare_parameter('enabled', True).value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value

        self.x = self.y = self.yaw = 0.0
        self.bias_w = 0.0
        self.last_stamp = None
        self.tf_pub = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 20)
        self.create_subscription(Odometry, 'odom_ideal', self.cb, 20)
        self.get_logger().info('odom_noise ativo (enabled=%s)' % self.enabled)

    def cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_stamp is None:
            self.last_stamp = t
            return
        dt = t - self.last_stamp
        self.last_stamp = t
        if dt <= 0.0 or dt > 0.5:
            return
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z
        if self.enabled:
            moving = abs(v) > 1e-3 or abs(w) > 1e-3
            # Ruido so quando o robo se move (encoders parados nao derivam)
            if moving:
                self.bias_w += random.gauss(0.0, self.bias_walk) * math.sqrt(dt)
                self.bias_w = max(-self.bias_max, min(self.bias_max, self.bias_w))
                v = v * (1.0 + random.gauss(0.0, self.sigma_v)) + random.gauss(0.0, self.sigma_v_abs)
                w = w * (1.0 + random.gauss(0.0, self.sigma_w)) + self.bias_w + random.gauss(0.0, self.sigma_w_abs)
        # Integracao pelo ponto medio
        mid = self.yaw + 0.5 * w * dt
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))

        q = yaw_to_quat(self.yaw)
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = q[2]
        tf.transform.rotation.w = q[3]
        self.tf_pub.sendTransform(tf)


def main():
    rclpy.init()
    node = OdomNoise()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
