#!/usr/bin/env python3
"""Exploracao por waypoints para construir o mapa (Nav2 + slam_toolbox).

Envia em sequencia objetivos NavigateToPose cobrindo os corredores do galpao.
Waypoints inalcancaveis sao pulados. Ao final, salve o mapa com map_saver_cli.
"""
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose

# Coordenadas no frame map (= world, pois o robo nasce em HOME com yaw 0)
WAYPOINTS = [
    (0.0, -3.0), (-3.0, -1.0), (-3.0, -4.0), (-3.0, -7.0), (-3.5, -9.0),
    (-0.5, -8.0), (1.5, -7.6), (3.2, -8.6), (3.2, -6.7), (3.2, -4.0),
    (3.2, -1.2), (3.2, 1.5), (1.0, 1.5), (-3.0, 1.5), (-4.5, 3.5),
    (0.0, 4.0), (1.0, 7.5), (-3.5, 7.0), (0.0, 0.0),
]


class Explorer(Node):
    def __init__(self):
        super().__init__('explorer')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def go(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if not handle.accepted:
            return False
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=120.0)
        if not result.done():
            handle.cancel_goal_async()
            return False
        return result.result().status == 4  # SUCCEEDED

    def run(self):
        self.client.wait_for_server()
        last = (0.0, 0.0)
        for x, y in WAYPOINTS:
            yaw = math.atan2(y - last[1], x - last[0])
            ok = self.go(x, y, yaw)
            self.get_logger().info('waypoint (%.1f, %.1f): %s' % (x, y, 'ok' if ok else 'pulado'))
            last = (x, y)
        self.get_logger().info('Exploracao terminada. Salve o mapa com map_saver_cli.')


def main():
    rclpy.init()
    node = Explorer()
    node.run()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
