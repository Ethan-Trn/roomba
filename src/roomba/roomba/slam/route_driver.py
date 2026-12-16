"""Drives the simulated robot around the apartment route by publishing /cmd_vel from /odom."""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

from roomba.slam import geometry as g
from roomba.slam.slam_node import yaw_of
from roomba.slam.world import ROUTE, START_POSE


class RouteDriver(Node):
    def __init__(self):
        super().__init__('route_driver')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.wp = 0
        self.first = None

    def on_odom(self, msg):
        p = msg.pose.pose
        pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        # odom starts at (0,0,0) at the spawn pose; map it into the world frame with START_POSE
        x, y, th = g.compose(START_POSE, pose)
        cmd = Twist()
        if self.wp < len(ROUTE):
            tx, ty = ROUTE[self.wp]
            dist = math.hypot(tx - x, ty - y)
            if dist < 0.12:
                self.wp += 1
            else:
                err = g.wrap(math.atan2(ty - y, tx - x) - th)
                cmd.angular.z = max(-1.2, min(1.2, 2.5 * err))
                cmd.linear.x = 0.0 if abs(err) > 0.5 else 0.3 * max(0.0, math.cos(err)) ** 3 * min(1.0, dist / 0.4 + 0.25)
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args, domain_id=67)
    node = RouteDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
