"""ROS 2 node: LaserScan (+ Odometry) in, OccupancyGrid + pose + TF out.

Subscribes: /scan (sensor_msgs/LaserScan), /odom (nav_msgs/Odometry, optional)
Publishes : /slam/map (OccupancyGrid), /slam/pose (PoseStamped), /slam/path (Path), TF map->odom

    ros2 run roomba slam --ros-args -p use_sim_time:=true
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

import numpy as np

from roomba.slam import geometry as g
from roomba.slam.slam import OccupancyGrid as Grid
from roomba.slam.slam import Slam


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SlamNode(Node):
    def __init__(self):
        super().__init__('slam')
        self.declare_parameter('use_odom', True)
        self.declare_parameter('map_size_x', 24.0)
        self.declare_parameter('map_size_y', 22.0)
        self.declare_parameter('map_origin_x', -8.0)
        self.declare_parameter('map_origin_y', -7.0)
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('map_every', 5)   # publish the map every N scans
        use_odom = self.get_parameter('use_odom').value
        self.slam = Slam(
            Grid((self.get_parameter('map_size_x').value, self.get_parameter('map_size_y').value),
                 self.get_parameter('resolution').value,
                 (self.get_parameter('map_origin_x').value, self.get_parameter('map_origin_y').value)),
            use_odom=use_odom)
        self.odom = (0.0, 0.0, 0.0)
        self.have_odom = False
        self.n = 0
        self.path = Path()
        self.path.header.frame_id = 'map'
        self.tf = TransformBroadcaster(self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, 'slam/map', latched)
        self.pose_pub = self.create_publisher(PoseStamped, 'slam/pose', 10)
        self.path_pub = self.create_publisher(Path, 'slam/path', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.get_logger().info(f'SLAM ready (use_odom={use_odom})')

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.have_odom = True

    def on_scan(self, msg):
        if self.slam.use_odom and not self.have_odom:
            return
        self.slam.range_max = min(self.slam.range_max, msg.range_max - 0.5)
        # Scans must start at the sensor's turn boundary for deskewing to be right; Gazebo scans do.
        pose = self.slam.update(msg.ranges, msg.angle_min, msg.angle_increment, self.odom)
        self.n += 1
        stamp = msg.header.stamp
        ps = PoseStamped()
        ps.header.stamp, ps.header.frame_id = stamp, 'map'
        ps.pose.position.x, ps.pose.position.y = pose[0], pose[1]
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        self.pose_pub.publish(ps)
        self.path.header.stamp = stamp
        self.path.poses.append(ps)
        self.path_pub.publish(self.path)
        # map -> odom  =  map->base (+) (odom->base)^-1
        mo = g.compose(pose, g.inverse(self.odom)) if self.slam.use_odom else (0.0, 0.0, 0.0)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'map', 'odom'
        t.transform.translation.x, t.transform.translation.y = mo[0], mo[1]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(mo[2] / 2), math.cos(mo[2] / 2)
        self.tf.sendTransform(t)
        if self.n % self.get_parameter('map_every').value == 0:
            self.publish_map(stamp)

    def publish_map(self, stamp):
        grid = self.slam.grid
        m = OccupancyGrid()
        m.header.stamp, m.header.frame_id = stamp, 'map'
        m.info.resolution = grid.res
        m.info.width, m.info.height = grid.shape
        m.info.origin.position.x, m.info.origin.position.y = grid.origin
        m.info.origin.orientation.w = 1.0
        prob = np.where(grid.l == 0, -1, np.round(grid.probability() * 100)).astype(np.int8)
        m.data = prob.T.ravel().tolist()      # ROS is row-major in y; our array is [ix, iy]
        self.map_pub.publish(m)


def main(args=None):
    rclpy.init(args=args, domain_id=67)
    node = SlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
