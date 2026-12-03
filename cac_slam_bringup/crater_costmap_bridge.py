import math
import struct
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


class CraterCostmapBridge(Node):
    def __init__(self):
        super().__init__('crater_costmap_bridge')
        self.declare_parameter('default_crater_radius', 0.25)  # 50cm diameter -> 0.25m radius
        self.declare_parameter('ring_points', 24)
        self.declare_parameter('obstacle_height', 0.25)        # 25cm virtual wall height for Nav2

        self.radius = self.get_parameter('default_crater_radius').value
        self.ring_points = self.get_parameter('ring_points').value
        self.obstacle_z = self.get_parameter('obstacle_height').value

        # Subscribes to Damien's crater detections (PoseArray in map or odom frame)
        self.sub = self.create_subscription(
            PoseArray,
            '/perception/craters',
            self.crater_callback,
            10,
        )
        self.pub = self.create_publisher(PointCloud2, '/perception/craters_cloud', 10)
        self.get_logger().info('CraterCostmapBridge active: /perception/craters -> /perception/craters_cloud')

    def crater_callback(self, msg: PoseArray):
        points = []
        for pose in msg.poses:
            cx = pose.position.x
            cy = pose.position.y
            # Use pose.position.z as custom radius if Damien encodes it (> 0.05m), else default 0.25m
            r = pose.position.z if pose.position.z > 0.05 else self.radius

            for i in range(self.ring_points):
                theta = (2.0 * math.pi * i) / self.ring_points
                px = cx + r * math.cos(theta)
                py = cy + r * math.sin(theta)
                points.append((px, py, self.obstacle_z))

        cloud = self.create_xyz_cloud(msg.header, points)
        self.pub.publish(cloud)

    def create_xyz_cloud(self, header: Header, points) -> PointCloud2:
        cloud = PointCloud2()
        cloud.header = header
        cloud.height = 1
        cloud.width = len(points)
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * len(points)
        cloud.is_dense = True

        buf = bytearray(cloud.row_step)
        for idx, (x, y, z) in enumerate(points):
            struct.pack_into('<fff', buf, idx * 12, x, y, z)
        cloud.data = bytes(buf)
        return cloud


def main(args=None):
    rclpy.init(args=args)
    node = CraterCostmapBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
