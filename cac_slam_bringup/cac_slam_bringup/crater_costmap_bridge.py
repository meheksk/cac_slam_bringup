import math
import struct
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseArray
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

class CraterCostmapBridge(Node):
    def __init__(self):
        super().__init__('crater_costmap_bridge')
        self.declare_parameter('target_frame', 'map')
        self.declare_parameter('default_crater_radius', 0.25)
        self.declare_parameter('max_crater_radius', 1.0)
        self.declare_parameter('z_is_radius', True)
        self.declare_parameter('ring_points', 24)
        self.declare_parameter('obstacle_height', 0.25)
        self.declare_parameter('publish_empty_cloud', True)      # 25cm virtual wall height for Nav2

        self.target_frame = self.get_parameter('target_frame').value
        self.radius = self.get_parameter('default_crater_radius').value
        self.max_radius = self.get_parameter('max_crater_radius').value
        self.z_is_radius = self.get_parameter('z_is_radius').value
        self.ring_points = self.get_parameter('ring_points').value
        self.obstacle_z = self.get_parameter('obstacle_height').value
        self.publish_empty = self.get_parameter('publish_empty_cloud').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self, spin_thread=True
        )

        # Subscribes to Damien's crater detections (PoseArray in map or odom frame)
        self.sub = self.create_subscription(
            PoseArray,
            '/perception/craters',
            self.crater_callback,
            10,
        )
        self.pub = self.create_publisher(PointCloud2, '/perception/craters_cloud', 10)
        self.get_logger().info('CraterCostmapBridge active: /perception/craters -> /perception/craters_cloud (target_frame={self.target_frame})')

    def _transform_point(self, x: float, y: float, z: float, tf) -> tuple:
        q = tf.transform.rotation
        qx, qy, qz, qw = q.x, q.y, q.z, q.w
        rot = np.array([
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ])
        tr = tf.transform.translation
        pt = rot @ np.array([x, y, z]) + np.array([tr.x, tr.y, tr.z])
        return float(pt[0]), float(pt[1]), float(pt[2])

    def crater_callback(self, msg: PoseArray):
        if len(msg.poses) == 0 and not self.publish_empty:
            return

        src_frame = msg.header.frame_id or self.target_frame
        need_tf = src_frame != self.target_frame and len(msg.poses) > 0
        tf = None

        if need_tf:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    src_frame,
                    Time.from_msg(msg.header.stamp),
                    timeout=Duration(seconds=0.05),
                )
            except TransformException:
                try:
                    tf = self.tf_buffer.lookup_transform(
                        self.target_frame, src_frame, Time()
                    )
                except TransformException as exc:
                    self.get_logger().warn(
                        f'Cannot transform craters from {src_frame} to {self.target_frame}: {exc}',
                        throttle_duration_sec=2.0,
                    )
                    return
        points = []
        for pose in msg.poses:
            px, py, pz = pose.position.x, pose.position.y, pose.position.z

            if self.z_is_radius and 0.05 < pz <= self.max_radius:
                r = pz
            else:
                r = self.radius

            if tf is not None:
                # If z is radius (not spatial Z), project center at z=0 in source frame
                src_z = 0.0 if self.z_is_radius else pz
                cx, cy, _ = self._transform_point(px, py, src_z, tf)
            else:
                cx, cy = px, py

            for i in range(self.ring_points):
                theta = (2.0 * math.pi * i) / self.ring_points
                points.append((
                    cx + r * math.cos(theta),
                    cy + r * math.sin(theta),
                    self.obstacle_z,
                ))
        out_header = Header()
        out_header.stamp = msg.header.stamp
        out_header.frame_id = self.target_frame
        cloud = self.create_xyz_cloud(out_header, points)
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
