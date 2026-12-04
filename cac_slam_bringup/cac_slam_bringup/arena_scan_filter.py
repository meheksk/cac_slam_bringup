import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


class ArenaScanFilter(Node):
    """Drop LiDAR returns that land on/near the arena boundary (the walls).

    Each ray endpoint is transformed into the map frame; endpoints outside the
    arena rectangle shrunk by `margin` are set to +inf. Returns closer than
    `min_range` (rover's own body) are also dropped.
    """

    def __init__(self):
        super().__init__('arena_scan_filter')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('x_min', 0.0)
        self.declare_parameter('x_max', 9.0)
        self.declare_parameter('y_min', 0.0)
        self.declare_parameter('y_max', 5.0)
        self.declare_parameter('margin', 0.35)
        self.declare_parameter('min_range', 0.25)

        self.map_frame = self.get_parameter('map_frame').value
        margin = self.get_parameter('margin').value
        self.x_lo = self.get_parameter('x_min').value + margin
        self.x_hi = self.get_parameter('x_max').value - margin
        self.y_lo = self.get_parameter('y_min').value + margin
        self.y_hi = self.get_parameter('y_max').value - margin
        self.min_range = self.get_parameter('min_range').value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self, spin_thread=True
        )
        self.pub = self.create_publisher(LaserScan, 'scan_filtered', 10)
        self.sub = self.create_subscription(
            LaserScan, 'scan', self.on_scan, 10
        )

    def on_scan(self, msg):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame,
                msg.header.frame_id,
                Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.05),
            )
        except TransformException:
         try:
             tf = self.tf_buffer.lookup_transform(
                 self.map_frame,
                 msg.header.frame_id,
                 Time(),
             )
         except TransformException as exc:
             self.get_logger().warn(
                 f'No transform to {self.map_frame}, scan dropped: {exc}',
                 throttle_duration_sec=2.0,
             )
             return


        q = tf.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        rot = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
        tr = tf.transform.translation
        trans = np.array([tr.x, tr.y, tr.z])

        ranges = np.asarray(msg.ranges, dtype=np.float64)
        angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges >= msg.range_min)
        r = np.where(valid, ranges, 0.0)

        pts = np.vstack((r * np.cos(angles), r * np.sin(angles),
                         np.zeros_like(r)))
        pm = rot @ pts + trans[:, None]

        inside = ((pm[0] >= self.x_lo) & (pm[0] <= self.x_hi) &
                  (pm[1] >= self.y_lo) & (pm[1] <= self.y_hi))
        drop = valid & (~inside | (ranges < self.min_range))

        out = ranges.copy()
        out[drop] = np.inf
        msg.ranges = out.tolist()
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArenaScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()