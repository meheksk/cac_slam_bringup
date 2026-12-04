import math
import struct
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Quaternion, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from tf2_ros import TransformBroadcaster


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.w = math.cos(yaw * 0.5)
    q.z = math.sin(yaw * 0.5)
    return q


class MockRoverSensors(Node):
    def __init__(self):
        super().__init__('mock_rover_sensors')
        self.tf_broadcaster = TransformBroadcaster(self)

        self.odom_pub = self.create_publisher(Odometry, '/vio/odom', 10)
        self.aruco_pub = self.create_publisher(PoseWithCovarianceStamped, '/aruco/pose', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/raw', 10)

        self.left_img_pub = self.create_publisher(Image, '/stereo/left/image_rect_color', 10)
        self.right_img_pub = self.create_publisher(Image, '/stereo/right/image_rect_color', 10)
        self.left_info_pub = self.create_publisher(CameraInfo, '/stereo/left/camera_info', 10)
        self.right_info_pub = self.create_publisher(CameraInfo, '/stereo/right/camera_info', 10)

        self.x = 1.0
        self.y = 1.0
        self.yaw = 0.0
        self.vx = 0.15  # 0.15 m/s forward motion

        # Precompute a 320x240 RGB textured checkerboard pattern so RTAB-Map extracts visual features
        self.width = 320
        self.height = 240
        row_bytes = bytearray()
        for r in range(self.height):
            for c in range(self.width):
                val = 220 if ((r // 16) + (c // 16)) % 2 == 0 else 40
                row_bytes.extend([val, (val + 60) % 255, (255 - val)])
        self.img_data = bytes(row_bytes)

        self.fast_timer = self.create_timer(0.05, self.publish_fast_sensors)    # 20 Hz Odom/IMU
        self.stereo_timer = self.create_timer(0.10, self.publish_stereo_lidar)  # 10 Hz Stereo/LiDAR/ArUco
        self.get_logger().info('Mock CAC 2027 Rover Sensors active (VIO, LiDAR, Stereo, IMU, ArUco).')

    def publish_fast_sensors(self):
        now = self.get_clock().now().to_msg()
        dt = 0.05
        # Oscillate back and forth between x=1.0m and x=3.5m to test forward + reverse loop closure
        if self.x > 3.5:
            self.vx = -0.15
        elif self.x < 1.0:
            self.vx = 0.15
        self.x += self.vx * dt

        q = yaw_to_quaternion(self.yaw)

        # 1. Broadcast odom -> base_footprint TF
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

        # 2. Publish Damien's /vio/odom
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = self.vx
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.01
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.01
        odom.twist.covariance[35] = 0.01
        self.odom_pub.publish(odom)

        # 3. Publish raw IMU (/imu/raw)
        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = 'imu_link'
        imu.linear_acceleration.z = 9.81
        imu.orientation_covariance[0] = -1.0
        self.imu_pub.publish(imu)

    def publish_stereo_lidar(self):
        now = self.get_clock().now().to_msg()

        # 4. Publish Nithin's /scan (180 rays from -90 deg to +90 deg)
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = 'lidar_link'
        scan.angle_min = -math.pi / 2.0
        scan.angle_max = math.pi / 2.0
        num_rays = 180
        scan.angle_increment = (scan.angle_max - scan.angle_min) / (num_rays - 1)
        scan.range_min = 0.10
        scan.range_max = 10.0

                # Lidar position in map (mock assumes map == odom)
        lx = self.x + 0.50 * math.cos(self.yaw)
        ly = self.y + 0.50 * math.sin(self.yaw)

        ranges = []
        for i in range(num_rays):
            angle = scan.angle_min + i * scan.angle_increment
            wa = self.yaw + angle  # ray angle in map frame
            dx, dy = math.cos(wa), math.sin(wa)

            # Real arena walls: rectangle x in [0, 9], y in [0, 5]
            r = scan.range_max
            if dx > 1e-6:
                r = min(r, (9.0 - lx) / dx)
            elif dx < -1e-6:
                r = min(r, (0.0 - lx) / dx)
            if dy > 1e-6:
                r = min(r, (5.0 - ly) / dy)
            elif dy < -1e-6:
                r = min(r, (0.0 - ly) / dy)

            # Fake 35 cm boulder at (x=2.8, y=1.3) in map frame
            bx = 2.8 - lx
            by = 1.3 - ly
            dist_b = math.hypot(bx, by)
            ang_b = math.atan2(by, bx)
            diff = math.atan2(math.sin(wa - ang_b), math.cos(wa - ang_b))
            if abs(diff) < 0.12 and 0.3 < dist_b < r:
                r = dist_b

            ranges.append(float(r))
        scan.ranges = ranges
        self.scan_pub.publish(scan)

        # 5. Publish Nithin's /aruco/pose when near Starting Zone (x < 2.0m)
        if self.x < 2.0:
            aruco = PoseWithCovarianceStamped()
            aruco.header.stamp = now
            aruco.header.frame_id = 'map'
            aruco.pose.pose.position.x = self.x
            aruco.pose.pose.position.y = self.y
            aruco.pose.pose.orientation = yaw_to_quaternion(self.yaw)
            aruco.pose.covariance[0] = 0.02
            aruco.pose.covariance[7] = 0.02
            aruco.pose.covariance[35] = 0.03
            self.aruco_pub.publish(aruco)

        # 6. Publish synchronized Left/Right Stereo Images & CameraInfo
        for pub_img, pub_info, frame, tx in [
            (self.left_img_pub, self.left_info_pub, 'stereo_camera_link', 0.0),
            (self.right_img_pub, self.right_info_pub, 'stereo_camera_link', -0.12),  # 12cm baseline
        ]:
            img = Image()
            img.header.stamp = now
            img.header.frame_id = frame
            img.height = self.height
            img.width = self.width
            img.encoding = 'rgb8'
            img.step = self.width * 3
            img.data = self.img_data
            pub_img.publish(img)

            info = CameraInfo()
            info.header.stamp = now
            info.header.frame_id = frame
            info.width = self.width
            info.height = self.height
            fx = 260.0
            cx = self.width / 2.0
            cy = self.height / 2.0
            info.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
            info.p = [fx, 0.0, cx, fx * tx, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            pub_info.publish(info)


def main(args=None):
    rclpy.init(args=args)
    node = MockRoverSensors()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
