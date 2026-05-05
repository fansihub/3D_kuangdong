#!/usr/bin/env python3
import math
import struct

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32


class ScanToPointCloud3DNode(Node):
    """Project 2D LaserScan slices into an accumulated 3D PointCloud2."""

    def __init__(self):
        super().__init__('scan_to_pointcloud3d_node')

        self.declare_parameter('scan_topic', 'scan')
        self.declare_parameter('angle_source', 'topic')
        self.declare_parameter('angle_topic', 'servo/angle_deg')
        self.declare_parameter('fixed_angle_deg', 0.0)
        self.declare_parameter('cloud_topic', 'lidar_3d/points')
        self.declare_parameter('frame_id', 'laser_3d_frame')
        self.declare_parameter('servo_axis', 'y')
        self.declare_parameter('invert_servo_angle', False)
        self.declare_parameter('servo_angle_offset_deg', 0.0)
        self.declare_parameter('mount_roll_deg', 0.0)
        self.declare_parameter('mount_pitch_deg', 0.0)
        self.declare_parameter('mount_yaw_deg', 0.0)
        self.declare_parameter('min_range_m', 0.10)
        self.declare_parameter('max_range_m', 8.0)
        self.declare_parameter('scan_stride', 1)
        self.declare_parameter('max_points', 250000)
        self.declare_parameter('publish_period_sec', 0.2)

        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.angle_source = str(self.get_parameter('angle_source').value).lower()
        self.angle_topic = str(self.get_parameter('angle_topic').value)
        self.fixed_angle_deg = float(self.get_parameter('fixed_angle_deg').value)
        self.cloud_topic = str(self.get_parameter('cloud_topic').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.servo_axis = str(self.get_parameter('servo_axis').value).lower()
        self.invert_servo_angle = bool(self.get_parameter('invert_servo_angle').value)
        self.servo_angle_offset_deg = float(self.get_parameter('servo_angle_offset_deg').value)
        self.mount_roll_deg = float(self.get_parameter('mount_roll_deg').value)
        self.mount_pitch_deg = float(self.get_parameter('mount_pitch_deg').value)
        self.mount_yaw_deg = float(self.get_parameter('mount_yaw_deg').value)
        self.min_range_m = float(self.get_parameter('min_range_m').value)
        self.max_range_m = float(self.get_parameter('max_range_m').value)
        self.scan_stride = max(1, int(self.get_parameter('scan_stride').value))
        self.max_points = max(1, int(self.get_parameter('max_points').value))
        self.publish_period_sec = float(self.get_parameter('publish_period_sec').value)

        if self.servo_axis not in ('x', 'y', 'z'):
            raise ValueError('servo_axis must be x, y, or z')
        if self.angle_source not in ('topic', 'fixed'):
            raise ValueError('angle_source must be topic or fixed')

        self.latest_angle_deg = None
        self.last_angle_wait_warn_time = 0.0
        self.points = []

        self.angle_sub = None
        if self.angle_source == 'topic':
            self.angle_sub = self.create_subscription(
                Float32,
                self.angle_topic,
                self.angle_callback,
                10,
            )
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            10,
        )
        self.cloud_pub = self.create_publisher(PointCloud2, self.cloud_topic, 10)
        self.timer = self.create_timer(self.publish_period_sec, self.publish_cloud)

        self.get_logger().info(
            '3D reconstruction started | scan=%s | angle_source=%s | angle_topic=%s | '
            'fixed_angle=%.1f | cloud=%s | axis=%s | frame=%s'
            % (
                self.scan_topic,
                self.angle_source,
                self.angle_topic,
                self.fixed_angle_deg,
                self.cloud_topic,
                self.servo_axis,
                self.frame_id,
            )
        )

    def angle_callback(self, msg):
        self.latest_angle_deg = float(msg.data)

    def scan_callback(self, msg):
        angle_deg = self._get_angle_deg()
        if angle_deg is None:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self.last_angle_wait_warn_time > 3.0:
                self.get_logger().warn('Waiting for angle topic before accepting LaserScan...')
                self.last_angle_wait_warn_time = now
            return

        angle_deg += self.servo_angle_offset_deg
        if self.invert_servo_angle:
            angle_deg = -angle_deg

        servo_rad = math.radians(angle_deg)
        mount_rotation = self._rotation_matrix_from_rpy(
            math.radians(self.mount_roll_deg),
            math.radians(self.mount_pitch_deg),
            math.radians(self.mount_yaw_deg),
        )

        new_points = []
        for i in range(0, len(msg.ranges), self.scan_stride):
            distance = msg.ranges[i]
            if math.isnan(distance) or math.isinf(distance):
                continue
            if distance < self.min_range_m or distance > self.max_range_m:
                continue

            scan_angle = msg.angle_min + i * msg.angle_increment
            point = (
                distance * math.cos(scan_angle),
                distance * math.sin(scan_angle),
                0.0,
            )
            point = self._apply_matrix(mount_rotation, point)
            point = self._rotate_about_axis(point, servo_rad, self.servo_axis)
            intensity = float(angle_deg)
            new_points.append((point[0], point[1], point[2], intensity))

        if not new_points:
            return

        self.points.extend(new_points)
        if len(self.points) > self.max_points:
            self.points = self.points[-self.max_points:]

    def _get_angle_deg(self):
        if self.angle_source == 'fixed':
            return self.fixed_angle_deg
        return self.latest_angle_deg

    def publish_cloud(self):
        if not self.points:
            return

        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.height = 1
        msg.width = len(self.points)
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = False
        msg.data = b''.join(struct.pack('<ffff', *point) for point in self.points)
        self.cloud_pub.publish(msg)

    @staticmethod
    def _rotate_about_axis(point, angle, axis):
        x, y, z = point
        c = math.cos(angle)
        s = math.sin(angle)

        if axis == 'x':
            return x, y * c - z * s, y * s + z * c
        if axis == 'y':
            return x * c + z * s, y, -x * s + z * c
        return x * c - y * s, x * s + y * c, z

    @staticmethod
    def _rotation_matrix_from_rpy(roll, pitch, yaw):
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)

        return (
            (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr),
        )

    @staticmethod
    def _apply_matrix(matrix, point):
        x, y, z = point
        return (
            matrix[0][0] * x + matrix[0][1] * y + matrix[0][2] * z,
            matrix[1][0] * x + matrix[1][1] * y + matrix[1][2] * z,
            matrix[2][0] * x + matrix[2][1] * y + matrix[2][2] * z,
        )


def main(args=None):
    rclpy.init(args=args)
    node = ScanToPointCloud3DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
