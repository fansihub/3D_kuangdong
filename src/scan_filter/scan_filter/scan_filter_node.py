#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32  # 导入Float32消息类型，用于接收阈值

class ScanFilterNode(Node):
    """
    激光雷达数据过滤节点：过滤掉距离小于设定阈值的扫描点，发布过滤后的数据
    阈值通过订阅/scan_filter/threshold话题动态获取，默认值为0.3米
    """
    def __init__(self):
        super().__init__('scan_filter_node')
        
        # 初始化过滤阈值（默认0.3米）
        self.filter_threshold = 0.3
        
        # 订阅原始scan话题
        self.scan_subscriber = self.create_subscription(
            LaserScan,
            'a1_scan',
            self.scan_callback,
            10  # QoS深度
        )
        
        # 发布过滤后的scan话题
        self.filtered_scan_publisher = self.create_publisher(
            LaserScan,
            'scan',
            10
        )
        
        #  订阅过滤阈值话题
        self.threshold_subscriber = self.create_subscription(
            Float32,
            '/scan_filter/threshold',
            self.threshold_callback,
            10  # QoS深度
        )
        
        self.get_logger().info(f"Scan Filter Node has been started. Initial filter threshold: {self.filter_threshold}m")

    def threshold_callback(self, msg: Float32):
        """
        接收过滤阈值更新的回调函数
        :param msg: Float32类型的阈值消息
        """
        # 验证阈值有效性（避免负数或过大的值）
        if msg.data > 0 and msg.data < 10.0:  # 限制阈值范围0~10米，可根据需求调整
            self.filter_threshold = msg.data
            self.get_logger().info(f"Filter threshold updated to: {self.filter_threshold}m")
        else:
            self.get_logger().warn(f"Ignored invalid threshold value: {msg.data}m (must be 0~10m)")

    def scan_callback(self, msg: LaserScan):
        """
        处理接收到的激光扫描数据
        :param msg: 原始LaserScan消息
        """
        # 创建新的LaserScan消息，复制原始消息的所有字段
        filtered_msg = LaserScan()
        filtered_msg.header = msg.header  # 保持时间戳和坐标系
        filtered_msg.angle_min = msg.angle_min  # 扫描起始角度
        filtered_msg.angle_max = msg.angle_max  # 扫描结束角度
        filtered_msg.angle_increment = msg.angle_increment  # 角度增量
        filtered_msg.time_increment = msg.time_increment  # 时间增量
        filtered_msg.scan_time = msg.scan_time  # 扫描周期
        filtered_msg.range_min = self.filter_threshold  # 更新最小有效距离（使用动态阈值）
        filtered_msg.range_max = msg.range_max  # 最大有效距离
        
        # 过滤距离数据：保留>=当前阈值的点
        filtered_ranges = []
        for range_val in msg.ranges:
            # 检查距离是否有效且大于阈值（排除nan值）
            if range_val >= self.filter_threshold and not (range_val != range_val):
                filtered_ranges.append(range_val)
            else:
                # 无效点设为0（或可设为msg.range_max，根据需求调整）
                filtered_ranges.append(0.0)
        
        # 更新过滤后的距离数据
        filtered_msg.ranges = filtered_ranges
        # 保留原始的强度数据（如果不需要可注释）
        filtered_msg.intensities = msg.intensities
        
        # 发布过滤后的消息
        self.filtered_scan_publisher.publish(filtered_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ScanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Scan Filter Node is shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()


