#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Int32, Int8  #  消息类型
import numpy as np
import time
import math

class DirectLaserAnalyzer(Node):
    def __init__(self):
        super().__init__('direct_laser_analyzer')
        
        self.collection_duration = 1  # 激光分析时长间隔
        self.laser_topic = 'scan'  # 激光雷达话题
        self.range_min = 0.1  # 雷达最小有效距离
        self.range_max = 15.0  # 雷达最大有效距离
        self.min_valid_points = 5  # 最少有效点数
        
        #  运行状态标记（默认停止）
        self.is_running = False
        
        # 数据存储状态
        self.valid_points = set()  # 存储去重后的激光点坐标
        self.last_reset_time = time.time()
        self.retry_count = 0
        self.last_area = 0.0  # 上次面积，用于结果平滑
        self.last_max_len = 0.0  # 上次最长距离，用于结果平滑
        
        #  创建发布者
        self.area_pub = self.create_publisher(Float32, 'analyzer/area', 10)
        self.long_dist_pub = self.create_publisher(Float32, 'analyzer/long_dist', 10)
        self.effect_p_pub = self.create_publisher(Int32, 'analyzer/effect_p', 10)
        
        #  订阅syst/status话题（控制运行/停止）
        self.status_sub = self.create_subscription(
            Int8,
            'syst/status',
            self.status_callback,
            10
        )
        
        # 激光数据订阅
        self.laser_sub = self.create_subscription(
            LaserScan, self.laser_topic, self.laser_callback, 20)
        
        # 定时器（0.1秒触发一次）
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        self.get_logger().info(
            f'有效距离范围: {self.range_min}-{self.range_max}m | 每{self.collection_duration}秒分析一次')
        self.get_logger().info('等待syst/status话题指令（1=开始，0=停止）...')

    def status_callback(self, msg):
        """ 处理syst/status话题，更新运行状态"""
        if msg.data == 1:
            self.is_running = True
            self.get_logger().info('接收到开始指令，启动激光分析和数据发布')
            # 重置分析状态
            self.reset_analysis()
        elif msg.data == 0:
            self.is_running = False
            self.get_logger().info('接收到停止指令，停止激光分析和数据发布')
        else:
            self.get_logger().warn(f'无效的状态指令: {msg.data}，仅支持1(开始)或0(停止)')

    def laser_callback(self, msg):
        """激光数据处理：直接过滤+去重，无学习阶段"""
        # 仅当运行时才处理激光数据
        if not self.is_running:
            return
        
        if time.time() - self.last_reset_time > self.collection_duration + 2:
            return
        
        for i, dist in enumerate(msg.ranges):
            # 计算当前点角度
            angle = msg.angle_min + i * msg.angle_increment
            
            # 严格过滤
            if math.isinf(dist) or math.isnan(dist):
                continue
            if not (self.range_min <= dist <= self.range_max):
                continue
            
            x = round(dist * math.cos(angle), 3)
            y = round(dist * math.sin(angle), 3)
            self.valid_points.add((x, y))

    def remove_outliers(self, points):
        """基于中位数的异常值过滤（保持抗噪声能力）"""
        if len(points) < self.min_valid_points:
            return points
        
        points_np = np.array(points)
        x, y = points_np[:, 0], points_np[:, 1]
        
        # 中位数绝对偏差（MAD）
        x_median, y_median = np.median(x), np.median(y)
        x_mad = np.median(np.abs(x - x_median))
        y_mad = np.median(np.abs(y - y_median))
        
        # 保留在合理范围内的点
        x_valid = np.abs(x - x_median) <= 2 * x_mad if x_mad != 0 else np.ones_like(x, dtype=bool)
        y_valid = np.abs(y - y_median) <= 2 * y_mad if y_mad != 0 else np.ones_like(y, dtype=bool)
        
        return points_np[np.logical_and(x_valid, y_valid)].tolist()

    def calculate_metrics(self):
        """计算面积、最大长度、有效点数"""
        points = list(self.valid_points)
        # 检查有效点数，不足则重试
        if len(points) < self.min_valid_points:
            self.retry_count += 1
            if self.retry_count <= 2:
                self.get_logger().warn(f'有效点不足（{len(points)}/{self.min_valid_points}），重试第{self.retry_count}次')
                return None, None, len(points)
            self.get_logger().warn('重试失败，沿用上次结果')
            return self.last_area, self.last_max_len, len(points)
        
        clean_points = self.remove_outliers(points)
        if len(clean_points) < 3:  
            self.get_logger().warn('去噪后点数量不足，无法计算')
            return None, None, len(clean_points)
        
        # 计算最大长度
        x = [p[0] for p in clean_points]
        y = [p[1] for p in clean_points]
        max_x, min_x = max(x), min(x)
        max_y, min_y = max(y), min(y)
        current_max_len = max(max_x - min_x, max_y - min_y)
        
        # 计算凸包面积
        area = self.calculate_convex_hull_area(clean_points)
        
        # 结果平滑
        if self.last_area != 0.0 and self.last_max_len != 0.0:
            area = round((area + self.last_area) / 2, 2)
            current_max_len = round((current_max_len + self.last_max_len) / 2, 2)
        else:
            area = round(area, 2)
            current_max_len = round(current_max_len, 2)
        
        self.last_area = area
        self.last_max_len = current_max_len
        self.retry_count = 0
        
        # 返回面积、最大长度、有效点数
        return area, current_max_len, len(clean_points)

    def calculate_convex_hull_area(self, points):
        """凸包面积计算（保留核心功能，无修改）"""
        if len(points) < 3:
            return 0.0
        points_np = np.array(points)
        hull = self.convex_hull(points_np)
        n = len(hull)
        if n < 3:
            return 0.0
        area = 0.0
        for i in range(n):
            x1, y1 = hull[i]
            x2, y2 = hull[(i+1) % n]
            area += (x1 * y2 - x2 * y1)
        return abs(area) / 2.0

    def convex_hull(self, points):
        """Graham扫描法生成凸包（保留核心功能，无修改）"""
        points = np.unique(points, axis=0)
        if len(points) <= 2:
            return points.tolist()
        # 找最下方点
        min_idx = np.argmin(points[:, 1])
        p0 = points[min_idx]
        # 按极角排序
        angles = np.arctan2(points[:, 1] - p0[1], points[:, 0] - p0[0])
        points = points[np.argsort(angles)]
        # 扫描生成凸包
        stack = []
        for p in points:
            while len(stack) >= 2:
                a = np.array(stack[-2])
                b = np.array(stack[-1])
                c = np.array(p)
                cross = (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
                if cross <= 0:
                    stack.pop()
                else:
                    break
            stack.append(p.tolist())
        return stack

    def reset_analysis(self):
        """重置分析状态"""
        self.valid_points.clear()
        self.last_reset_time = time.time()

    def publish_metrics(self, area, max_length, effect_p):
        """ 发布计算结果到对应话题"""
        # 发布面积（Float32）
        area_msg = Float32()
        area_msg.data = area
        self.area_pub.publish(area_msg)
        
        # 发布最大长度（Float32）
        long_dist_msg = Float32()
        long_dist_msg.data = max_length
        self.long_dist_pub.publish(long_dist_msg)
        
        # 发布有效点数（Int32）
        effect_p_msg = Int32()
        effect_p_msg.data = effect_p
        self.effect_p_pub.publish(effect_p_msg)
        
        self.get_logger().info(
            f'发布结果 | 面积: {area} ㎡ | 最长距离: {max_length} 米 | 有效点数: {effect_p}')

    def timer_callback(self):
        """定时器回调：仅当运行时执行分析和发布"""
        #  仅当is_running=True时才执行
        if not self.is_running:
            return
        
        elapsed = time.time() - self.last_reset_time
        if elapsed < self.collection_duration:
            return
        
        # 计算结果
        area, max_length, effect_p = self.calculate_metrics()
        if area is None or max_length is None:
            self.last_reset_time += 2
            return
        
        # 发布结果
        self.publish_metrics(area, max_length, effect_p)
        
        # 重置
        self.reset_analysis()

def main(args=None):
    rclpy.init(args=args)
    node = DirectLaserAnalyzer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('节点终止')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()


