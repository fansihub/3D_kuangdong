#!/usr/bin/env python3
import sys
import signal
import math
import os
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Int32, Int8
from nav_msgs.msg import OccupancyGrid
from PyQt5.QtWidgets import (QApplication, QWidget, QVBoxLayout, 
                             QLabel, QLineEdit, QPushButton, QHBoxLayout,
                             QGroupBox, QFormLayout, QFileDialog, QMessageBox)
from PyQt5.QtCore import (QThread, pyqtSignal, Qt, QCoreApplication, 
                          QPointF, QRectF, QTimer, QSize)
from PyQt5.QtGui import (QFont, QPainter, QColor, QPen, QBrush, 
                         QTransform, QImage, QPixmap, qRgb)  # 关键：添加qRgb导入

# ROS2节点线程类（新增阈值发布）
class ROS2NodeThread(QThread):
    area_signal = pyqtSignal(float)
    long_dist_signal = pyqtSignal(float)
    effect_p_signal = pyqtSignal(int)
    map_signal = pyqtSignal(OccupancyGrid)
    #  系统状态信号（传递给Qt界面）
    status_text_signal = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        rclpy.init(args=None)
        self.node = Node('qt_ros2_gui_node')

        # 订阅数据话题
        self.area_sub = self.node.create_subscription(
            Float32,
            'analyzer/area',
            self.area_callback,
            10
        )
        self.long_dist_sub = self.node.create_subscription(
            Float32,
            'analyzer/long_dist',
            self.long_dist_callback,
            10
        )
        self.effect_p_sub = self.node.create_subscription(
            Int32,
            'analyzer/effect_p',
            self.effect_p_callback,
            10
        )

        # 订阅map话题
        self.map_sub = self.node.create_subscription(
            OccupancyGrid,
            'map',
            self.map_callback,
            10
        )

        # 发布状态话题
        self.status_pub = self.node.create_publisher(
            Int8,
            'syst/status',
            10
        )
        
        #  阈值发布者（scan_filter/threshold）
        self.threshold_pub = self.node.create_publisher(
            Float32,
            'scan_filter/threshold',
            10
        )
        
        #  保存最新地图数据
        self.latest_map_data = None
        
        #  系统运行状态（用于同步界面显示）
        self.system_running = False

        self.node.get_logger().info("Qt ROS2 GUI Node started! (Windowed + Adaptive + Params + Export)")
        # 发布默认阈值
        self.publish_threshold(0.3)

    def run(self):
        rclpy.spin(self.node)

    def area_callback(self, msg):
        self.area_signal.emit(msg.data)

    def long_dist_callback(self, msg):
        self.long_dist_signal.emit(msg.data)

    def effect_p_callback(self, msg):
        self.effect_p_signal.emit(msg.data)

    def map_callback(self, msg):
        self.map_signal.emit(msg)
        # 保存最新地图数据
        self.latest_map_data = msg

    def publish_status(self, status):
        """发布系统状态，并更新界面显示文本"""
        msg = Int8()
        msg.data = status
        self.status_pub.publish(msg)
        
        # 更新运行状态并发送文本信号到界面
        if status == 1:
            self.system_running = True
            self.status_text_signal.emit("运行中")
            self.node.get_logger().info(f"Published syst/status: {status} (运行中)")
        else:
            self.system_running = False
            self.status_text_signal.emit("已停止")
            self.node.get_logger().info(f"Published syst/status: {status} (已停止)")
    
    #  发布阈值参数
    def publish_threshold(self, value):
        """发布scan_filter/threshold话题"""
        try:
            threshold = float(value)
            msg = Float32()
            msg.data = threshold
            self.threshold_pub.publish(msg)
            self.node.get_logger().info(f"Published scan_filter/threshold: {threshold}")
        except ValueError:
            self.node.get_logger().warn(f"无效的阈值: {value}，请输入数字")

    def stop_node(self):
        self.node.destroy_node()
        rclpy.shutdown()

# 自适应地图绘制控件（实时适配窗口大小）
class MapDisplayWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.map_data = None
        self.scale = 100.0
        self.offset_x = 0
        self.offset_y = 0

    def set_map_data(self, map_msg):
        """设置地图数据并计算自适应缩放"""
        self.map_data = map_msg
        self.calculate_scale_and_offset()
        self.update()

    def calculate_scale_and_offset(self):
        """根据当前控件大小计算地图缩放和偏移"""
        if not self.map_data:
            return
            
        info = self.map_data.info
        # 获取地图关键参数
        resolution = info.resolution
        map_width_m = info.width * resolution
        map_height_m = info.height * resolution
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y

        # 获取当前控件大小（实时更新）
        widget_width = self.width()
        widget_height = self.height()
        
        if widget_width == 0 or widget_height == 0:
            return

        # 计算自适应缩放（让地图占满控件，留5%边距）
        max_scale_x = (widget_width * 0.95) / (map_width_m if map_width_m > 0 else 1)
        max_scale_y = (widget_height * 0.95) / (map_height_m if map_height_m > 0 else 1)
        self.scale = max(max_scale_x, max_scale_y) if (max_scale_x > 0 and max_scale_y > 0) else 100.0

        # 计算居中偏移
        map_center_x_m = origin_x + map_width_m / 2
        map_center_y_m = origin_y + map_height_m / 2
        widget_center_x = widget_width / 2
        widget_center_y = widget_height / 2

        self.offset_x = widget_center_x - (map_center_x_m * self.scale)
        self.offset_y = widget_center_y - (map_center_y_m * self.scale)

    def resizeEvent(self, event):
        """控件大小变化时重新计算缩放和偏移"""
        super().resizeEvent(event)
        if self.map_data:
            self.calculate_scale_and_offset()
            self.update()

    def paintEvent(self, event):
        """绘制自适应大小的地图"""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        # 绘制背景
        painter.fillRect(self.rect(), QColor(240, 240, 240))

        if not self.map_data:
            painter.drawText(self.rect(), Qt.AlignCenter, "等待地图数据...")
            return

        info = self.map_data.info
        width = info.width
        height = info.height
        resolution = info.resolution
        origin_x = info.origin.position.x
        origin_y = info.origin.position.y
        data = self.map_data.data

        # 无轮廓，让栅格更紧凑
        painter.setPen(Qt.NoPen)

        # 遍历栅格绘制（自适应缩放）
        grid_pixel_size = resolution * self.scale
        for y in range(height):
            for x in range(width):
                idx = y * width + x
                if idx >= len(data):
                    continue
                value = data[idx]

                # 颜色规则（增强对比度）
                if value == -1:
                    brush = QBrush(QColor(150, 150, 150))
                elif value == 0:
                    brush = QBrush(QColor(255, 255, 255))
                else:
                    brush = QBrush(QColor(0, 0, 0))

                painter.setBrush(brush)

                # 精准坐标转换
                wx = origin_x + x * resolution
                wy = origin_y + (height - y - 1) * resolution
                
                px = wx * self.scale + self.offset_x
                py = wy * self.scale + self.offset_y

                # 绘制栅格（自适应控件大小）
                painter.drawRect(QRectF(px, py, grid_pixel_size, grid_pixel_size))

# Qt主界面类（全屏自适应 + 控制地图更新 + 关闭按钮在最右侧）
class ROS2QtGUI(QWidget):
    def __init__(self):
        super().__init__()
        self.screen_width = QApplication.desktop().screenGeometry().width()
        self.screen_height = QApplication.desktop().screenGeometry().height()
        self.init_ui()
        self.ros2_thread = ROS2NodeThread()
        # 绑定原有信号
        self.ros2_thread.area_signal.connect(self.update_area)
        self.ros2_thread.long_dist_signal.connect(self.update_long_dist)
        self.ros2_thread.effect_p_signal.connect(self.update_effect_p)
        self.ros2_thread.map_signal.connect(self.update_map)
        # 绑定系统状态文本信号
        self.ros2_thread.status_text_signal.connect(self.update_status_text)
        self.ros2_thread.start()

        #  阈值输入框文本变化定时器
        self.threshold_timer = QTimer()
        self.threshold_timer.setInterval(500)
        self.threshold_timer.timeout.connect(self.on_threshold_timeout)
        
        #  地图更新控制开关
        self.map_update_enabled = False

    def get_adaptive_font_size(self, base_size):
        """根据屏幕分辨率自适应字体大小"""
        # 以1920x1080为基准，按比例缩放
        base_res = 1920 * 1080
        current_res = self.screen_width * self.screen_height
        scale_factor = math.sqrt(current_res / base_res)
        return int(base_size * scale_factor)

    def init_ui(self):
        self.setWindowTitle('ROS2 Qt Data Monitor')
        self.resize(int(self.screen_width * 0.8), int(self.screen_height * 0.8))
        
        # 自适应字体设置
        base_font_size = self.get_adaptive_font_size(12)
        font = QFont()
        font.setPointSize(base_font_size)
        self.setFont(font)

        main_layout = QVBoxLayout()
        # 极小化边距，充分利用屏幕空间
        main_layout.setContentsMargins(
            int(self.screen_width * 0.01),  # 左：1%屏幕宽度
            int(self.screen_height * 0.01), # 上：1%屏幕高度
            int(self.screen_width * 0.01),  # 右：1%屏幕宽度
            int(self.screen_height * 0.01)  # 下：1%屏幕高度
        )
        main_layout.setSpacing(int(self.screen_height * 0.015))  # 垂直间距：1.5%屏幕高度

        # 顶部数值框区域（自适应布局）
        top_horizontal_layout = QHBoxLayout()
        top_horizontal_layout.setSpacing(int(self.screen_width * 0.02))  # 横向间距：2%屏幕宽度
        top_horizontal_layout.setAlignment(Qt.AlignTop)
        top_horizontal_layout.setContentsMargins(
            int(self.screen_width * 0.01),
            0,
            int(self.screen_width * 0.01),
            0
        )

        # Area单元（自适应大小）
        area_widget = self.create_value_widget(
            'Area (㎡)', 
            self.get_adaptive_font_size(14),
            self.get_adaptive_font_size(16),
            int(self.screen_height * 0.08),  # 高度：8%屏幕高度
            int(self.screen_width * 0.08)    # 最小宽度：8%屏幕宽度
        )
        self.area_edit = area_widget.findChild(QLineEdit)
        top_horizontal_layout.addWidget(area_widget)

        # Long Distance单元
        long_dist_widget = self.create_value_widget(
            'Long Dist (m)', 
            self.get_adaptive_font_size(14),
            self.get_adaptive_font_size(16),
            int(self.screen_height * 0.08),
            int(self.screen_width * 0.08)
        )
        self.long_dist_edit = long_dist_widget.findChild(QLineEdit)
        top_horizontal_layout.addWidget(long_dist_widget)

        # Effect P单元
        effect_p_widget = self.create_value_widget(
            'Effect P (count)', 
            self.get_adaptive_font_size(14),
            self.get_adaptive_font_size(16),
            int(self.screen_height * 0.08),
            int(self.screen_width * 0.08)
        )
        self.effect_p_edit = effect_p_widget.findChild(QLineEdit)
        top_horizontal_layout.addWidget(effect_p_widget)

        # 弹性空间，让数值框居中
        top_horizontal_layout.addStretch()
        
        main_layout.addLayout(top_horizontal_layout)

        # 中间区域：地图 + 右侧参数面板（自适应比例）
        middle_horizontal_layout = QHBoxLayout()
        middle_horizontal_layout.setSpacing(int(self.screen_width * 0.01))

        # 地图显示区域（占85%宽度）
        self.map_widget = MapDisplayWidget()
        middle_horizontal_layout.addWidget(self.map_widget, stretch=85)

        # 右侧参数面板（占15%宽度）
        param_panel = self.create_param_panel()
        middle_horizontal_layout.addWidget(param_panel, stretch=15)

        main_layout.addLayout(middle_horizontal_layout, stretch=95)

        # 底部按钮区域（自适应大小）
        btn_layout = QHBoxLayout()
        btn_layout.setAlignment(Qt.AlignCenter)
        btn_layout.setSpacing(int(self.screen_width * 0.02))
        
        # 按钮大小自适应
        btn_width = int(self.screen_width * 0.08)
        btn_height = int(self.screen_height * 0.08)
        btn_font_size = self.get_adaptive_font_size(20)

        self.start_btn = QPushButton('开始')
        self.start_btn.setMinimumSize(btn_width, btn_height)
        self.start_btn.setFont(QFont('Arial', btn_font_size))
        self.start_btn.clicked.connect(self.on_start_clicked)
        
        self.stop_btn = QPushButton('停止')
        self.stop_btn.setMinimumSize(btn_width, btn_height)
        self.stop_btn.setFont(QFont('Arial', btn_font_size))
        self.stop_btn.clicked.connect(self.on_stop_clicked)
        
        self.export_btn = QPushButton('导出地图')
        self.export_btn.setMinimumSize(btn_width, btn_height)
        self.export_btn.setFont(QFont('Arial', btn_font_size))
        self.export_btn.clicked.connect(self.export_map)
        
        self.close_btn = QPushButton('关闭')
        self.close_btn.setMinimumSize(btn_width, btn_height)
        self.close_btn.setFont(QFont('Arial', btn_font_size))
        self.close_btn.clicked.connect(self.close_application)
        
        # 按钮添加顺序：开始 → 停止 → 导出 → 关闭
        btn_layout.addWidget(self.start_btn)
        btn_layout.addWidget(self.stop_btn)
        btn_layout.addWidget(self.export_btn)
        btn_layout.addWidget(self.close_btn)
        main_layout.addLayout(btn_layout)

        self.setLayout(main_layout)

    def create_value_widget(self, title, title_font_size, value_font_size, height, min_width):
        """创建自适应的数值显示控件"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setAlignment(Qt.AlignCenter)
        layout.setSpacing(int(self.screen_height * 0.01))
        
        title_label = QLabel(title)
        title_label.setAlignment(Qt.AlignCenter)
        title_label.setFont(QFont('Arial', title_font_size, QFont.Bold))
        title_label.setMinimumHeight(int(height * 0.2))
        
        value_edit = QLineEdit()
        value_edit.setReadOnly(True)
        value_edit.setAlignment(Qt.AlignCenter)
        value_edit.setMinimumHeight(height)
        value_edit.setFont(QFont('Arial', value_font_size))
        value_edit.setStyleSheet(f"padding: {int(height * 0.1)}px;")
        
        layout.addWidget(title_label)
        layout.addWidget(value_edit)
        widget.setMinimumWidth(min_width)
        
        return widget

    def create_param_panel(self):
        """创建自适应的右侧参数面板"""
        panel = QWidget()
        panel.setStyleSheet("""
            QWidget {
                background-color: #f8f8f8;
                border-radius: 8px;
            }
        """)
        panel_layout = QVBoxLayout(panel)
        panel_layout.setContentsMargins(
            int(self.screen_width * 0.01),
            int(self.screen_height * 0.01),
            int(self.screen_width * 0.01),
            int(self.screen_height * 0.01)
        )
        panel_layout.setSpacing(int(self.screen_height * 0.02))
        # 面板最小宽度：屏幕宽度的12%
        panel.setMinimumWidth(int(self.screen_width * 0.12))

        # 自定义QGroupBox样式（自适应）
        group_box_style = f"""
            QGroupBox {{
                font-weight: bold;
                font-size: {self.get_adaptive_font_size(16)}px;
                color: #333333;
                border: 2px solid #dddddd;
                border-radius: 8px;
                margin-top: {int(self.screen_height * 0.01)}px;
                background-color: transparent;
            }}
            QGroupBox::title {{
                subcontrol-origin: margin;
                subcontrol-position: top center;
                padding: 0 {int(self.screen_width * 0.005)}px;
                background-color: #f8f8f8;
            }}
            QGroupBox QWidget {{
                background-color: transparent;
            }}
        """

        # 系统状态组
        status_group = QGroupBox("系统状态")
        status_group.setStyleSheet(group_box_style)
        status_layout = QVBoxLayout(status_group)
        status_layout.setContentsMargins(
            int(self.screen_width * 0.01),
            int(self.screen_height * 0.005),
            int(self.screen_width * 0.01),
            int(self.screen_height * 0.01)
        )
        status_layout.setSpacing(int(self.screen_height * 0.01))
        
        self.status_label = QLabel("已停止")
        status_font_size = self.get_adaptive_font_size(22)
        self.status_label.setFont(QFont('Arial', status_font_size, QFont.Bold))
        self.status_label.setAlignment(Qt.AlignCenter)
        self.status_label.setMinimumHeight(int(self.screen_height * 0.07))
        self.status_label.setStyleSheet("color: #e74c3c;")
        status_layout.addWidget(self.status_label)
        panel_layout.addWidget(status_group)

        # 阈值参数组
        threshold_group = QGroupBox("扫描过滤阈值")
        threshold_group.setStyleSheet(group_box_style)
        threshold_layout = QFormLayout(threshold_group)
        threshold_layout.setContentsMargins(
            int(self.screen_width * 0.01),
            int(self.screen_height * 0.005),
            int(self.screen_width * 0.01),
            int(self.screen_height * 0.01)
        )
        threshold_layout.setSpacing(int(self.screen_height * 0.015))
        
        # 阈值输入框（自适应）
        self.threshold_edit = QLineEdit()
        self.threshold_edit.setText("0.3")
        threshold_font_size = self.get_adaptive_font_size(18)
        self.threshold_edit.setFont(QFont('Arial', threshold_font_size))
        self.threshold_edit.setAlignment(Qt.AlignCenter)
        self.threshold_edit.setMinimumHeight(int(self.screen_height * 0.08))
        self.threshold_edit.setStyleSheet(f"""
            QLineEdit {{
                padding: {int(self.screen_height * 0.01)}px;
                border: 1px solid #cccccc;
                border-radius: 4px;
                background-color: white;
            }}
        """)
        self.threshold_edit.textChanged.connect(lambda: self.threshold_timer.start())
        
        threshold_label = QLabel("Threshold (m):")
        threshold_label.setFont(QFont('Arial', self.get_adaptive_font_size(14), QFont.Bold))
        threshold_layout.addRow(threshold_label, self.threshold_edit)
        panel_layout.addWidget(threshold_group)

        # 填充空白，自适应布局
        panel_layout.addStretch(1)

        return panel

    def resizeEvent(self, event):
        """窗口大小变化时更新界面（全屏状态下也能响应）"""
        super().resizeEvent(event)
        # 强制更新地图控件
        if hasattr(self, 'map_widget') and self.map_widget.map_data:
            self.map_widget.calculate_scale_and_offset()
            self.map_widget.update()

    def on_start_clicked(self):
        """开始按钮点击事件"""
        self.map_update_enabled = True
        self.ros2_thread.publish_status(1)

    def on_stop_clicked(self):
        """停止按钮点击事件"""
        self.map_update_enabled = False
        self.ros2_thread.publish_status(0)

    def close_application(self):
        """关闭应用程序"""
        self.close()

    def export_map(self):
        """导出地图数据到文件"""
        if self.ros2_thread.latest_map_data is None:
            QMessageBox.warning(self, "导出失败", "暂无地图数据可导出！", QMessageBox.Ok)
            return
        
        save_path, _ = QFileDialog.getSaveFileName(
            self,
            "保存地图",
            os.path.expanduser("~") + "/map.pgm",
            "PGM图像文件 (*.pgm);;所有文件 (*.*)"
        )
        
        if not save_path:
            return
        
        try:
            map_msg = self.ros2_thread.latest_map_data
            info = map_msg.info
            width = info.width
            height = info.height
            data = map_msg.data
            
            # 创建QImage对象
            image = QImage(width, height, QImage.Format_RGB888)
            
            # 填充图像数据
            for y in range(height):
                for x in range(width):
                    idx = y * width + x
                    if idx >= len(data):
                        r = g = b = 150
                    else:
                        val = data[idx]
                        if val == -1:
                            r = g = b = 150
                        elif val == 0:
                            r = g = b = 255
                        elif val >= 100:
                            r = g = b = 0
                        else:
                            gray = 255 - int(val * 2.55)
                            r = g = b = gray
                    
                    target_y = height - y - 1
                    if 0 <= target_y < height and 0 <= x < width:
                        image.setPixel(x, target_y, qRgb(r, g, b))
            
            # 保存PGM文件
            if not image.save(save_path, "PGM", 100):
                QMessageBox.critical(self, "导出失败", "无法保存PGM图像文件！", QMessageBox.Ok)
                return
            
            # 生成YAML文件
            yaml_path = os.path.splitext(save_path)[0] + ".yaml"
            yaml_content = f"""image: {os.path.basename(save_path)}
resolution: {info.resolution:.6f}
origin: [{info.origin.position.x:.6f}, {info.origin.position.y:.6f}, {info.origin.orientation.z:.6f}]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
width: {width}
height: {height}
"""
            
            with open(yaml_path, 'w', encoding='utf-8') as f:
                f.write(yaml_content)
            
            QMessageBox.information(
                self,
                "导出成功",
                f"地图已成功导出！\nPGM文件：{save_path}\nYAML文件：{yaml_path}",
                QMessageBox.Ok
            )
            
            self.ros2_thread.node.get_logger().info(f"地图导出成功：{save_path} 和 {yaml_path}")
            
        except Exception as e:
            QMessageBox.critical(self, "导出异常", f"导出地图时发生错误：{str(e)}", QMessageBox.Ok)
            self.ros2_thread.node.get_logger().error(f"地图导出失败：{str(e)}")

    def update_status_text(self, text):
        """更新系统状态文本和颜色"""
        self.status_label.setText(text)
        if text == "运行中":
            self.status_label.setStyleSheet(f"color: #2ecc71; font-weight: bold; font-size: {self.get_adaptive_font_size(22)}px;")
        else:
            self.status_label.setStyleSheet(f"color: #e74c3c; font-weight: bold; font-size: {self.get_adaptive_font_size(22)}px;")

    def on_threshold_timeout(self):
        """阈值输入框超时处理"""
        self.threshold_timer.stop()
        self.ros2_thread.publish_threshold(self.threshold_edit.text())

    def update_area(self, value):
        self.area_edit.setText(f"{value:.2f}")

    def update_long_dist(self, value):
        self.long_dist_edit.setText(f"{value:.2f}")

    def update_effect_p(self, value):
        self.effect_p_edit.setText(f"{value}")

    def update_map(self, map_msg):
        """仅当地图更新开关开启时更新地图"""
        if self.map_update_enabled:
            self.map_widget.set_map_data(map_msg)

    def closeEvent(self, event):
        """窗口关闭事件"""
        self.threshold_timer.stop()
        self.ros2_thread.stop_node()
        self.ros2_thread.quit()
        self.ros2_thread.wait()
        event.accept()

# 处理Ctrl+C信号
def handle_sigint(signal_num, frame):
    QCoreApplication.quit()

# 主函数
def main(args=None):
    signal.signal(signal.SIGINT, handle_sigint)
    
    app = QApplication(sys.argv)
    app.setQuitOnLastWindowClosed(True)
    
    gui = ROS2QtGUI()
    gui.show()
    
    sys.exit(app.exec_())

if __name__ == '__main__':
    main()
