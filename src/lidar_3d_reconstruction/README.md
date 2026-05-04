# 二维激光雷达 + 一轴舵机三维点云重建说明

## 目标

本包用于把二维激光雷达安装在一轴舵机上，通过舵机改变激光扫描平面的角度，
把连续的二维 `LaserScan` 切片累积成三维 `PointCloud2`，并在 RViz 中显示类似
示例图片中的三维点云效果。

注意：这里实现的是三维点云重建，不是三维 SLAM，也不是网格模型重建。点云不会自动
做位姿估计、回环优化或表面补全。

## 参考硬件

- 二维激光雷达：当前工程使用 `sllidar_ros2`
- 一轴舵机：25KG 数字舵机，通过 RDK 40pin PWM 控制
- PWM SDK：参考 D-Robotics RDK 官方 PWM 文档  
  <https://developer.d-robotics.cc/rdk_doc/Basic_Application/01_40pin_user_sample/pwm>

官方 PWM 文档中的 Python 使用方式是 `Hobot.GPIO`：

```python
import Hobot.GPIO as GPIO

GPIO.setmode(GPIO.BOARD)
pwm = GPIO.PWM(output_pin, frequency)
pwm.start(duty_cycle)
pwm.ChangeDutyCycle(duty_cycle)
```

本包的 `servo_sweep_node` 按这个方式调用 PWM。

## 当前 25KG 舵机参数

根据舵机参数表，本工程按下面参数作为默认值：

| 参数 | 数值 |
| --- | --- |
| 工作电压 | 4.8V - 8.4V |
| 工作频率 | 333Hz |
| 中位脉宽 | 1520us |
| 死区宽度 | 2us |
| 空载速度 | 0.10s/60° @ 4.8V，0.08s/60° @ 6.0V，0.07s/60° @ 7.4V，0.06s/60° @ 8.4V |
| 堵转扭矩 | 20kg.cm @ 4.8V，22kg.cm @ 6.0V，25kg.cm @ 7.4V，26kg.cm @ 8.4V |

代码默认设置为：

```text
pwm_frequency_hz = 333.0
pulse_min_ms = 0.52
pulse_max_ms = 2.52
```

这样 90° 中位对应约 `1.52ms`，即舵机参数表中的 `1520us`。

重要：25KG 舵机不要直接从 RDK 40pin 取电驱动。RDK 的 PWM 管脚只接信号线，
舵机电源应使用独立 5V-8.4V 大电流供电，并且舵机电源 GND 需要和 RDK GND 共地。

## 数据流

```text
sllidar_node
  原始 LaserScan: /a1_scan
        |
        v
scan_filter_node
  过滤后 LaserScan: /scan
        |
        v
scan_to_pointcloud3d_node  <---  servo_sweep_node
  三维点云: /lidar_3d/points       舵机角度: /servo/angle_deg
        |
        v
RViz PointCloud2 显示
```

`lidar_3d_reconstruction.launch.py` 中已经把雷达原始 `scan` 重映射为 `a1_scan`，
然后由 `scan_filter_node` 输出过滤后的 `/scan`。

## 三维重建原理

二维激光雷达每个点可以表示为：

```text
x = r * cos(a)
y = r * sin(a)
z = 0
```

其中：

- `r` 是雷达测距
- `a` 是二维扫描角度

舵机当前角度记为 `b`。节点会把二维点绕指定轴旋转，例如默认绕 `Y` 轴：

```text
x' =  x * cos(b)
y' =  y
z' = -x * sin(b)
```

舵机持续从最小角度扫到最大角度，再反向扫回。每一帧二维扫描都会被转换成一层三维点，
多层点累积后形成三维点云。

如果实际安装方向不同，可以通过参数调整：

- `servo_axis:=x`
- `servo_axis:=y`
- `servo_axis:=z`

默认值是 `servo_axis:=y`。

## 编译

在工程根目录执行：

```bash
cd ~/Desktop/Area_calculate
colcon build --packages-select lidar_3d_reconstruction
source install/setup.bash
```

当前工程不建议使用 `--symlink-install`。

## 启动三维点云重建

默认启动雷达、扫描过滤、舵机扫描、点云重建和 RViz：

```bash
cd ~/Desktop/Area_calculate
source install/setup.bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py
```

RViz 中显示的话题为：

```text
/lidar_3d/points
```

消息类型为：

```text
sensor_msgs/msg/PointCloud2
```

## 常用启动参数

### PWM 管脚

默认使用 BOARD 编号 33：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py pwm_pin:=33
```

请根据 RDK 官方 PWM 文档确认当前板卡可用 PWM 管脚。

### PWM 频率

当前 25KG 数字舵机参数表标注工作频率为 `333Hz`，工程默认使用：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py pwm_frequency_hz:=333.0
```

如果当前 RDK 型号的硬件 PWM 不支持该频率，`Hobot.GPIO.PWM` 可能会初始化失败。
这种情况下需要确认板卡 PWM 能力，或使用外部舵机驱动模块。

### PWM 脉宽范围

当前默认脉宽范围：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py pulse_min_ms:=0.52 pulse_max_ms:=2.52
```

这个范围让 90° 中位落在约 `1.52ms`。如果实际舵机行程偏小或撞机械限位，需要先缩小
扫描角度范围，不要盲目扩大脉宽范围。

### 扫描角度范围

例如从 -60 度扫到 60 度：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py min_angle_deg:=-60 max_angle_deg:=60
```

### 扫描速度

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py step_deg:=1.0 step_period_sec:=0.08
```

含义：

- `step_deg`：每次移动多少度
- `step_period_sec`：每次移动的时间间隔

扫描太快会导致点云层之间错位；扫描太慢会导致重建时间变长。

### 点云密度

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py scan_stride:=2 max_points:=250000
```

含义：

- `scan_stride`：每隔几个激光点取一个点，数值越大点云越稀疏
- `max_points`：最多保留多少个三维点

### 不驱动舵机，只测试 RViz 点云链路

如果不在 RDK 板子上，或者还没接舵机，可以使用 dry-run：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py dry_run:=true
```

此模式不会输出 PWM，只会发布模拟的舵机角度，用于检查 `/scan` 到 `/lidar_3d/points`
的转换链路。

### 距离过滤范围

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py min_range_m:=0.10 max_range_m:=8.0
```

距离太近或太远的点会被丢弃，避免把噪声累积进三维点云。

## 单独运行节点

舵机扫描节点：

```bash
ros2 run lidar_3d_reconstruction servo_sweep_node
```

二维激光转三维点云节点：

```bash
ros2 run lidar_3d_reconstruction scan_to_pointcloud3d_node
```

## 调试命令

查看舵机角度：

```bash
ros2 topic echo /servo/angle_deg
```

查看点云话题是否存在：

```bash
ros2 topic list | grep lidar_3d
```

查看点云发布频率：

```bash
ros2 topic hz /lidar_3d/points
```

查看雷达数据是否存在：

```bash
ros2 topic hz /scan
```

## 安装方向校准

如果 RViz 中的点云方向不对，优先调整下面几个参数：

```bash
servo_axis:=x
servo_axis:=y
servo_axis:=z
```

如果上下方向反了，可以先尝试：

```bash
servo_axis:=y
```

改为：

```bash
servo_axis:=x
```

如果角度正负反了，可以在 `scan_to_pointcloud3d_node` 中把
`invert_servo_angle` 参数设置为 `true`：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py invert_servo_angle:=true
```

如果雷达安装时本身有倾角，可以使用安装姿态补偿：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mount_roll_deg:=0.0 \
  mount_pitch_deg:=0.0 \
  mount_yaw_deg:=0.0
```

## 常见问题

### 1. RViz 中没有点云

依次检查：

```bash
ros2 topic hz /scan
ros2 topic echo /servo/angle_deg
ros2 topic hz /lidar_3d/points
```

如果 `/scan` 没有数据，说明雷达或过滤节点没有工作。  
如果 `/servo/angle_deg` 没有数据，说明舵机扫描节点没有工作。  
如果前两个都有而 `/lidar_3d/points` 没有数据，检查距离过滤范围和节点日志。

### 2. 舵机不动但角度话题有数据

常见原因：

- 当前不是 RDK 板卡环境，无法导入 `Hobot.GPIO`
- PWM 管脚编号不对
- 舵机供电不足
- PWM 频率不被板卡或舵机支持
- 舵机信号线没有接到支持 PWM 的管脚

### 3. 点云像扇形或方向不对

这是安装坐标系不匹配导致的。调整 `servo_axis`，必要时再增加安装角度补偿参数。

### 4. 点云太密导致 RViz 卡顿

增大 `scan_stride` 或减小 `max_points`：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py scan_stride:=4 max_points:=100000
```
