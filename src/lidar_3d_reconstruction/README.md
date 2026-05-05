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
control_mode = duty
duty_min_percent = 16.0
duty_center_percent = 50.0
duty_max_percent = 83.0
duty_step_percent = 1.0
calibrated_min_angle_deg = 0.0
calibrated_max_angle_deg = 270.0
```

这个 duty 扫描范围来自已经验证可正常转动的 `simple_pwm_270servo.py`。节点会把 `16%..83%`
作为舵机完整行程的校准范围，线性映射为 `0°..270°`。运行时只需要通过
`min_angle_deg/max_angle_deg` 输入要扫动的实际角度范围，节点会自动换算成对应 duty，
并发布到 `/servo/angle_deg`，供三维点云
重建使用。

节点也保留了 `pulse` 控制模式，可使用 `pulse_min_ms/pulse_max_ms` 按脉宽计算 duty。
但当前默认优先采用已实测正常的 `duty` 模式。

如果需要先给 270° 舵机做中点定位，可以使用 `center` 模式。它会输出 duty 范围中值，
例如当前 `16%..83%` 的中点按实测设置为 `50%`。

重要：25KG 舵机不要直接从 RDK 40pin 取电驱动。RDK 的 PWM 管脚只接信号线，
舵机电源应使用独立 5V-8.4V 大电流供电，并且舵机电源 GND 需要和 RDK GND 共地。

## 数据流

默认 `mode:=2d` 只启动雷达和 2D RViz：

```text
sllidar_node
  LaserScan: /scan
        |
        v
RViz LaserScan 显示
```

固定角度点云模式 `mode:=fixed_3d` 不启动舵机，点云节点直接使用 `fixed_angle_deg`：

```text
sllidar_node
  LaserScan: /scan
        |
        v
scan_to_pointcloud3d_node
  三维点云: /lidar_3d/points
        |
        v
RViz PointCloud2 显示
```

舵机扫描模式 `mode:=servo_3d` 会启动舵机节点，点云节点订阅角度话题：

```text
sllidar_node
  LaserScan: /scan
        |
        v
scan_to_pointcloud3d_node  <---  servo_sweep_node
  三维点云: /lidar_3d/points       角度: /servo/angle_deg
        |
        v
RViz PointCloud2 显示
```

如果需要启用过滤链路，加 `use_scan_filter:=true`。这时 `sllidar_node` 的原始
`scan` 会重映射到 `/a1_scan`，再由 `scan_filter_node` 发布过滤后的 `/scan`。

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

点云重建角度记为 `b`。角度可以来自 `/servo/angle_deg`，也可以来自固定参数
`fixed_angle_deg`。节点会把二维点绕指定轴旋转，例如默认绕 `Y` 轴：

```text
x' =  x * cos(b)
y' =  y
z' = -x * sin(b)
```

在舵机模式下，舵机持续从最小角度扫到最大角度，再反向扫回。每一帧二维扫描都会被
转换成一层三维点，多层点累积后形成三维点云。固定角度模式只使用一个角度，适合在
不驱动舵机时验证 `/scan` 到 `/lidar_3d/points` 的点云显示链路。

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

## 启动

默认只启动雷达和 2D RViz，不启动舵机，不生成 3D 点云：

```bash
cd ~/Desktop/Area_calculate
source install/setup.bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py
```

RViz 中显示的话题为：

```text
/scan
```

消息类型为：

```text
sensor_msgs/msg/LaserScan
```

固定角度生成点云，不启动舵机：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=fixed_3d \
  fixed_angle_deg:=135.0
```

舵机扫描生成 3D 点云：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  min_angle_deg:=75.0 \
  max_angle_deg:=195.0
```

3D 模式下 RViz 中显示的话题为：

```text
/lidar_3d/points
```

## 常用启动参数

### PWM 管脚

默认使用 BOARD 编号 33：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  pwm_pin:=33
```

请根据 RDK 官方 PWM 文档确认当前板卡可用 PWM 管脚。

### PWM 频率

当前 25KG 数字舵机参数表标注工作频率为 `333Hz`，工程默认使用：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  pwm_frequency_hz:=333.0
```

如果当前 RDK 型号的硬件 PWM 不支持该频率，`Hobot.GPIO.PWM` 可能会初始化失败。
这种情况下需要确认板卡 PWM 能力，或使用外部舵机驱动模块。

### PWM duty 扫描范围

当前默认 duty 范围和测试程序一致：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  control_mode:=duty \
  duty_min_percent:=16.0 \
  duty_center_percent:=50.0 \
  duty_max_percent:=83.0 \
  duty_step_percent:=1.0
```

节点会把这个 duty 范围作为完整行程校准。例如默认 `calibrated_min_angle_deg:=0.0`
和 `calibrated_max_angle_deg:=270.0` 时：

- `16%` 对应 `0°`
- `50%` 接近机械中点，约 `137°`
- `83%` 对应 `270°`

如果只想扫其中一段，不要改 `duty_min_percent/duty_max_percent`，直接改
`min_angle_deg/max_angle_deg`。例如 `35°..235°` 会换算为约 `24.7%..74.3%`，
不会再输出完整 `16%..83%`。

### 270° 舵机中点定位

中点 `135°`，可以把最小角和最大角设成同一个值：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  min_angle_deg:=135.0 \
  max_angle_deg:=135.0
```

第一次测试 `±135°` 时建议把 `duty_step_percent` 设小一些，并随时准备断电，避免舵机撞到机械限位。

如果只想扫中间 `35°..235°`，现在命令可以简化为：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  min_angle_deg:=35.0 \
  max_angle_deg:=235.0
```

如果只想扫中间 `±60°°`，现在命令可以简化为：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  min_angle_deg:=75.0 \
  max_angle_deg:=195.0
```


测试 `±100°` 时建议把 `duty_step_percent` 设小一些，并随时准备断电，避免舵机撞到机械限位。


### PWM 脉宽模式

如果后续确认舵机更适合按标准脉宽控制，可以切换到 `pulse` 模式：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  control_mode:=pulse \
  pulse_min_ms:=0.52 \
  pulse_max_ms:=2.52
```

### 扫描角度范围

例如以 270° 舵机中点附近为主，从 `75°` 扫到 `195°`：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  min_angle_deg:=75 \
  max_angle_deg:=195
```

### 扫描速度

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  duty_step_percent:=5.0 \
  step_period_sec:=0.25
```

含义：

- `duty_step_percent`：duty 模式下每次变化多少占空比
- `step_period_sec`：每次移动的时间间隔
- `step_deg`：pulse 模式下每次变化多少角度

扫描太快会导致点云层之间错位；扫描太慢会导致重建时间变长。

### 点云密度

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=fixed_3d \
  fixed_angle_deg:=135.0 \
  scan_stride:=2 \
  max_points:=250000
```

含义：

- `scan_stride`：每隔几个激光点取一个点，数值越大点云越稀疏
- `max_points`：最多保留多少个三维点

### 不驱动舵机，只测试 RViz 点云链路

如果不在 RDK 板子上，或者还没接舵机，优先使用固定角度模式：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=fixed_3d \
  fixed_angle_deg:=135.0
```

此模式不会启动舵机节点，也不会输出 PWM，用于检查 `/scan` 到 `/lidar_3d/points`
的转换链路。如果需要验证舵机角度话题到点云节点的链路，但不输出 PWM，可以用：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  dry_run:=true
```

### 距离过滤范围

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=fixed_3d \
  fixed_angle_deg:=135.0 \
  min_range_m:=0.10 \
  max_range_m:=8.0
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
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=servo_3d \
  invert_servo_angle:=true
```

如果雷达安装时本身有倾角，可以使用安装姿态补偿：

```bash
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=fixed_3d \
  fixed_angle_deg:=135.0 \
  mount_roll_deg:=0.0 \
  mount_pitch_deg:=0.0 \
  mount_yaw_deg:=0.0
```

## 常见问题

### 1. RViz 中没有点云

先确认当前启动模式是 `mode:=fixed_3d` 或 `mode:=servo_3d`。默认 `mode:=2d`
只显示 `/scan`，不会发布 `/lidar_3d/points`。

依次检查：

```bash
ros2 topic hz /scan
ros2 topic hz /lidar_3d/points
```

如果 `/scan` 没有数据，说明雷达或过滤节点没有工作。  
如果 `/scan` 有数据但 `/lidar_3d/points` 没有数据，检查距离过滤范围和节点日志。
在 `mode:=servo_3d` 下还需要检查角度话题：

```bash
ros2 topic echo /servo/angle_deg
```

如果 `/servo/angle_deg` 没有数据，说明舵机扫描节点没有工作；可以先用
`mode:=fixed_3d fixed_angle_deg:=135.0` 验证点云节点是否正常。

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
ros2 launch lidar_3d_reconstruction lidar_3d_reconstruction.launch.py \
  mode:=fixed_3d \
  fixed_angle_deg:=135.0 \
  scan_stride:=4 \
  max_points:=100000
```
