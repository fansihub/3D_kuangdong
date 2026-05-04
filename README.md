# Area_calculate 工程说明指导

## 工程简介

本工程是一个基于 ROS2 的激光雷达建图与面积分析工程。启动后会依次运行雷达驱动、
激光数据过滤、Cartographer 建图、地图分析以及 Qt 图形界面节点。

主要启动脚本为：

- `xfce.sh`：适用于 XFCE 桌面环境，使用 `xfce4-terminal` 分窗口启动各个 ROS2 节点。
- `run.sh`：旧启动脚本，使用 `gnome-terminal`。如果系统没有安装 `gnome-terminal`，
  会出现 `gnome-terminal: command not found`。
- `clear.sh`：清理脚本，按实际需要使用。

## 工程目录

```text
Area_calculate/
├── src/
│   ├── sllidar_ros2/          # 思岚雷达 ROS2 驱动
│   ├── scan_filter/           # 激光扫描数据过滤节点
│   ├── cartographer_ldlidar/  # Cartographer 激光建图相关配置
│   ├── map_analyzer/          # 地图分析节点
│   └── qt_ros2_gui/           # Qt 图形界面节点
├── xfce.sh                    # XFCE 环境启动脚本
├── run.sh                     # GNOME Terminal 环境启动脚本
├── clear.sh                   # 清理脚本
└── README.md                  # 工程说明指导
```

## 编译方法

进入工程根目录：

```bash
cd ~/Desktop/Area_calculate
```

正常编译：

```bash
colcon build
```

编译完成后加载工作空间环境：

```bash
source install/setup.bash
```

如果之前编译失败过，建议清理后重新编译：

```bash
rm -rf build install log
colcon build
source install/setup.bash
```

注意：当前环境下不建议使用 `--symlink-install` 编译本工程，否则
`qt_ros2_gui` 可能因为 Python editable 安装参数问题编译失败。

## 启动方法

如果当前系统使用 XFCE 桌面环境，推荐运行：

```bash
cd ~/Desktop/Area_calculate
source install/setup.bash
./xfce.sh
```

`xfce.sh` 会依次启动以下命令：

```bash
ros2 launch sllidar_ros2 sllidar_a1_launch.py
ros2 run scan_filter scan_filter_node
ros2 launch cartographer_ldlidar cartographer_pure_laser.launch.py
ros2 run map_analyzer fixed_map_analyzer
ros2 run qt_ros2_gui qt_ros2_gui_node
```

如果使用 `run.sh`，需要系统中存在 `gnome-terminal`。否则请改用 `xfce.sh`。


也可以单独启动 GUI 节点验证：

```bash
ros2 run qt_ros2_gui qt_ros2_gui_node
```

## 常见问题

### 1. `Package 'qt_ros2_gui' not found`

如果出现：

```text
Package 'qt_ros2_gui' not found
```

或者：

```text
importlib.metadata.PackageNotFoundError: No package metadata was found for qt_ros2_gui
[ros2run]: Process exited with failure 1
```

通常说明 `qt_ros2_gui` 没有成功编译安装，或者当前终端没有加载工程环境。

处理方法：

```bash
cd ~/Desktop/Area_calculate
rm -rf build install log
colcon build
source install/setup.bash
ros2 pkg list | grep qt_ros2_gui
```

### 2. `error: option --editable not recognized`

如果使用下面的命令编译：

```bash
colcon build --symlink-install
```

可能出现：

```text
error: option --editable not recognized
```

原因是 `qt_ros2_gui` 是 `ament_python` 包，当前环境下 `--symlink-install`
会触发 Python editable/develop 安装流程，并向 `setup.py` 传入不被支持的
`--editable` 参数，导致编译失败。

解决方法是不要使用 `--symlink-install`：

```bash
colcon build
source install/setup.bash
```

### 3. `gnome-terminal: command not found`

如果运行 `run.sh` 时出现：

```text
gnome-terminal: command not found
```

说明系统中没有 `gnome-terminal`。当前工程已经提供 `xfce.sh`，可以改用：

```bash
./xfce.sh
```

或者安装 `gnome-terminal` 后继续使用 `run.sh`。

## 推荐使用流程

日常使用时，推荐按下面顺序操作：

```bash
cd ~/Desktop/Area_calculate
colcon build
source install/setup.bash
./xfce.sh
```
