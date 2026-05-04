# Area_calculate 工程说明指导

## 工程简介

本工程是一个基于 ROS2 的激光雷达建图与面积分析工程。启动后会依次运行雷达驱动、
激光数据过滤、Cartographer 建图、地图分析以及 Qt 图形界面节点。

工程中另有一个独立的三维点云重建包 `lidar_3d_reconstruction`，用于“二维激光雷达
+ 一轴舵机”的三维点云扫描，并在 RViz 中显示 `/lidar_3d/points`。详细说明见：

[src/lidar_3d_reconstruction/README.md](src/lidar_3d_reconstruction/README.md)

主要启动方式为：

- `area_calculate.launch.py`：推荐方式，使用一个 ROS2 launch 文件启动整个工程。
- `xfce.sh`：备用方式，适用于 XFCE 桌面环境，使用 `xfce4-terminal` 分窗口启动各个 ROS2 节点。
- `run.sh`：旧启动脚本，使用 `gnome-terminal`。如果系统没有安装 `gnome-terminal`，
  会出现 `gnome-terminal: command not found`。
- `clear.sh`：清理脚本，按实际需要使用。

## 工程目录

```text
Area_calculate/
├── src/
│   ├── sllidar_ros2/          # 思岚雷达 ROS2 驱动
│   ├── scan_filter/           # 激光扫描数据过滤节点
│   ├── cartographer_ldlidar/  # Cartographer 激光建图配置和总启动 launch
│   ├── lidar_3d_reconstruction/ # 二维雷达 + 舵机三维点云重建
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

推荐使用统一 launch 文件启动整个工程：

```bash
cd ~/Desktop/Area_calculate
source install/setup.bash
ros2 launch cartographer_ldlidar area_calculate.launch.py
```

这个 launch 文件会启动以下节点：

```bash
sllidar_ros2/sllidar_node
scan_filter/scan_filter_node
cartographer_ros/cartographer_node
cartographer_ros/cartographer_occupancy_grid_node
map_analyzer/fixed_map_analyzer
qt_ros2_gui/qt_ros2_gui_node
```

关闭工程时，在启动命令所在终端按 `Ctrl+C` 即可统一停止，不需要逐个关闭多个终端窗口。

如果需要同时启动 RViz，可以加参数：

```bash
ros2 launch cartographer_ldlidar area_calculate.launch.py rviz:=true
```

### 备用启动方式

如果仍然希望每个节点单独打开一个终端窗口，可以使用：

```bash
./xfce.sh
```

如果使用 `run.sh`，需要系统中存在 `gnome-terminal`。否则会出现
`gnome-terminal: command not found`。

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

### 4. 统一 launch 修改后没有生效

如果修改了 `area_calculate.launch.py`、其他 launch 文件或配置文件，需要重新编译并
重新加载工作空间环境：

```bash
cd ~/Desktop/Area_calculate
colcon build
source install/setup.bash
ros2 launch cartographer_ldlidar area_calculate.launch.py
```

## 推荐使用流程

日常使用时，推荐按下面顺序操作：

```bash
cd ~/Desktop/Area_calculate
colcon build
source install/setup.bash
ros2 launch cartographer_ldlidar area_calculate.launch.py
```
