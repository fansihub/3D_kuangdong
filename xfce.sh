#!/bin/bash

# 获取当前目录（避免在子 shell 中 pwd 失效）
CURRENT_DIR="$(pwd)"

cmds=(
    "ros2 launch sllidar_ros2 sllidar_a1_launch.py"
    "ros2 run scan_filter scan_filter_node"
    "ros2 launch cartographer_ldlidar cartographer_pure_laser.launch.py"
    "ros2 run map_analyzer fixed_map_analyzer"
    "ros2 run qt_ros2_gui qt_ros2_gui_node"
)
cd ~/Desktop/Area_calculate/
for cmd in "${cmds[@]}"; do
    echo "Current CMD: $cmd"
    xfce4-terminal \
        --disable-server \
        --title="ROS2: $(echo "$cmd" | cut -d' ' -f1-2)" \
        --command="bash -c 'cd \"$CURRENT_DIR\" && source install/setup.bash && $cmd; exec bash'" \
        &
    sleep 0.2
done

while pgrep -f "ros2" > /dev/null; do sleep 5; done
