#!/bin/bash


cmds=(  
    "ros2 launch sllidar_ros2 sllidar_a1_launch.py "  
    "ros2 run scan_filter scan_filter_node"
    "ros2 launch cartographer_ldlidar cartographer_pure_laser.launch.py"
    "ros2 run map_analyzer fixed_map_analyzer"                   
    "ros2 run qt_ros2_gui qt_ros2_gui_node"
	 )

#"ros2 launch pcd2pgm pcd2pgm.launch.py"

# "ros2 launch octomap_server2 octomap_server_launch.py"
for cmd in "${cmds[@]}"
do
	echo Current CMD : "$cmd"
	gnome-terminal -x bash -c "cd $(pwd);source install/setup.bash;$cmd;exec bash;"
	sleep 0.2 
done

# gnome-terminal -x bash -c