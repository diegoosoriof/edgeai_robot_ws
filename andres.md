
## Run 
```bash
pixi shell
colcon build --symlink-install
source install/setup.bash
ros2 launch edgeai_robot_description multi_robot_sim.launch.py num_robots:=2
```

# Run teleop
```bash
ros2 run edgeai_robot_description teleop.py  --ros-args -r /cmd_vel:=/robot1/cmd_vel
```

# Run slam single robot:
```bash
ros2 launch edgeai_robot_description single_robot.launch.py
ros2 launch edgeai_robot_description multi_robot.launch.py
```

# Static transform:
```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 \
  --roll 0 --pitch 0 --yaw 0 \
  --frame-id  robot1/map \
  --child-frame-id robot2/map
```

ros2 launch edgeai_robot_description map_alignment.launch.py