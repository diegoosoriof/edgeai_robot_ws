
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


# TO RUN on the robot

## Exploration

ROBOT 1:

Terminal 1

```bash
bash /home/dopey/team_code/latrum/edgeai_robot_ws/robot_start.sh --all
```

Terminal 2:

```bash
cd dd2419_ws/
pixi run ros2 topic list
pixi run --frozen printenv ROS_DOMAIN_ID
```

Terminal 3:

JUST ONCE TO INSTALL 
```bash
pixi install
pixi run colcon build --symlink-install
```

```bash
cd ~/team_code/latrum/edgeai_robot_ws
pixi shell
export ROS_DOMAIN_ID=3
EDGEAI_RUNTIME=hardware source ./setup_workspace.bash

./start_part1.sh --hardware odom_frame:=odom base_frame:=base_link \
  camera_frame:=realsense_camera_color_optical_frame

```

Terminal 4:
```bash

cd ~/team_code/latrum/edgeai_robot_ws
pixi shell                                  # optional
export ROS_DOMAIN_ID=3
EDGEAI_RUNTIME=hardware source ./setup_workspace.bash

./part1_control.sh --hardware preflight     # must succeed before start
./part1_control.sh --hardware start         # robot begins exploring
./part1_control.sh --hardware status        # repeat as needed
./part1_control.sh --hardware save          # stops exploring and freezes the map

```

My computer:
```bash
pixi shell
export ROS_DOMAIN_ID=3
EDGEAI_RUNTIME=hardware source ./setup_workspace.bash
rviz2 -d src/edgeai_robot_description/rviz/part1_hardware.rviz
```

## 