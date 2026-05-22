
# ROS

### Source all workspaces
source /opt/ros/humble/setup.bash
source install/setup.bash

### Now try launching
ros2 launch bringup bringup.launch.py

### start navigation stack (use_teb is set to false, dwb is used instead. map name can be defined, map should be put into src/slam/maps)
ros2 launch navigation navigation.launch.py use_teb:=false map:=map

### launch rviz
ros2 launch navigation rviz_navigation.launch.py

### launch nav through pose with nav2 controller
ros2 action send_goal /navigate_through_poses nav2_msgs/action/NavigateThroughPoses "$(cat /root/ros2_ws/src/maps/fcpp_nav2.yaml)"

### unit test with covariance visualization
bash src/unit_test.sh

### Plan new full coverage path and launch nav2 with fcpp
ros2 launch opennav_coverage_wowbao nav2_fcpp_wowbao.launch.py

### Start keyboard control to be able to use awsd: 
ros2 run keyboard_control keyboard_control
ros2 launch gazebo_launch start_gazebo_hull.launch.py -c "source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash && ros2 run keyboard_control keyboard_control"

---
# ROSBAGS

### launch rosbag
ros2 launch bringup record_rosbag.launch.py

### play rosbags
ros2 bag play rosbags/unit_square_test/ --topics /controller/cmd_vel

### Get rights to delete rosbags:
sudo chown -R $USER:$USER /home/claudio/MA/MentorPie/robot_code/rosbags/
chmod -R 755 /home/claudio/MA/MentorPie/robot_code/rosbags/

### Rosbag plotter ('/uwb_pose_viz', '/odometry/filtered')
python3 src/rosbag_plotter/pos_covariance_plotter.py /root/ros2_ws/rosbags/your_rosbag
python3 src/rosbag_plotter/ang_covariance_plotter.py /root/ros2_ws/rosbags/your_rosbag

### Download bags from pi
scp -r pi@raspberrypi.local:/home/pi/robot_code/robot_code/rosbags ~/Downloads

---
# Debug commands

### run this inside src directory to get tf tree
ros2 run tf2_tools view_frames

### check available packages (in this case nav packages)
ros2 pkg list | grep nav

### fix pip and get packages
apt-get update && apt-get install --reinstall python3-pip
pip3 install pandas pygame pyserial mediapipe transforms3d

### make something executable and execute:
chmod +x test.sh
./test.sh


# Connect to Pi via SSH and Wifi dongle
ssh -B wlx40a5ef5792bb pi@raspberrypi.local
ssh -B wlx40a5ef5792bb pi@192.168.149.1

---
# Docker

### build docker container (necessary after changing dockerfile)
docker compose up --build

### rebuild freshly
docker compose build --no-cache

### start docker container
docker compose up

### stop all docker container
docker stop $(docker ps -q)

### open docker container terminal in bash
docker exec -it mentorpi_barebone bash


--- 

# OLD - NOT IN USE

### This displays the robot in rviz
ros2 launch mentorpi_description display.launch.py

### This can display a map if map is chosen through rviz
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=/root/ros2_ws/src/slam/maps/map_01.yaml
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 run rviz2 rviz2

### How to display robot and map in rviz (NOT NEEDED ANYMORE): 
cd /root/ros2_ws/src/maps
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=/root/ros2_ws/src/maps/map.yaml
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 launch mentorpi_description display.launch.py

<!-- then add map manually to rviz by going to add, map, set global fixed frame to map, topic needs to be /map, set durability policy to transient local, maybe click reset or disable and enable map with tickbox to show it -->

### How to use the USE_SIM variable:
use_sim = os.getenv('USE_SIM', 'false').lower() == 'true'

# How to start IMU calibration for real robot
ros2 run imu_calib do_calib


### Set ALL required variables exactly like ubuntu user
export MACHINE_TYPE=MentorPi_Tank
export need_compile=False
export LIDAR_TYPE=MS200
export DEPTH_CAMERA_TYPE=aurora
export ASR_LANGUAGE=Chinese
export ROS_DOMAIN_ID=0

