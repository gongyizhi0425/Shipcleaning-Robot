# allow docker to use host screen
xhost +local:docker

# Src:
source /opt/ros/humble/setup.bash
source install/setup.bash

# Delete Build files:
rm -rf build install log

# Before build container
git clone --recursive https://github.com/xxxx
git submodule init
git submodule update

# open and build docker container 
docker compose up --build 

# open docker container terminal in bash
docker exec -it wowbao_sim bash

# topc graph:
rqt_graph

-------------

# Start Gazebo simulation:
ros2 launch gazebo_launch start_gazebo.launch.py
ros2 launch gazebo_launch start_gazebo_hull.launch.py


# git submodule for gazebo map creator:
git submodule update --init --recursive

# create map:
gazebo -s libgazebo_map_creator.so src/simulations/gazebo_launch/worlds/plate_classic.world
# in a new terminal
cd map
ros2 run gazebo_map_creator request_map.py -c '(0.0,0.0,0.09)(10,10,0.15)' -r 0.01 -f $PWD/map
pcl_viewer map.pcd

if needed: (git clone https://github.com/arshadlab/gazebo_map_creator.git)

# square unit test
ros2 run gazebo_launch robot_test


-------


# ROSBAGS

### launch rosbag
ros2 launch gazebo_launch record_rosbag.launch.py

### play rosbags
ros2 bag play rosbags/rosbag_square/ --topics /controller/cmd_vel

### delete robags (replace star with filename)
sudo chown -R $USER:$USER /home/claudio/MA/MentorPie/wowbao_sim/rosbags/
chmod -R 755 /home/claudio/MA/MentorPie/wowbao_sim/rosbags/

### rename robags (replace star with filename)
sudo mv old_file_name new_file_name

### Rosbag plotter
python3 src/pos_plotter.py /root/ros2_ws/rosbags/your_rosbag
python3 src/rosbag_smoother.sh./src/rosbag_smoother.sh