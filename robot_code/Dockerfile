# Start from the official ROS 2 Humble base image
FROM ros:humble-ros-base-jammy

# Set shell and prevent interactive prompts
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# Update apt and install essential ROS tools and your dependencies
RUN apt-get update && apt-get install -y \
    ros-dev-tools \
    ros-humble-rosbridge-server \
    ros-humble-web-video-server \
    ros-humble-robot-state-publisher \
    ros-humble-xacro \
    ros-humble-nav2-common \ 
    # nav2 packages
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-nav2-util \
    ros-humble-nav2-msgs \
    ros-humble-slam-toolbox \
    # end of nav2 packages
    ros-humble-joint-state-publisher \
    ros-humble-robot-localization \
    ros-humble-joy \
    ros-humble-imu-complementary-filter \
    # install rqt packages
    ros-humble-rqt* \
    python3-pip \
        # === MATPLOTLIB-ABHÄNGIGKEITEN HINZUFÜGEN ===
    python3-dev \
    build-essential \
    libfreetype6-dev \
    libpng-dev \
    libjpeg-dev \
    libtiff-dev \
    python3-matplotlib \
    python3-numpy \
    python3-pandas \
    python3-scipy \
    python3-opencv \
    # install FCPP packages
    ros-humble-behaviortree-cpp \
    libgdal-dev \
    ros-humble-libg2o \
    lcov \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

# Update apt, install GUI/X11 dependencies, and the ROS GUI packages
RUN apt-get update && apt-get install -y \
    libgl1-mesa-glx \
    x11-apps \
    ros-humble-rviz2 \
    ros-humble-joint-state-publisher-gui \
    && rm -rf /var/lib/apt/lists/*

# Add ROS sourcing to bashrc
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
RUN echo "source install/setup.bash" >> ~/.bashrc
RUN echo "echo 'ROS Humble environment automatically sourced!'" >> ~/.bashrc

# Create the ROS 2 workspace directory for the root user
WORKDIR /root/ros2_ws

# --- Symlink fix ---
RUN mkdir -p /home/ubuntu && \
    ln -s /root/ros2_ws /home/ubuntu/ros2_ws

# --- Dependency Installation ---
# 1. Copy *only* the package definitions to install dependencies
COPY src/bringup/package.xml               src/bringup/
COPY src/driver/controller/package.xml     src/driver/controller/
COPY src/driver/ros_robot_controller/package.xml src/driver/ros_robot_controller/
COPY src/driver/ros_robot_controller_msgs/package.xml src/driver/ros_robot_controller_msgs/
COPY src/driver/sdk/package.xml            src/driver/sdk/
COPY src/driver/keyboard_control/package.xml            src/driver/keyboard_control/
COPY src/peripherals/package.xml           src/peripherals/
COPY src/simulations/mentorpi_description/package.xml src/simulations/mentorpi_description/
COPY src/imu_calib/package.xml           src/imu_calib/
COPY src/nlink_parser_ros2/nlink_parser_ros2/package.xml src/nlink_parser_ros2/nlink_parser_ros2/  src/nlink_parser_ros2/
#for nav2
COPY src/navigation/package.xml src/navigation/
# for FCPP
COPY src/opennav_coverage/opennav_coverage/package.xml src/opennav_coverage/opennav_coverage/
COPY src/opennav_coverage/opennav_coverage_bt/package.xml src/opennav_coverage/opennav_coverage_bt/
COPY src/opennav_coverage/opennav_coverage_msgs/package.xml src/opennav_coverage/opennav_coverage_msgs/
COPY src/opennav_coverage/backported_bt_navigator/package.xml src/opennav_coverage/backported_bt_navigator/
COPY src/opennav_coverage/opennav_coverage_navigator/package.xml src/opennav_coverage/opennav_coverage_navigator/
COPY src/serial/package.xml src/serial/
COPY src/fields2cover/package.xml src/fields2cover/
COPY src/opennav_coverage_wowbao/package.xml src/opennav_coverage_wowbao/
# for teb 
COPY src/teb_local_planner/teb_local_planner/package.xml src/teb_local_planner/teb_local_planner/
COPY src/teb_local_planner/teb_msgs/package.xml src/teb_local_planner/teb_msgs/
COPY src/costmap_converter/costmap_converter/package.xml src/costmap_converter/costmap_converter/
COPY src/costmap_converter/costmap_converter_msgs/package.xml src/costmap_converter/costmap_converter_msgs/
# 2. Initialize rosdep and install all dependencies for our packages
RUN rosdep update && \
    rosdep install --from-paths src --ignore-src -r -y

# 3. --- THIS IS THE FIX ---
# Install Python dependencies found in the log
RUN pip3 install pygame pyserial transforms3d

# 4. Copy our custom entrypoint script and make it executable
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]

# Set the default command (will be overridden by Docker Compose)
#CMD ["ros2", "launch", "bringup", "minimal_bringup.launch.py"]
