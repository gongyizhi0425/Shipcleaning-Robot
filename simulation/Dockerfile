FROM ros:humble-ros-base-jammy

ARG USERNAME=developer
ARG USER_UID=1000
ARG USER_GID=1000
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    need_compile=True

# Same as before, using Gazebo Fortress
# OSRF-Repo for Ignition/Gazebo + Tools
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl wget gnupg2 lsb-release sudo \
      python3-pip git nano \
    && wget -qO /usr/share/keyrings/gazebo-archive-keyring.gpg https://packages.osrfoundation.org/gazebo.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/gazebo-archive-keyring.gpg] \
       http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
       > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update \
    # Gazebo Fortress (Ignition) + ROS2-Humble Bridge/Sim + OpenGL
    && apt-get install -y --no-install-recommends \
         ignition-fortress \
         ros-humble-ros-ign-bridge \
         ros-humble-ros-gz-interfaces \
         ros-humble-ros-ign-gazebo \
         ros-humble-xacro \
         mesa-utils libgl1-mesa-dri \
         ros-humble-rviz2 \
         ros-humble-nav2-common \
         ros-humble-nav2-bringup \
         ros-humble-navigation2 \
         ros-humble-joint-state-publisher\
         ros-humble-joint-state-publisher-gui \
         ros-humble-robot-state-publisher \
         ros-humble-gazebo-ros-pkgs \
         ros-humble-rqt-graph \
         libboost-dev libpcl-dev \
         pcl-tools \
         ros-humble-tf-transformations \
        # === MATPLOTLIB ===
        python3-dev \
        build-essential \
        libfreetype6-dev \
        libpng-dev \
        libjpeg-dev \
        libtiff-dev \
        python3-numpy \
        python3-pandas \
    && rm -rf /var/lib/apt/lists/*

# User setup
RUN groupadd -g ${USER_GID} ${USERNAME} || true \
 && useradd -u ${USER_UID} -g ${USER_GID} -m ${USERNAME} \
 && usermod -aG sudo ${USERNAME} \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/90-${USERNAME} \
 && chmod 0440 /etc/sudoers.d/90-${USERNAME}

# ROS at Login sourcen
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
RUN echo "source install/setup.bash" >> ~/.bashrc
RUN echo "echo 'ROS Humble environment automatically sourced!'" >> ~/.bashrc

# Set working directory for ROS workspace (keeps behaviour consistent)
WORKDIR /root/ros2_ws
RUN mkdir -p /home/ubuntu && \
    ln -s /root/ros2_ws /home/ubuntu/ros2_ws

# --- Dependency Installation ---
# 1. Copy *only* the package definitions to install dependencies (keeps Docker layer cache efficient)
COPY src/driver/ros_robot_controller_msgs/package.xml src/driver/ros_robot_controller_msgs/
COPY src/driver/sdk/package.xml                      src/driver/sdk/
COPY src/gazebo_map_creator/gazebo_map_creator/package.xml src/gazebo_map_creator/gazebo_map_creator/
COPY src/gazebo_map_creator/gazebo_map_creator_interface/package.xml src/gazebo_map_creator/gazebo_map_creator_interface/
COPY src/simulations/gazebo_launch/package.xml       src/simulations/gazebo_launch/
COPY src/simulations/wowbao_description/package.xml  src/simulations/wowbao_description/

# 2. Initialize rosdep and install all dependencies for our packages
RUN rosdep update
RUN rosdep install --from-paths src --ignore-src -r -y

# 3. Install Python dependencies found in the log
RUN pip3 install pygame pyserial transforms3d PyYAML Jinja2 scipy matplotlib opencv-python scikit-learn 

# Provide a small entrypoint that sources ROS and workspace before running commands
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]

# Default to an interactive shell (can be overridden by docker-compose command)
CMD ["bash"]