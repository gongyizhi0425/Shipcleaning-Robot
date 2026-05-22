This package contains Gazebo worlds and launch helpers for spawning the MentorPi robot in simulation.

Files:
- launch/spawn_mentorpi_in_plate.launch.py  : Launch Gazebo with `plate.sdf` and spawn the robot 5cm above ground.
- worlds/plate.sdf : The Gazebo world file (existing).

Build with colcon:

    colcon build --packages-select simulations_gazebo

