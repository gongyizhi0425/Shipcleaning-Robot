from glob import glob
from setuptools import setup, find_packages
import os

package_name = 'gazebo_launch'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(where='src'),  # Wichtig: 'src' angeben
    package_dir={'': 'src'},    
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.*'))),
        (os.path.join('share', package_name, 'worlds'), glob(os.path.join('worlds', '*.*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'motor_edge_node = gazebo_launch.motor_edge_node:main',
            'robot_test = gazebo_launch.robot_test:main',
            'pose_filter = gazebo_launch.pose_filter:main',
            'pose_filter_viz = gazebo_launch.pose_filter_viz:main',
            'imu_corrected_covariance = gazebo_launch.imu_corrected_covariance:main',
            'apply_downward_force = gazebo_launch.apply_downward_force:main',
            'joint_state_republisher = gazebo_launch.joint_state_republisher:main',
        ],
    },
    maintainer='claudio',
    maintainer_email='claudio@example.com',
    description='Gazebo worlds and launch helpers for simulations',
    license='Apache-2.0',
    tests_require=['pytest'],
)
