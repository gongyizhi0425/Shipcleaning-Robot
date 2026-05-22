from setuptools import setup
import os
from glob import glob

package_name = 'keyboard_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@example.com',
    description='Keyboard control for ROS2 robot',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'keyboard_control = keyboard_control.keyboard_control:main',
        ],
    },
)
