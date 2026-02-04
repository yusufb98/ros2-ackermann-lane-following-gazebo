import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'automated_car'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.sh')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yusuf BAYKAN',
    maintainer_email='baykanyusuf02@gmail.com',
    description='Simple ROS 2 Humble learning package for the automated_car workspace',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'simple_publisher=automated_car.simple_publisher:main',
            'cmd_vel_to_ackermann=automated_car.cmd_vel_to_ackermann:main',
            'ackermann_to_twist=automated_car.ackermann_to_twist:main',
            'mode_manager=automated_car.mode_manager:main',
            'safety_gate=automated_car.safety_gate:main',
            'waypoint_loader=automated_car.waypoint_loader:main',
            'waypoint_follower=automated_car.waypoint_follower:main',
            'lidar_avoidance=automated_car.lidar_avoidance:main',
            'lane_follower=automated_car.lane_follower:main',
            'lane_obstacle_switcher=automated_car.lane_obstacle_switcher:main',
            'odom_tf_broadcaster=automated_car.odom_tf_broadcaster:main',
            'rviz_car_marker=automated_car.rviz_car_marker:main',
            'occupancy_grid_mapper=automated_car.occupancy_grid_mapper:main',
        ],
    },
)
