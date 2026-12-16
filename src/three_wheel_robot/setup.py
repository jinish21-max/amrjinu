import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'three_wheel_robot'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jinish',
    maintainer_email='jinish@example.com',
    description='Three-wheel differential drive robot simulation and control package',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'encoder_node = three_wheel_robot.encoder_node:main',
            'velocity_cmd_node = three_wheel_robot.velocity_cmd_node:main',
            'lidar_node = three_wheel_robot.lidar_node:main',
            'odom_node = three_wheel_robot.odom_node:main',
            'avoidance_node = three_wheel_robot.avoidance_node:main',
        ],
    },
)