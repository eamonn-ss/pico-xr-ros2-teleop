from setuptools import find_packages, setup

package_name = 'pico_xr_ros2_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/ros_tcp_endpoint.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project Maintainer',
    maintainer_email='maintainer@example.com',
    description='ROS 2 endpoint and diagnostic tools for PICO XR teleoperation.',
    license='MIT',
    entry_points={'console_scripts': ['topic_monitor = pico_xr_ros2_bridge.topic_monitor:main']},
)
