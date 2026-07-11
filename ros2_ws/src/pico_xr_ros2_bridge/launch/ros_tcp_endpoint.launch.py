from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tcp_ip', default_value='0.0.0.0'),
        DeclareLaunchArgument('tcp_port', default_value='10000'),
        Node(
            package='ros_tcp_endpoint',
            executable='default_server_endpoint',
            name='ros_tcp_endpoint',
            output='screen',
            parameters=[{
                'ROS_IP': LaunchConfiguration('tcp_ip'),
                'ROS_TCP_PORT': LaunchConfiguration('tcp_port'),
            }],
        ),
    ])
