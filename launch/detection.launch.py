from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='0',
                              description='Camera index (default 0)'),
        Node(package='lab4_detection', executable='image_publisher', name='image_publisher',
             parameters=[{'source': LaunchConfiguration('source')}], output='screen'),
        Node(package='lab4_detection', executable='detector', name='detector',
             output='screen'),
        Node(package='rqt_image_view', executable='rqt_image_view', name='viewer',
             arguments=['/image_with_detection']),
    ])