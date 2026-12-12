import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument


def generate_launch_description():
    camera_topic = LaunchConfiguration('camera_topic', default='/image_raw')
    result_topic = LaunchConfiguration('result_topic', default='/armor_detector/result_image')

    return LaunchDescription([
        DeclareLaunchArgument('camera_topic', default_value='/image_raw',
                              description='相机图像话题'),
        DeclareLaunchArgument('result_topic', default_value='/armor_detector/result_image',
                              description='检测结果话题'),

        # 相机节点（假设已存在 camera_publisher 包，可按需调整包名和可执行文件名）
        Node(
            package='camera_publisher',
            executable='camera_publisher',
            name='camera_publisher',
            output='screen',
        ),

        # 装甲板检测节点
        Node(
            package='armor_detector',
            executable='armor_detector_node',
            name='armor_detector',
            output='screen',
            parameters=[{
                'image_topic': camera_topic,
                'result_topic': result_topic,
            }],
        ),
    ])
