from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    urdf_file = 'scout_robot.urdf'  # 替换为你的URDF文件名
    package_name = 'scout_robot_description'
    package_dir = get_package_share_directory(package_name)
    urdf_path = os.path.join(package_dir, 'urdf', urdf_file)
    
    return LaunchDescription([
        # 发布机器人状态
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            arguments=[urdf_path]
        ),
        
        # 发布关节状态（可选GUI）
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen'
        ),
        
        # 启动RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', os.path.join(package_dir, 'config', 'display.rviz')]
        )
    ])
