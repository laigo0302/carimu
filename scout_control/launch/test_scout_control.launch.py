#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 声明启动参数
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    
    # 获取参数值
    use_sim_time = LaunchConfiguration('use_sim_time')
    
    # Scout Base Node - 核心控制节点
    scout_base_node = Node(
        package='scout_control',
        executable='scout_base_node',
        name='scout_base_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[
            ('/cmd_vel', '/cmd_vel'),
            ('/odom', '/odom')
        ]
    )
    
    # Robot State Publisher - 发布机器人模型
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'robot_description': get_robot_description()}
        ]
    )
    
    # Joint State Publisher - 发布关节状态
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    # RViz2 - 可视化
    rviz_config_file = os.path.join(
        get_package_share_directory('scout_control'),
        'config',
        'scout_navigation.rviz'
    )
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file] if os.path.exists(rviz_config_file) else [],
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        scout_base_node,
        robot_state_publisher,
        joint_state_publisher,
        rviz_node
    ])

def get_robot_description():
    """获取机器人URDF描述"""
    try:
        # 尝试使用niryo_one_description包中的完整模型
        package_dir = get_package_share_directory('niryo_one_description')
        urdf_file = os.path.join(package_dir, 'urdf', 'niryo_one.urdf.xacro')
        
        if os.path.exists(urdf_file):
            # 处理xacro文件
            import subprocess
            result = subprocess.run(
                ['xacro', urdf_file],
                capture_output=True,
                text=True
            )
            if result.returncode == 0:
                return result.stdout
    except Exception as e:
        print(f"Warning: Could not load xacro file: {e}")
    
    # 回退到scout_control包中的简单模型
    try:
        scout_package_dir = get_package_share_directory('scout_control')
        urdf_file = os.path.join(scout_package_dir, 'scout_control', 'scout_robot.urdf')
        
        with open(urdf_file, 'r') as f:
            return f.read()
    except Exception as e:
        print(f"Warning: Could not load scout URDF: {e}")
    
    # 最后的回退选项 - 简单的机器人描述
    return '''
<?xml version="1.0"?>
<robot name="scout_mini">
  <link name="base_link">
    <visual>
      <geometry>
        <box size="0.56 0.40 0.18"/>
      </geometry>
      <material name="blue">
        <color rgba="0.2 0.2 0.8 1.0"/>
      </material>
    </visual>
    <collision>
      <geometry>
        <box size="0.56 0.40 0.18"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="10.0"/>
      <inertia ixx="0.1" ixy="0.0" ixz="0.0" iyy="0.1" iyz="0.0" izz="0.1"/>
    </inertial>
  </link>
</robot>
'''