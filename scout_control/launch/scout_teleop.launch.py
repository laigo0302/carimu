#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch import conditions
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 声明启动参数
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Start RViz if true'
    )
    
    # 获取参数值
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    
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
    
    # Teleop Twist Keyboard - 键盘控制节点
    teleop_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[
            ('/cmd_vel', '/cmd_vel')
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
    
    # Static Transform Publisher - 发布world到odom的静态变换
    static_tf_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_odom_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'odom'],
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
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=conditions.IfCondition(use_rviz)
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        use_rviz_arg,
        scout_base_node,
        teleop_node,
        robot_state_publisher,
        joint_state_publisher,
        static_tf_publisher,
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
                ['xacro', urdf_file, 'prefix:='],
                capture_output=True,
                text=True
            )
            if result.returncode == 0:
                return result.stdout
    except:
        pass
    
    # 回退到scout_control包中的简单模型
    try:
        package_dir = get_package_share_directory('scout_control')
        urdf_file = os.path.join(package_dir, 'scout_control', 'scout_robot.urdf')
        
        with open(urdf_file, 'r') as f:
            return f.read()
    except:
        pass
    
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
