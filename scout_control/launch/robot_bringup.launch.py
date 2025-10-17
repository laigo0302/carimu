#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node, LifecycleNode
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, TextSubstitution, PythonExpression
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition  # 新增：用于在底盘未发布TF时才启动world->odom
import os
import subprocess
import sys
import shutil


def generate_launch_description():
    # 启动参数
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    start_teleop_arg = DeclareLaunchArgument(
        'start_teleop', default_value='false',
        description='Start teleop_twist_keyboard on robot if true'
    )
    publish_odom_tf_arg = DeclareLaunchArgument(
        'publish_odom_tf', default_value='true',
        description='Whether scout_base_node should publish odom->base_link TF'
    )
    # 新增：在机器人端是否启动 SLAM（slam_gmapping）
    start_slam_arg = DeclareLaunchArgument(
        'start_slam', default_value='true',
        description='Run slam_gmapping on the robot to avoid streaming /scan to PC'
    )
    can_port_arg = DeclareLaunchArgument(
        'can_port', default_value='can2',
        description='CAN device name for the chassis (e.g. can0, can2)'
    )
    can_bustype_arg = DeclareLaunchArgument(
        'can_bustype', default_value='socketcan',
        description='python-can bustype (socketcan, kvaser, virtual, ... )'
    )
    # 新增：里程计标定参数（默认按你当前误差设置角度缩放 90/154≈0.584）
    wheel_base_arg = DeclareLaunchArgument(
        'wheel_base', default_value='0.48',
        description='Wheel base (m) for differential kinematics'
    )
    odom_angular_scale_arg = DeclareLaunchArgument(
        'odom_angular_scale', default_value='0.53',
        description='Angular correction factor for odometry yaw'
    )
    # 新增：是否启用内置键盘直控（启用则将底盘节点置为被动模式，避免CAN冲突）
    enable_keyboard_control_arg = DeclareLaunchArgument(
        'enable_keyboard_control', default_value='true',
        description='Whether to launch built-in keyboard direct control. When true, scout_base_node runs in passive_mode to avoid CAN conflicts.'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    start_teleop = LaunchConfiguration('start_teleop')
    publish_odom_tf = LaunchConfiguration('publish_odom_tf')
    start_slam = LaunchConfiguration('start_slam')
    wheel_base = LaunchConfiguration('wheel_base')
    odom_angular_scale = LaunchConfiguration('odom_angular_scale')
    enable_keyboard_control = LaunchConfiguration('enable_keyboard_control')

    # 1) 激光雷达 LSN10P 驱动
    # 修复路径：去掉不存在的子目录 lidar_uart_ros2，确保正确加载雷达参数，避免默认高负载配置
    lslidar_params = os.path.join(
        get_package_share_directory('lslidar_driver'),
        'params', 'lsn10p.yaml'
    )
    # 注意：以普通 Node 启动，避免 Lifecycle 未激活导致 /scan 不发布
    lidar_node = Node(
        package='lslidar_driver',
        executable='lslidar_driver_node',
        namespace='',
        name='lslidar_driver_node',
        output='screen',
        emulate_tty=True,
        parameters=[lslidar_params, {'use_sim_time': use_sim_time}],
        # 新增：降低雷达驱动日志级别，减少日志IO与格式化开销
        arguments=['--ros-args', '--log-level', 'warn']
    )

    # 2) Scout 底盘控制节点（订阅 /cmd_vel → CAN，下发；发布 /odom 与 TF odom->base_link）
    scout_base_node = Node(
        package='scout_control',
        executable='scout_base_node',
        name='scout_base_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'publish_odom_tf': publish_odom_tf},
            # 新增：里程计标定参数下发
            {'wheel_base': wheel_base},
            {'odom_angular_scale': odom_angular_scale},
            # 新增：当启用键盘直控时，底盘节点进入被动模式（不下发运动控制CAN帧）
            {'passive_mode': enable_keyboard_control},
            {'port_name': LaunchConfiguration('can_port', default='can2')},
            {'can_bustype': LaunchConfiguration('can_bustype', default='socketcan')}
        ],
        remappings=[('/cmd_vel', '/cmd_vel'), ('/odom', '/odom')],
        # 新增：将底盘节点日志级别下调，减轻CPU在高频打印下的负担
        arguments=['--ros-args', '--log-level', 'warn']
    )

    # 环境检测：是否为 SSH 且转发了 X11（供 gmapping 与 键盘控制 共用）
    display = os.environ.get('DISPLAY', '')
    is_ssh = bool(os.environ.get('SSH_TTY') or os.environ.get('SSH_CONNECTION'))
    has_forwarded_x = bool(display and not display.startswith(':'))
    # 2.1) 在机器人端运行 slam_gmapping（避免 /scan 跨网络传输引发卡顿）
    # 原实现中，这里定义了一个 Node 形式的 slam_gmapping，并在后面又通过 ExecuteProcess 再启一个
    # 同名节点（-r __node:=slam_gmapping）。这会导致同名冲突，进而出现 gmapping 未正常运行、/map
    # 无发布，从而在 RViz 中看到 "Map: No map received"。
    # 现在改为仅保留后面的 gmapping_proc（ExecuteProcess 方式），这里删除重复的 Node 定义。
    # 说明：如果未来希望改回 Node 方式，请务必移除 gmapping_proc 或为两个进程设置不同的节点名与话题。
    # （此处留空，避免重复启动）
    #
    # gmapping_node = Node(
    #     condition=IfCondition(start_slam),
    #     package='slam_gmapping',
    #     executable='slam_gmapping_node',
    #     name='slam_gmapping',
    #     output='screen',
    #     parameters=[{
    #         'use_sim_time': use_sim_time,
    #         'base_frame': 'base_link',
    #         'odom_frame': 'odom',
    #         'map_frame': 'map',
    #         'map_update_interval': 1.0,
    #         'maxUrange': 12.0,
    #         'maxRange': 12.0,
    #         'linearUpdate': 0.20,
    #         'angularUpdate': 0.10,
    #         'temporalUpdate': 0.50,
    #         'res': 0.05,
    #         'particles': 50,
    #         'srr': 0.1,
    #         'srt': 0.2,
    #         'str': 0.1,
    #         'stt': 0.2,
    #         'minimumScore': 50,  # 注意：某些实现中声明为int，保持整数以避免InvalidParameterTypeException
    #         'tf_delay': 0.05
    #     }],
    #     remappings=[('scan', '/scan')]
    # )

    # 1) 使用 slam_gmapping 包内的默认参数文件（参数相对保守，负载低、稳定性好）
    gmapping_config = os.path.join(
        get_package_share_directory('slam_gmapping'),
        'config', 'slam_gmapping.yaml'
    )
    # 2) 只做少量覆盖以进一步减轻树莓派负载：
    #    - lskip=1：跳采激光，减少每帧处理的激光束数量（降低CPU负载，精度影响可接受）
    #    - transform_publish_period=0.1：降低TF发布频率（默认0.05），减少计算与带宽占用
    #    - particles=25：略减粒子数量（默认30），进一步降低计算量
    #    - 保留 use_sim_time 外部控制：和系统时钟/仿真时钟兼容
    #    - 注意：不再强行设置 linearUpdate/angularUpdate/map_update_interval/maxRange 等“激进”参数，
    #            以免导致高频更新引起的卡顿
    # ===============================================================
    gmapping_base_cmd = [
        'ros2', 'run', 'slam_gmapping', 'slam_gmapping_node',
        '--ros-args',
        '--params-file', gmapping_config,
        '-r', '__node:=slam_gmapping',
        '-r', 'scan:=/scan',
        # 保留 use_sim_time 的外部控制（修复：使用 Substitution 列表拼接为单一 token: use_sim_time:=<值>，不带引号）
        '-p', [TextSubstitution(text='use_sim_time:='), use_sim_time],
        # 低负载覆盖项：
        # 1) lskip=1：跳采一半激光束，显著降低CPU
        '-p', 'lskip:=1',
        # 2) throttle_scans=2：按帧降频，处理每2帧激光（10Hz雷达→5Hz处理），进一步降负载
        '-p', 'throttle_scans:=1',
        # 3) transform_publish_period=0.2：TF发布降至约5Hz
        '-p', 'transform_publish_period:=0.1',
        # 3.5) map_update_interval=1.0：缩短地图发布周期（默认配置是5.0s，导致RViz地图刷新很慢）
        '-p', 'map_update_interval:=0.5',
        # 3.6) 降低姿态变化触发阈值，使构图更灵敏（结合降频/跳采后CPU仍可接受）
        '-p', 'linearUpdate:=0.20',
        '-p', 'angularUpdate:=0.10',
        # 3.7) temporalUpdate：以时间间隔辅助触发更新，避免低速或轻微运动时地图“停更”
        '-p', 'temporalUpdate:=0.50',
        # 4) particles=20：粒子数更低，CPU更省
        '-p', 'particles:=20',
        # 5) 可选：适度增加 TF 同步容忍（避免偶发延迟导致抖动）
        '-p', 'tf_delay:=0.15',
        # 全局日志级别降为 warn：减少日志IO与格式化开销
        '--log-level', 'warn'
    ]
    # ========= 优化结束 =========

    if is_ssh and has_forwarded_x:
        gmapping_terminal = shutil.which('xterm') or shutil.which('gnome-terminal') or shutil.which('lxterminal')
        if gmapping_terminal and ('xterm' in gmapping_terminal):
            gmapping_proc = ExecuteProcess(
                condition=IfCondition(start_slam),
                cmd=[gmapping_terminal, '-u8', '-fa', 'Monospace', '-fs', '12', '-geometry', '60x18+50+50', '-hold', '-e'] + gmapping_base_cmd,
                output='screen'
            )
        elif gmapping_terminal and ('gnome-terminal' in gmapping_terminal):
            gmapping_proc = ExecuteProcess(
                condition=IfCondition(start_slam),
                cmd=[gmapping_terminal, '--zoom=1.0', '--geometry=60x18+50+50', '--'] + gmapping_base_cmd,
                output='screen'
            )
        elif gmapping_terminal and ('lxterminal' in gmapping_terminal):
            gmapping_proc = ExecuteProcess(
                condition=IfCondition(start_slam),
                cmd=[gmapping_terminal, '--geometry=60x18', '-e'] + gmapping_base_cmd,
                output='screen'
            )
        else:
            gmapping_proc = ExecuteProcess(
                condition=IfCondition(start_slam),
                cmd=gmapping_base_cmd,
                output='screen',
                emulate_tty=True
            )
    else:
        gmapping_proc = ExecuteProcess(
            condition=IfCondition(start_slam),
            cmd=gmapping_base_cmd,
            output='screen',
            emulate_tty=True
        )
    # 3) 可选：键盘控制（建议在电脑端运行，此处默认不启用，可传 start_teleop:=true 开启）
    teleop_node = Node(
        condition=IfCondition(start_teleop),
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('/cmd_vel', '/cmd_vel')]
    )

    # 3.1) 启动本包内的 SCOUT 键盘直接控制程序（仅在 X11 转发且来自 SSH 会话时弹新窗口）
    print(f"[INFO] keyboard_control: DISPLAY='{display}', SSH={'yes' if is_ssh else 'no'}, forwarded_x={'yes' if has_forwarded_x else 'no'}")
    scout_keyboard_proc = None
    # 4) 机器人描述发布器
    robot_description_publisher = Node(
        package='scout_control',
        executable='robot_description_publisher',
        name='robot_description_publisher',
        output='screen'
    )
    
    # 5) Robot State Publisher（解析URDF，发布关节TF）
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': get_robot_description()},
            {'use_sim_time': use_sim_time}
        ]
    )
    
    # 6) Joint State Publisher（发布关节状态）
    # 7) 静态 TF：base_link -> laser（请根据实际安装位置修改 xyz/rpy）
    laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='laser_to_base_link',
        arguments=['0.1', '0', '0.1', '0', '0', '0', 'base_link', 'laser'],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    # 8) world->odom 静态TF（仅当底盘不发布TF时才启用，避免冲突）
    world_odom_tf = Node(
        condition=UnlessCondition(publish_odom_tf),  # 新增条件
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_odom',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'odom'],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    # 新增：发布 world -> map 的静态单位变换，便于在RViz中选择 world 作为固定坐标系
    world_to_map_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_map_broadcaster',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'map'],
        output='screen'
    )

    return LaunchDescription([
        use_sim_time_arg,
        start_teleop_arg,
        publish_odom_tf_arg,
        start_slam_arg,
        can_port_arg,
        can_bustype_arg,
        wheel_base_arg,
        odom_angular_scale_arg,
        enable_keyboard_control_arg,
        lidar_node,
        scout_base_node,
        gmapping_proc,             # 在独立终端跑SLAM（与键盘控制一致）
        teleop_node,
        scout_keyboard_proc,
        robot_description_publisher,
        robot_state_publisher,
        laser_tf,
        world_odom_tf,
        world_to_map_tf  # 加入该节点，修复 RViz 中 world→map 的警告
    ])


def get_robot_description():
    """加载机器人URDF描述 - 与robot_description_publisher.py保持一致的逻辑"""
    # 1) 优先使用完整组合模型（去掉 world->base_link，避免TF冲突）
    try:
        pkg = get_package_share_directory('niryo_one_description')
        xacro_file = os.path.join(pkg, 'urdf', 'niryo_scout_full.urdf.xacro')
        if os.path.exists(xacro_file):
            result = subprocess.run(['xacro', xacro_file], 
                                  capture_output=True, text=True, check=True)
            return result.stdout
    except Exception as e:
        print(f"[WARN] 无法加载完整组合模型: {str(e)}")
    
    # 2) 回退：仅机械臂
    try:
        pkg = get_package_share_directory('niryo_one_description')
        xacro_file = os.path.join(pkg, 'urdf', 'niryo_one.urdf.xacro')
        if os.path.exists(xacro_file):
            result = subprocess.run(['xacro', xacro_file], 
                                  capture_output=True, text=True, check=True)
            return result.stdout
    except Exception as e:
        print(f"[WARN] 无法加载机械臂模型: {str(e)}")
    
    # 3) 再回退：简单底盘
    try:
        pkg = get_package_share_directory('scout_control')
        urdf_file = os.path.join(pkg, 'urdf', 'scout_robot.urdf')
        if os.path.exists(urdf_file):
            with open(urdf_file, 'r') as f:
                return f.read()
    except Exception as e:
        print(f"[WARN] 无法加载简单底盘模型: {str(e)}")
    
    # 4) 最终回退：内置简单模型
    print("[INFO] 使用内置简单机器人模型")
    return '''<?xml version="1.0"?>
<robot name="scout_simple">
<link name="base_link">
<visual>
<geometry><box size="0.4 0.3 0.1"/></geometry>
<material name="blue"><color rgba="0 0 1 1"/></material>
</visual>
<collision>
<geometry><box size="0.4 0.3 0.1"/></geometry>
</collision>
</link>

<link name="laser">
<visual>
<geometry><cylinder radius="0.05" length="0.05"/></geometry>
<material name="red"><color rgba="1 0 0 1"/></material>
</visual>
</link>

<joint name="base_to_laser" type="fixed">
<parent link="base_link"/><child link="laser"/><origin xyz="0.1 0 0.1" rpy="0 0 0"/>
</joint>

</robot>'''

