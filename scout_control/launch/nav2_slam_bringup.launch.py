#!/usr/bin/env python3
"""
树莓派端定位导航（基于已保存地图，尽量使用官方Nav2文件）启动：
- 直接在本文件内启动底盘与传感器（不再包含 robot_bringup）
- 启动 robot_state_publisher（优先完整模型：底盘+机械臂）
- 直接包含官方 nav2_bringup/launch/bringup_launch.py（AMCL + map_server + 规划/控制）
- 同步启动本地 RViz（显示 map / TF / LaserScan / RobotModel）
 - 默认参数文件优先使用本包 `config/nav2_params1.yaml`（基于官方配置的副本，可按需覆盖）

使用示例：
  ros2 launch scout_control nav2_slam_bringup.launch.py \
    use_sim_time:=false \
    map:="/home/sdurobot/armrobot/src/maps/armrobot.yaml" \
    params_file:=$(ros2 pkg prefix scout_control)/share/scout_control/config/nav2_params1.yaml
"""

import os
import tempfile
import subprocess
from typing import Tuple
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import RewrittenYaml


def _default_params_path() -> str:
    """优先返回官方 nav2_bringup 的默认参数文件，找不到时回退到本包参数。"""
    # 1) 本包自带参数副本（优先使用）
    try:
        share_dir = get_package_share_directory('scout_control')
        local_path = os.path.normpath(os.path.join(share_dir, 'config', 'nav2_params1.yaml'))
        if os.path.exists(local_path):
            return local_path
    except Exception:
        pass
    # 2) 本包内其他默认参数（兼容旧用法）
    try:
        share_dir = get_package_share_directory('scout_control')
        fallback = os.path.normpath(os.path.join(share_dir, 'config', 'nav2_params_localization.yaml'))
        if os.path.exists(fallback):
            return fallback
    except Exception:
        pass
    # 3) 源码树相对路径回退
    return os.path.normpath(os.path.join(os.path.dirname(__file__), os.pardir, os.pardir, 'config', 'nav2_params_localization.yaml'))


def _resolve_package_uris(urdf_text: str) -> str:
    import re
    pattern = re.compile(r'package://([A-Za-z0-9_\-]+)/([^"\s<>]+)')

    def _replace(match):
        pkg = match.group(1)
        rel = match.group(2)
        try:
            share_dir = get_package_share_directory(pkg)
            abs_path = os.path.join(share_dir, rel).replace('\\', '/')
            if abs_path.startswith('/'):
                return f'file://{abs_path}'
            return f'file:///{abs_path}'
        except Exception:
            return match.group(0)

    try:
        new_text, count = pattern.subn(_replace, urdf_text)
        if count > 0:
            print(f"[nav2_slam_bringup] 已转换 {count} 个 package:// URI")
        return new_text
    except Exception as exc:
        print(f"[nav2_slam_bringup] 转换 package:// 失败: {exc}")
        return urdf_text


def _candidate_model_paths() -> list:
    candidates = []
    # 1) 完整组合模型（底盘+机械臂）
    try:
        niryo_share = get_package_share_directory('niryo_one_description')
        candidates.append(os.path.join(niryo_share, 'urdf', 'niryo_scout_full.urdf.xacro'))
    except Exception:
        pass
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir, os.pardir, os.pardir))
    candidates.append(os.path.join(repo_root, 'niryo_one_description', 'urdf', 'niryo_scout_full.urdf.xacro'))

    # 2) 简易底盘模型
    try:
        scout_share = get_package_share_directory('scout_control')
        candidates.append(os.path.join(scout_share, 'urdf', 'scout_robot.urdf'))
        candidates.append(os.path.join(scout_share, 'urdf', 'scout_robot.xacro'))
    except Exception:
        pass
    candidates.append(os.path.join(repo_root, 'scout_control', 'urdf', 'scout_robot.urdf'))
    candidates.append(os.path.join(repo_root, 'scout_control', 'urdf', 'scout_robot.xacro'))
    return candidates


def _build_robot_description() -> Tuple[str, str]:
    urdf_text = ''
    rviz_model_path = ''
    for path in _candidate_model_paths():
        if not path or not os.path.exists(path):
            continue
        try:
            if path.endswith('.xacro'):
                result = subprocess.run(['xacro', path, 'prefix:='], capture_output=True, text=True)
                if result.returncode != 0 or not result.stdout.strip():
                    result = subprocess.run(['xacro', path], capture_output=True, text=True)
                if result.returncode == 0 and result.stdout.strip():
                    urdf_text = result.stdout
                    print(f"[nav2_slam_bringup] 使用模型: {path}")
                else:
                    print(f"[nav2_slam_bringup] 解析 {path} 失败: {result.stderr}")
                    continue
            else:
                with open(path, 'r', encoding='utf-8') as handle:
                    urdf_text = handle.read()
                    print(f"[nav2_slam_bringup] 使用模型: {path}")
            if urdf_text:
                resolved = _resolve_package_uris(urdf_text)
                fd, temp_path = tempfile.mkstemp(prefix='nav2_scout_model_', suffix='.urdf')
                os.close(fd)
                with open(temp_path, 'w', encoding='utf-8') as handle:
                    handle.write(resolved)
                rviz_model_path = temp_path
                return resolved, rviz_model_path
        except Exception as exc:
            print(f"[nav2_slam_bringup] 加载模型失败 {path}: {exc}")

    if not urdf_text:
        urdf_text = '''<?xml version="1.0"?>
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
    <parent link="base_link"/>
    <child link="laser"/>
    <origin xyz="0.1 0 0.1" rpy="0 0 0"/>
  </joint>
</robot>'''
    resolved = _resolve_package_uris(urdf_text)
    fd, temp_path = tempfile.mkstemp(prefix='nav2_scout_model_', suffix='.urdf')
    os.close(fd)
    with open(temp_path, 'w', encoding='utf-8') as handle:
        handle.write(resolved)
    print("[nav2_slam_bringup] 使用默认内置简化模型")
    return resolved, temp_path


def _as_bool(value) -> bool:
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def _generate_rviz_default_config(robot_description_file: str, fixed_frame: str = 'map', show_robot: bool = True) -> str:
    enabled_robot = 'true' if (show_robot and robot_description_file and os.path.exists(robot_description_file)) else 'false'
    description_file = robot_description_file if (robot_description_file and os.path.exists(robot_description_file)) else ''
    config_text = f'''Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: nav2_rviz_plugins/Navigation 2
    Name: Navigation2
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Grid
      Enabled: true
      Name: Grid
      Cell Size: 1
      Plane: XY
      Plane Cell Count: 20
      Color: 125; 125; 125
    - Class: rviz_default_plugins/TF
      Enabled: true
      Name: TF
      Show Arrows: true
      Show Axes: true
      Show Names: true
    - Class: rviz_default_plugins/Map
      Enabled: true
      Name: Map
      Topic: /map
      Update Topic: /map_updates
    - Class: rviz_default_plugins/Map
      Enabled: true
      Name: GlobalCostmap
      Topic: /global_costmap/costmap
      Update Topic: /global_costmap/costmap_updates
      Color Scheme: map
      Alpha: 0.8
      Draw Behind: true
    - Class: rviz_default_plugins/Map
      Enabled: true
      Name: LocalCostmap
      Topic: /local_costmap/costmap
      Update Topic: /local_costmap/costmap_updates
      Color Scheme: costmap
      Alpha: 0.6
    - Class: rviz_default_plugins/LaserScan
      Enabled: true
      Name: LaserScan
      Topic: /scan
    - Class: rviz_default_plugins/Path
      Enabled: true
      Name: Path
      Topic: /plan
      Color: 85; 255; 255
      Line Width: 0.03
      Buffer Length: 1
      Style: Lines
    - Class: rviz_default_plugins/Path
      Enabled: true
      Name: LocalPlan
      Topic: /local_plan
      Color: 255; 170; 0
      Line Width: 0.03
      Buffer Length: 1
      Style: Lines
    - Class: rviz_default_plugins/RobotModel
      Enabled: {enabled_robot}
      Name: RobotModel
      Description Source: File
      Description File: "{description_file}"
    - Class: rviz_default_plugins/PoseWithCovariance
      Enabled: true
      Name: AmclPose
      Topic: /amcl_pose
      Color: 0; 170; 255
    - Class: rviz_default_plugins/PoseArray
      Enabled: true
      Name: Particles
      Topic: /particlecloud
  Enabled: true
  Global Options:
    Fixed Frame: {fixed_frame}
  Tools:
    - Class: rviz_default_plugins/Interact
    - Class: rviz_default_plugins/SetInitialPose
      Topic: /initialpose
    - Class: nav2_rviz_plugins/GoalTool
      Topic: /goal_pose
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Target Frame: {fixed_frame}
'''
    fd, tmp_path = tempfile.mkstemp(prefix='nav2_scout_', suffix='.rviz')
    os.close(fd)
    with open(tmp_path, 'w', encoding='utf-8') as handle:
        handle.write(config_text)
    print(f"[nav2_slam_bringup] 已生成默认 RViz 配置: {tmp_path}")
    return tmp_path


def _make_rviz_action(rviz_model_file: str,
                      use_sim_time_cfg: LaunchConfiguration,
                      start_rviz_cfg: LaunchConfiguration,
                      rviz_config_cfg: LaunchConfiguration,
                      rviz_fixed_frame_cfg: LaunchConfiguration,
                      rviz_show_robot_cfg: LaunchConfiguration,
                      rviz_publish_stub_tf_cfg: LaunchConfiguration,
                      rviz_log_level_cfg: LaunchConfiguration) -> OpaqueFunction:

    def _launch_rviz(context, *args, **kwargs):
        if not _as_bool(start_rviz_cfg.perform(context)):
            return []

        use_sim = _as_bool(use_sim_time_cfg.perform(context))
        fixed_frame = rviz_fixed_frame_cfg.perform(context) or 'map'
        show_robot = _as_bool(rviz_show_robot_cfg.perform(context))
        config_candidate = rviz_config_cfg.perform(context)
        if config_candidate:
            config_candidate = os.path.abspath(config_candidate)
        if not config_candidate or not os.path.exists(config_candidate):
            config_candidate = _generate_rviz_default_config(rviz_model_file, fixed_frame, show_robot)

        nodes = []

        if _as_bool(rviz_publish_stub_tf_cfg.perform(context)):
            print('[nav2_slam_bringup] rviz_publish_stub_tf=true，将发布静态 map->odom 与 odom->base_link 以便预览。实际运行时若已有底盘/AMCL提供TF，请改为 false。')
            nodes.append(Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='rviz_stub_map_to_odom',
                arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
                output='screen'
            ))
            nodes.append(Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='rviz_stub_odom_to_base',
                arguments=['0', '0', '0', '0', '0', '0', 'odom', 'base_link'],
                output='screen'
            ))

        log_level = rviz_log_level_cfg.perform(context) or 'error'
        rviz_args = ['-d', config_candidate]
        if log_level:
            rviz_args += ['--ros-args', '--log-level', log_level]

        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            parameters=[{'use_sim_time': use_sim}],
            arguments=rviz_args
        ))

        return nodes

    return OpaqueFunction(function=_launch_rviz)


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    map_yaml_file = LaunchConfiguration('map', default='/home/sdurobot/armrobot/src/maps/armrobot.yaml')
    params_file = LaunchConfiguration(
        'params_file',
        default=os.path.normpath(os.path.join(
            get_package_share_directory('scout_control'),
            'config',
            'nav2_params1.yaml')))
    publish_odom_tf = LaunchConfiguration('publish_odom_tf', default='true')
    can_port = LaunchConfiguration('can_port', default='can2')
    can_bustype = LaunchConfiguration('can_bustype', default='socketcan')
    is_scout_omni = LaunchConfiguration('is_scout_omni', default='false')
    passive_mode = LaunchConfiguration('passive_mode', default='false')
    max_linear_speed = LaunchConfiguration('max_linear_speed', default='1.5')
    max_angular_speed = LaunchConfiguration('max_angular_speed', default='1.5')
    max_lateral_speed = LaunchConfiguration('max_lateral_speed', default='1.0')
    # 新增：可配置AMCL关键参数（仿照JP6.2常用设置），无需手动改yaml
    amcl_scan_topic = LaunchConfiguration('amcl_scan_topic', default='/scan')
    amcl_set_initial_pose = LaunchConfiguration('amcl_set_initial_pose', default='false')
    amcl_base_frame_id = LaunchConfiguration('amcl_base_frame_id', default='base_link')
    amcl_odom_frame_id = LaunchConfiguration('amcl_odom_frame_id', default='odom')
    amcl_global_frame_id = LaunchConfiguration('amcl_global_frame_id', default='map')
    start_rviz = LaunchConfiguration('start_rviz', default='true')
    rviz_config = LaunchConfiguration('rviz_config', default='')
    rviz_fixed_frame = LaunchConfiguration('rviz_fixed_frame', default='map')
    rviz_show_robot = LaunchConfiguration('rviz_show_robot', default='true')
    # rviz_publish_stub_tf: 仅在没有真实 TF（如单机预览）时开启；默认 false 以免覆盖 AMCL/map->odom
    rviz_publish_stub_tf = LaunchConfiguration('rviz_publish_stub_tf', default='false')
    rviz_log_level = LaunchConfiguration('rviz_log_level', default='error')

    # 1) 启动底盘与传感器（发布 odom/tf/scan）
    # 优先使用本包内稳定参数，避免临时文件合并触发驱动崩溃
    try:
        share_dir = get_package_share_directory('scout_control')
        lslidar_params = os.path.join(share_dir, 'config', 'lslidar_lsn10p.yaml')
    except Exception:
        lslidar_params = os.path.join(get_package_share_directory('lslidar_driver'), 'params', 'lsn10p.yaml')
    lidar_node = Node(
        package='lslidar_driver',
        executable='lslidar_driver_node',
        name='lslidar_driver_node',
        output='screen',
        emulate_tty=True,
        parameters=[lslidar_params],
        arguments=['--ros-args', '--log-level', 'warn']
    )

    scout_base_node = Node(
        package='scout_control',
        executable='scout_base_node',
        name='scout_base_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'pub_tf': publish_odom_tf},   # 由底盘节点发布 odom->base_link
            {'odom_frame': 'odom'},
            {'base_frame': 'base_footprint'},
            {'wheel_base': 0.48},
            {'odom_angular_scale': 0.53},
            {'port_name': can_port},
            {'can_bustype': can_bustype},
            {'is_scout_omni': is_scout_omni},
            {'passive_mode': passive_mode},
            {'max_linear_speed': max_linear_speed},
            {'max_angular_speed': max_angular_speed},
            {'max_lateral_speed': max_lateral_speed},
            {'linear_forward_scale': 1.0},
            {'linear_backward_scale': 2.0},
            {'angular_left_scale': 1.0},
            {'angular_right_scale': 2.0},
            {'linear_min_command': 1},
            {'angular_min_command': 1}
        ],
        remappings=[('/cmd_vel', '/cmd_vel'), ('/odom', '/odom')],
        arguments=['--ros-args', '--log-level', 'warn']
    )

    robot_description_text, rviz_model_path = _build_robot_description()

    # Robot state publisher (底盘与机械臂 TF)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description_text},
            {'use_sim_time': use_sim_time}
        ]
    )

    # 发布机械臂关节状态（保持默认姿态）
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='robot_joint_state_publisher',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time}
        ]
    )

    nav_min_speed_control = Node(
        package='scout_control',
        executable='scout_nav_min_speed_control',
        name='scout_nav_min_speed_control',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'max_linear_speed': 0.001},
            {'max_angular_speed': 0.001},
            {'linear_forward_scale': 1.0},
            {'linear_backward_scale': 2.0},
            {'angular_left_scale': 1.0},
            {'angular_right_scale': 2.0},
            {'linear_min_command': 0},
            {'angular_min_command': 0},
            {'command_timeout': 0.3},
            {'control_rate': 50.0},
            {'can_channel': can_port},
            {'can_bitrate': 500000},
            {'stop_distance': 0.30},
            {'angular_stop_threshold': 0.001},
            {'angular_resume_threshold': 0.0003},
            {'angular_deadband': 0.00005},
            {'max_turn_during_drive': 0.0003},
            {'max_turn_during_drive_at_start': 0.00015},
            {'straight_transition_linear_threshold': 0.00002},
            {'angular_slowdown_start': 0.0008},
            {'linear_slowdown_min_scale': 0.2},
            {'angular_block_linear_threshold': 0.00005}
        ],
        remappings=[('/cmd_vel', '/cmd_vel')]
    )

    rviz_action = _make_rviz_action(
        rviz_model_file=rviz_model_path,
        use_sim_time_cfg=use_sim_time,
        start_rviz_cfg=start_rviz,
        rviz_config_cfg=rviz_config,
        rviz_fixed_frame_cfg=rviz_fixed_frame,
        rviz_show_robot_cfg=rviz_show_robot,
        rviz_publish_stub_tf_cfg=rviz_publish_stub_tf,
        rviz_log_level_cfg=rviz_log_level
    )

    # 基础静态TF：base_footprint -> base_link（与base_link重合，可按需设置微小Z偏移）
    basefoot_to_baselink_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='basefoot_to_baselink_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'base_link'],
        output='screen'
    )

    base_to_laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'laser'],
        output='screen'
    )

    # 提供 world -> map 的存在性，避免早期“map不存在”的报错；map->odom 仍由 AMCL 动态发布
    world_to_map_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_map_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'map'],
        output='screen'
    )

    # 2) 直接包含官方 Nav2 bringup（AMCL + map_server + Planner/Controller/BT）
    #    使用RewrittenYaml按需覆盖一些常用AMCL参数（scan_topic等），以适配不同雷达/坐标系配置
    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key='',
        param_rewrites={
            'use_sim_time': use_sim_time,
            'scan_topic': amcl_scan_topic,
            'set_initial_pose': amcl_set_initial_pose,
            'base_frame_id': amcl_base_frame_id,
            'odom_frame_id': amcl_odom_frame_id,
            'global_frame_id': amcl_global_frame_id,
        },
        convert_types=True
    )

    nav2_bringup_launch = None
    try:
        nav2_bringup_share = get_package_share_directory('nav2_bringup')
        nav2_bringup_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'slam': 'False',                # 禁用 SLAM，走 AMCL 定位
                'map': map_yaml_file,           # 指定地图 YAML
                'use_sim_time': use_sim_time,
                'autostart': 'True',
                'use_composition': 'False',     # 关闭组件化，便于单独调试/查看进程
                'log_level': 'warn',            # 降低日志级别，屏蔽INFO提示
                'params_file': configured_params,
                'default_bt_xml_filename': os.path.join(get_package_share_directory('scout_control'), 'config', 'bt_rotate_straight_with_avoidance.xml')
             }.items()
        )
    except Exception:
        # 回退到 apt 安装路径中的 nav2_bringup（如果存在），否则输出明确的错误提示
        fallback_nav2 = '/opt/ros/humble/share/nav2_bringup/launch/bringup_launch.py'
        if os.path.exists(fallback_nav2):
            nav2_bringup_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(fallback_nav2),
                launch_arguments={
                    'slam': 'False',
                    'map': map_yaml_file,
                    'use_sim_time': use_sim_time,
                    'autostart': 'True',
                    'use_composition': 'False',
                    'log_level': 'warn',
                    'params_file': configured_params,
                    'default_bt_xml_filename': os.path.join(get_package_share_directory('scout_control'), 'config', 'bt_rotate_straight_with_avoidance.xml')
                 }.items()
            )
        else:
            from launch.actions import LogError
            nav2_bringup_launch = LogError(msg=(
                '未找到 nav2_bringup 包，也没有在默认安装路径找到 bringup_launch.py\n'
                '请执行: sudo apt install ros-humble-nav2-bringup\n'
                '或确保存在路径: ' + fallback_nav2
            ))

    return LaunchDescription([
        # 统一ROS时间源到 use_sim_time（实机为 false；仿真改为 true）
        SetEnvironmentVariable('ROS_USE_SIM_TIME', use_sim_time),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='是否使用仿真时间'),
        DeclareLaunchArgument('map', default_value='/home/sdurobot/armrobot/src/maps/armrobot.yaml', description='地图yaml路径（AMCL定位）'),
         DeclareLaunchArgument('params_file', default_value=_default_params_path(), description='Nav2 参数文件路径（默认指向本包 nav2_params1.yaml）'),
        DeclareLaunchArgument('publish_odom_tf', default_value='true', description='是否由底盘节点发布 odom->base_link TF'),
        DeclareLaunchArgument('can_port', default_value='can2', description='底盘 CAN 设备名'),
        DeclareLaunchArgument('can_bustype', default_value='socketcan', description='python-can bustype 参数'),
        DeclareLaunchArgument('is_scout_omni', default_value='false', description='是否启用全向模式（Scout Mini Omni）'),
        DeclareLaunchArgument('passive_mode', default_value='false', description='底盘节点是否仅监听（不发送控制帧）'),
        DeclareLaunchArgument('max_linear_speed', default_value='1.5', description='底盘线速度上限 (m/s)'),
        DeclareLaunchArgument('max_angular_speed', default_value='1.5', description='底盘角速度上限 (rad/s)'),
        DeclareLaunchArgument('max_lateral_speed', default_value='1.0', description='底盘横向速度上限 (m/s, 全向模式用)'),
        # 新增：AMCL关键参数（可覆盖yaml内同名字段）
        DeclareLaunchArgument('amcl_scan_topic', default_value='/scan', description='AMCL使用的激光话题名'),
        DeclareLaunchArgument('amcl_set_initial_pose', default_value='false', description='AMCL是否从参数初始位姿启动'),
        DeclareLaunchArgument('amcl_base_frame_id', default_value='base_link', description='机器人底盘坐标系'),
        DeclareLaunchArgument('amcl_odom_frame_id', default_value='odom', description='里程计坐标系'),
        DeclareLaunchArgument('amcl_global_frame_id', default_value='map', description='全局坐标系'),
        DeclareLaunchArgument('start_rviz', default_value='true', description='是否自动启动RViz'),
        DeclareLaunchArgument('rviz_config', default_value='', description='自定义RViz配置文件路径'),
        DeclareLaunchArgument('rviz_fixed_frame', default_value='map', description='RViz固定坐标系'),
        DeclareLaunchArgument('rviz_show_robot', default_value='true', description='默认配置中是否显示机器人模型'),
        DeclareLaunchArgument('rviz_publish_stub_tf', default_value='false', description='调试用：仅在无底盘/AMCL时发布静态 map->odom 和 odom->base_link TF'),
        DeclareLaunchArgument('rviz_log_level', default_value='error', description='RViz 日志级别（error/warn/info/debug）'),
        # 本机底盘/传感器/模型
        lidar_node,
        scout_base_node,
        nav_min_speed_control,
        joint_state_publisher,
        robot_state_publisher,
        basefoot_to_baselink_tf,
        base_to_laser_tf,
        world_to_map_tf,
        rviz_action,
        # 官方 Nav2 bringup
        nav2_bringup_launch,
    ])
