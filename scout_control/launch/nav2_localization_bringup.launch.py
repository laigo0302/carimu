#!/usr/bin/env python3
"""
树莓派端综合启动（定位导航，基于已保存地图）：
- 启动底盘与传感器（引用现有 robot_bringup.launch.py，禁用 SLAM）
- 启动 Nav2 bringup（AMCL + map_server + 规划控制），加载已保存地图

使用示例（在树莓派上执行）：
  ros2 launch scout_control nav2_localization_bringup.launch.py \
    use_sim_time:=false \
    map:"/绝对路径/到/armrobot.yaml" \
    params_file:"/绝对路径/到/nav2_params_localization.yaml"

若未传 map，将尝试从以下位置自动解析：
- 环境变量 ARMROBOT_MAP 或 MAP_FILE 指向的路径
- 安装包 share/scout_control/maps 下的任意 .yaml（优先 armrobot.yaml）
- 常见路径 /home/<user>/maps/armrobot.yaml（如 csx1/ubuntu/pi）
若均未找到，将回退到 /home/csx1/maps/armrobot.yaml 并给出明确提示
若未传 params_file，将使用本包 config/nav2_params_localization.yaml
"""

import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.actions import SetLaunchConfiguration


def _repo_root() -> str:
    # 本文件位于: <repo>/armrobot/scout_control/launch/
    return os.path.abspath(os.path.join(os.path.dirname(__file__), os.pardir, os.pardir, os.pardir))


def _default_map_path() -> str:
    # 1) 环境变量优先
    for key in ('ARMROBOT_MAP', 'MAP_FILE'):
        try:
            p = os.environ.get(key, '').strip()
            if p and os.path.exists(p):
                return os.path.normpath(p)
        except Exception:
            pass
    # 2) 安装包共享目录下的 maps 目录
    try:
        from ament_index_python.packages import get_package_share_directory
        share_dir = get_package_share_directory('scout_control')
        maps_dir = os.path.normpath(os.path.join(share_dir, 'maps'))
        preferred = os.path.join(maps_dir, 'armrobot.yaml')
        if os.path.exists(preferred):
            return os.path.normpath(preferred)
        if os.path.isdir(maps_dir):
            for name in os.listdir(maps_dir):
                if name.endswith('.yaml'):
                    return os.path.normpath(os.path.join(maps_dir, name))
    except Exception:
        pass
    # 3) 常见用户目录下的默认地图
    for candidate in (
        '/home/csx1/maps/armrobot.yaml',
        '/home/ubuntu/maps/armrobot.yaml',
        '/home/pi/maps/armrobot.yaml',
    ):
        if os.path.exists(candidate):
            return os.path.normpath(candidate)
    # 4) 兜底返回原路径（可能不存在，启动时会打印警告）
    return os.path.normpath('/home/csx1/maps/armrobot.yaml')


def _default_params_path() -> str:
    # 优先使用安装后的包共享目录，确保通过 ros2 launch 能正确找到参数文件
    try:
        from ament_index_python.packages import get_package_share_directory
        share_dir = get_package_share_directory('scout_control')
        path = os.path.normpath(os.path.join(share_dir, 'config', 'nav2_params_localization.yaml'))
        if os.path.exists(path):
            return path
    except Exception:
        pass
    # 回退：源码树相对路径（便于未安装直接用文件路径启动时使用）
    return os.path.normpath(os.path.join(os.path.dirname(__file__), os.pardir, os.pardir, 'config', 'nav2_params_localization.yaml'))


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    map_yaml_file = LaunchConfiguration('map', default=_default_map_path())
    params_file = LaunchConfiguration('params_file', default=_default_params_path())
    patch_nav2 = LaunchConfiguration('patch_nav2', default='true')
    initial_pose_x = LaunchConfiguration('initial_pose_x', default='0.0')
    initial_pose_y = LaunchConfiguration('initial_pose_y', default='0.0')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw', default='0.0')

    # 启动期打印最终解析到的参数文件与地图文件，避免路径混淆
    def _log_params(context, *args, **kwargs):
        pf = params_file.perform(context)
        try:
            abspath = os.path.abspath(pf)
        except Exception:
            abspath = pf
        print(f"[nav2_localization_bringup] params_file resolved: {abspath}")
        return []

    def _log_map(context, *args, **kwargs):
        mf = map_yaml_file.perform(context)
        try:
            abspath = os.path.abspath(mf)
        except Exception:
            abspath = mf
        exists = os.path.exists(abspath)
        print(f"[nav2_localization_bringup] map resolved: {abspath} (exists={exists})")
        if not exists:
            print("[nav2_localization_bringup][WARNING] 地图文件未找到！请通过 'map:=/path/to/map.yaml' 传入正确路径，或设置环境变量 ARMROBOT_MAP/MAP_FILE。")
        return []

    # 在运行时修补 Nav2 参数中的已知问题：
    # 1) smoother_server 插件类型强制改为 "nav2_smoother::SimpleSmoother"
    # 2) AMCL 设置启用初始位姿，避免启动阶段持续 WARN（默认 0,0,0，可在命令行带参覆盖）
    def _patch_params(context, *args, **kwargs):
        try:
            do_patch = patch_nav2.perform(context).lower() in ('1', 'true', 'yes', 'on')
        except Exception:
            do_patch = True
        if not do_patch:
            print('[nav2_localization_bringup] patch_nav2=false, 跳过参数修补。')
            return []

        pf = params_file.perform(context)
        try:
            src = os.path.abspath(pf)
        except Exception:
            src = pf
        if not os.path.exists(src):
            print(f"[nav2_localization_bringup][WARNING] 无法修补参数文件，路径不存在: {src}")
            return []

        try:
            with open(src, 'r', encoding='utf-8') as f:
                content = f.read()
        except Exception as e:
            print(f"[nav2_localization_bringup][WARNING] 读取参数文件失败: {e}")
            return []

        orig_content = content
        # 修补 smoother_server 插件类型及ID大小写
        content = content.replace('nav2_smoother/SimpleSmoother', 'nav2_smoother::SimpleSmoother')
        content = content.replace('smoother_plugins: ["SimpleSmoother"]', 'smoother_plugins: ["simple_smoother"]')
        content = content.replace('\n    SimpleSmoother:', '\n    simple_smoother:')

        # 修补 AMCL 初始位姿
        content = content.replace('set_initial_pose: false', 'set_initial_pose: true')
        # 提示最终使用的初始位姿（数值由 AMCL 默认或用户传参决定）
        try:
            x = initial_pose_x.perform(context)
            y = initial_pose_y.perform(context)
            yaw = initial_pose_yaw.perform(context)
            print(f"[nav2_localization_bringup] AMCL 初始位姿参数: x={x}, y={y}, yaw={yaw} (若未在YAML中声明，将使用AMCL默认值/此处传参) ")
        except Exception:
            pass

        changed = (content != orig_content)
        if not changed:
            print('[nav2_localization_bringup] 参数文件无需修补。')
            return []

        # 写入临时补丁文件
        try:
            fd, tmp_path = tempfile.mkstemp(prefix='nav2_params_patched_', suffix='.yaml')
            os.close(fd)
            with open(tmp_path, 'w', encoding='utf-8') as f:
                f.write(content)
            print(f"[nav2_localization_bringup] 已生成补丁参数文件: {tmp_path}")
            # 用补丁文件替换传递给 nav2_bringup 的 params_file
            return [SetLaunchConfiguration('params_file', tmp_path)]
        except Exception as e:
            print(f"[nav2_localization_bringup][WARNING] 写入补丁参数失败: {e}")
            return []

    log_params_action = OpaqueFunction(function=_log_params)
    log_map_action = OpaqueFunction(function=_log_map)
    patch_params_action = OpaqueFunction(function=_patch_params)

    # 1) 启动底盘与传感器（禁用 SLAM，发布 odom/tf/scan）
    robot_bringup_path = os.path.join(os.path.dirname(__file__), 'robot_bringup.launch.py')
    robot_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(robot_bringup_path),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'start_slam': 'false',        # 重要：使用已知地图定位，必须禁止 SLAM
            'publish_odom_tf': 'true'     # 由底盘节点发布 odom->base_link
        }.items()
    )

    # 2) 启动 Nav2（AMCL + map_server + 规划控制）
    # 优先通过 ament 索引定位 nav2_bringup 的 bringup_launch.py
    nav2_bringup_launch = None
    try:
        from ament_index_python.packages import get_package_share_directory
        nav2_bringup_share = get_package_share_directory('nav2_bringup')
        nav2_bringup_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'slam': 'False',
                'map': map_yaml_file,
                'use_sim_time': use_sim_time,
                'autostart': 'True',
                'params_file': params_file
             }.items()
         )
    except Exception:
        # 回退到 apt 安装路径中的 nav2_bringup（如果存在），否则输出明确的错误提示而不是传入空路径
        fallback_nav2 = '/opt/ros/humble/share/nav2_bringup/launch/bringup_launch.py'
        if os.path.exists(fallback_nav2):
            nav2_bringup_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(fallback_nav2),
                launch_arguments={
                    'slam': 'False',
                    'map': map_yaml_file,
                    'use_sim_time': use_sim_time,
                    'autostart': 'True',
                    'params_file': params_file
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
        DeclareLaunchArgument('use_sim_time', default_value='false', description='是否使用仿真时间'),
        DeclareLaunchArgument('map', default_value=_default_map_path(), description='地图yaml路径（若未显式传入，将自动尝试解析常见位置）'),
        DeclareLaunchArgument('params_file', default_value=_default_params_path(), description='Nav2 参数文件路径'),
        DeclareLaunchArgument('patch_nav2', default_value='true', description='自动修补 smoother_server 插件类型与 AMCL 初始位姿配置'),
        DeclareLaunchArgument('initial_pose_x', default_value='0.0', description='AMCL 初始位姿 X（仅在参数文件未声明时生效）'),
        DeclareLaunchArgument('initial_pose_y', default_value='0.0', description='AMCL 初始位姿 Y（仅在参数文件未声明时生效）'),
        DeclareLaunchArgument('initial_pose_yaw', default_value='0.0', description='AMCL 初始位姿 Yaw（仅在参数文件未声明时生效）'),
        log_params_action,
        log_map_action,
        patch_params_action,  # 在包含 nav2_bringup 之前执行修补
        robot_stack,
        nav2_bringup_launch,
    ])
