from setuptools import setup

package_name = 'scout_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/scout_teleop.launch.py']),
        ('share/' + package_name + '/launch', ['launch/test_scout_control.launch.py']),
        ('share/' + package_name + '/launch', ['launch/display.launch.py']),
        ('share/' + package_name + '/launch', ['launch/robot_bringup.launch.py']),
        ('share/' + package_name + '/launch', ['launch/nav2_localization_bringup.launch.py']),
        ('share/' + package_name + '/launch', ['launch/nav2_slam_bringup.launch.py']),
        ('share/' + package_name + '/config', ['config/scout_navigation.rviz', 'config/nav2_params_localization.yaml', 'config/bt_rotate_straight_with_avoidance.xml', 'config/lslidar_lsn10p.yaml', 'config/nav2_params.yaml', 'config/nav2_params1.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='csx',
    maintainer_email='1434734497@qq.com',
    description='SCOUT MINI Keyboard Control',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_description_publisher = scout_control.robot_description_publisher:main',
            'scout_base_node = scout_control.scout_base_node:main',
            'scout_nav_min_speed_control = scout_control.scout_nav_min_speed_control:main',
        ],
    },
)



