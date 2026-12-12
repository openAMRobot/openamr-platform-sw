from glob import glob
import os

from setuptools import setup

package_name = 'openamrobot_nav2'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config', 'profiles'),
         glob('config/profiles/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='OpenAMRobot Maintainers',
    maintainer_email='botshare.ai@gmail.com',
    description=(
        'Nav2 bringup, configuration, maps, SLAM, localization, and '
        'navigation stack integration for OpenAMRobot.'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'navigate_to_pose_goal_proxy_node = '
            'openamrobot_nav2.navigate_to_pose_goal_proxy_node:main',
            'navigate_through_poses_goal_proxy_node = '
            'openamrobot_nav2.navigate_through_poses_goal_proxy_node:main',
            'goal_pose_forwarder_node = openamrobot_nav2.goal_pose_forwarder_node:main',
            'navigation_status_node = openamrobot_nav2.navigation_status_node:main',
            'safety_stop_gate_node = openamrobot_nav2.safety_stop_gate_node:main',
            'ui_cmd_vel_relay_node = openamrobot_nav2.ui_cmd_vel_relay_node:main',
        ],
    },
)
