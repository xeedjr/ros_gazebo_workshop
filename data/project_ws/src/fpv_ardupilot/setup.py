from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'fpv_ardupilot'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bogdan',
    maintainer_email='bogdan@todo.todo',
    description='MAVLink command/RC bridge and RTAB-Map GPS injection for ArduPilot SITL',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mavlink_cmd_node = fpv_ardupilot.mavlink_cmd_node:main',
            'rtabmap_gps_node = fpv_ardupilot.rtabmap_gps_node:main',
            'nav_goal_node = fpv_ardupilot.nav_goal_node:main',
            'goal_bridge_node = fpv_ardupilot.goal_bridge_node:main',
            'synthetic_traj_node = fpv_ardupilot.synthetic_traj_node:main',
            'planner_status_node = fpv_ardupilot.planner_status_node:main',
            'planner_path_history_node = fpv_ardupilot.planner_path_history_node:main',
            'random_goal_node = fpv_ardupilot.random_goal_node:main',
        ],
    },
)
