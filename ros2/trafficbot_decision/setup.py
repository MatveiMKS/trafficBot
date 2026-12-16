import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'trafficbot_decision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='trafficBot',
    maintainer_email='trafficbot@todo.todo',
    description='Behavior tree de décision du trafficBot',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'decision_node = trafficbot_decision.decision_node:main',
            'fake_detections = trafficbot_decision.fake_detections:main',
            'cmd_vel_mux = trafficbot_decision.cmd_vel_mux:main',
            'flotte_node = trafficbot_decision.flotte_node:main',
            'robots_lidar = trafficbot_decision.robots_lidar_node:main',
        ],
    },
)
