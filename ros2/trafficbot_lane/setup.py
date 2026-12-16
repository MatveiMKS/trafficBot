import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'trafficbot_lane'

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
    description='Suivi de couloir par LiDAR et demi-tour du trafficBot',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'corridor_follower = trafficbot_lane.corridor_follower:main',
            'u_turn_server = trafficbot_lane.u_turn_server:main',
            'u_turn_check = trafficbot_lane.u_turn_check:main',
        ],
    },
)
