import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'trafficbot_detection'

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
    description='Détection des panneaux du trafficBot (YOLO ONNX)',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'detection_node = trafficbot_detection.detection_node:main',
        ],
    },
)
