import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'uav_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ignacio',
    maintainer_email='uavinformaticaignacio@gmail.com',
    description='Detección de objetos con YOLO y seguimiento de objetivos en 3D.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'yolo_detector = uav_perception.yolo_detector:main',
            'target_tracker = uav_perception.target_tracker:main',
        ],
    },
)
