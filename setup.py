import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'fpv_kursova'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='artom',
    maintainer_email='madarijartom@gmail.com',
    description='Курсовий проєкт: автономний політ БПЛА в лабіринті',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'flight_test = fpv_kursova.main:main',
            'flight_target = fpv_kursova.flight_target_main:main',
            'planner = fpv_kursova.planner_node:main',
            'mock_map = fpv_kursova.mock_map_node:main',
            'spawn_obstacle = fpv_kursova.gz_obstacle:main',
        ],
    },
)
