import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'roomba'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/models/roomba_ld06', glob('models/roomba_ld06/*')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='Ethan',
    maintainer_email='ethantran1001@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'laptop = roomba.topic:main',
            'pi = roomba.sub:main',
            'lidar = roomba.lidar.lidar_node:main',
            'slam = roomba.slam.slam_node:main',
            'route_driver = roomba.slam.route_driver:main',
        ],
    },
)
