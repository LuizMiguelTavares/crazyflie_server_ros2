from glob import glob

from setuptools import find_packages, setup

package = 'crazyflie_server'

setup(
    name=package,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package}']),
        (f'share/{package}', ['package.xml']),
        (f'share/{package}/launch', glob('launch/*.launch.py')),
        (f'share/{package}/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Luiz Miguel',
    maintainer_email='luiz.m.tavares@edu.ufes.br',
    description='ROS 2 server for Crazyflie drones',
    license='TODO',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'server = crazyflie_server.server_node:main',
        'xbox = crazyflie_server.xbox_node:main',
    ]},
)
