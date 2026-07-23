from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'roboracer_china_2025'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='jetson',
    maintainer_email='jetson@todo.todo',
    description='Deterministic mapless reactive racing node',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mapless_reactive_node = '
            'roboracer_china_2025.mapless_reactive_node:main',
            'command_watchdog_node = '
            'roboracer_china_2025.command_watchdog_node:main',
            'jointv4_mco_sim_node = '
            'roboracer_china_2025.jointv4_mco_sim_node:main',
        ],
    },
)
