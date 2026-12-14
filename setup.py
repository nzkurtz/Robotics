import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'hoop_shooter'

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
    maintainer='pi',
    maintainer_email='pi@todo.todo',
    description='Drive to a calibrated spot in front of the hoop and launch the ball.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'launcher_node = hoop_shooter.launcher_node:main',
            'motors_node = hoop_shooter.motors_node:main',
            'shooter_node = hoop_shooter.shooter_node:main',
            'calibrate_node = hoop_shooter.calibrate_node:main',
        ],
    },
)
