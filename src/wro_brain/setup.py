import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'wro_brain'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Logica di navigazione WRO 2027',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'straight_driver = wro_brain.straight_driver:main',
            'auto_initial_pose = wro_brain.auto_initial_pose:main',
        ],
    },
)