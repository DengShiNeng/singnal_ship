from setuptools import find_packages, setup
from glob import glob
import os


package_name = 'singaboat_vrx'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'cfg'), glob('cfg/*.yaml')),

        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),

        (os.path.join('share', package_name, 'launch/playnack'), glob('launch/playback/*.launch.xml')),
        (os.path.join('share', package_name, 'launch/record'), glob('launch/record/*.launch.xml')),
        (os.path.join('share', package_name, 'launch/submissions'), glob('launch/submissions/*.launch.xml')),
        (os.path.join('share', package_name, 'launch/tasks'), glob('launch/tasks/*.launch.xml')),
        (os.path.join('share', package_name, 'launch/tools'), glob('launch/tools/*.launch.xml')),

        (os.path.join('share', package_name, 'urdf'), glob('urdf/**')),
        
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],

    entry_points={
        'console_scripts': [
            "singaboat_gymkhana_challenge = singaboat_vrx.singaboat_gymkhana_challenge:main",
            "singaboat_station_keeping    = singaboat_vrx.singaboat_station_keeping:main",
            "topic_subscribe_02           = singaboat_vrx.topic_subscribe_02:main",
            "singaboat_inverse_kinematics = singaboat_vrx.singaboat_inverse_kinematics:main"
        ],
    },
)
