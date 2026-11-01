import os
from glob import glob
from setuptools import setup

package_name = 'hsmibot_gazebo'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hsmibot',
    maintainer_email='ubuntu@todo.todo',
    description='Gazebo Fortress simulation for HSMIBot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_rrc = hsmibot_gazebo.sim_rrc:main',
            'sim_motor_bridge = hsmibot_gazebo.sim_motor_bridge:main',
            'sim_tf_odom = hsmibot_gazebo.sim_tf_odom:main',
            'occupancy_world = hsmibot_gazebo.occupancy_world:main',
            'sim_localization_confirm = hsmibot_gazebo.sim_localization_confirm:main',
            'sim_mission = hsmibot_gazebo.sim_mission:main',
        ],
    },
)
