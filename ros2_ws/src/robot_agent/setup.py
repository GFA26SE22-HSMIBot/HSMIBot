from setuptools import find_packages, setup

package_name = 'robot_agent'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            'share/' + package_name + '/config',
            [
                'config/world_model.json',
            ],
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description=(
        'Robot workflow agent with step dispatching and navigation '
        'execution for GFA26SE22-HSMIBot.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_agent_node = robot_agent.agent_node:main',
            'robot_agent_wait_only_test_node = robot_agent.wait_only_test_node:main',
            'robot_agent_effects = robot_agent.effects_agent:main',
            'robot_environment_monitor = robot_agent.environment_monitor:main',
            'robot_media_capture = robot_agent.media.node:main',
        ],
    },
)
