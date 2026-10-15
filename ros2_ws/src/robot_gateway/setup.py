from setuptools import find_packages, setup

setup(
    name='robot_gateway', version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/robot_gateway']),
        ('share/robot_gateway', ['package.xml']),
        ('share/robot_gateway/config', ['config/gateway.yaml']),
        ('share/robot_gateway/launch', ['launch/gateway.launch.py']),
    ],
    install_requires=['setuptools'],
    package_data={'robot_gateway': ['protocol/*.json']},
    extras_require={'test': ['pytest'],
                    'realtime': ['websockets==16.1.1', 'jsonschema==4.25.1']},
    zip_safe=True,
    maintainer='ubuntu', maintainer_email='ubuntu@todo.todo',
    description='Independent single-robot media integration gateway.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'robot_gateway_node = robot_gateway.node:main',
        'robot_gateway_queue = robot_gateway.cli:main',
    ]},
)
