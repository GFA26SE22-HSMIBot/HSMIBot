from setuptools import find_packages, setup

setup(
    name='robot_mqtt_gateway', version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={'robot_mqtt_gateway': ['schema/mqtt-v2.schema.json', 'resources/fire_alarm.wav']},
    data_files=[('share/ament_index/resource_index/packages', ['resource/robot_mqtt_gateway']),
                ('share/robot_mqtt_gateway', ['package.xml'])],
    install_requires=['setuptools', 'paho-mqtt==2.1.0', 'jsonschema==4.19.2'],
    entry_points={'console_scripts': ['robot_mqtt_gateway = robot_mqtt_gateway.__main__:main',
                                      'robot_mqtt_telemetry = robot_mqtt_gateway.telemetry:main']},
    maintainer='HSMIBot', maintainer_email='maintainers@example.invalid',
    description='MQTT v2 isolated one-second WAIT bridge', license='Apache-2.0',
)
