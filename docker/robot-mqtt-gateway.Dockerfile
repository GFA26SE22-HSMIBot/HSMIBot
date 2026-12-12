# The official ROS Humble ros-base image supports linux/arm64. Record an approved
# immutable multiarch digest in ROS_BASE_IMAGE before controlled deployment.
ARG ROS_BASE_IMAGE=ros:humble-ros-base-jammy
FROM ${ROS_BASE_IMAGE}

USER root
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip python3-yaml python3-numpy alsa-utils ros-humble-rclpy ros-humble-std-msgs ros-humble-rmw-cyclonedds-cpp \
    ros-humble-tf2-ros ros-humble-geometry-msgs ros-humble-sensor-msgs ros-humble-lifecycle-msgs ros-humble-std-srvs \
    ros-humble-action-msgs ros-humble-nav2-msgs ros-humble-nav-msgs ros-humble-rcl-interfaces \
    && rm -rf /var/lib/apt/lists/*
COPY ros2_ws/src/robot_mqtt_gateway/requirements-mqtt.txt /tmp/requirements-mqtt.txt
RUN python3 -m pip install --no-cache-dir -r /tmp/requirements-mqtt.txt
COPY ros2_ws/src/robot_mqtt_gateway /opt/robot-mqtt-gateway
RUN python3 -m pip install --no-cache-dir --no-deps --no-build-isolation /opt/robot-mqtt-gateway \
    && groupadd --gid 10001 mqttgateway \
    && useradd --uid 10001 --gid 10001 --no-create-home --shell /usr/sbin/nologin mqttgateway \
    && mkdir -p /var/lib/hsmibot-mqtt \
    && chown 10001:10001 /var/lib/hsmibot-mqtt \
    && chmod 0700 /var/lib/hsmibot-mqtt
COPY ops/mqtt/entrypoint.sh /usr/local/bin/robot-mqtt-entrypoint
COPY ops/mqtt/c8_observe.py /usr/local/bin/c8-observe.py
RUN chmod 0755 /usr/local/bin/robot-mqtt-entrypoint
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 ROS_LOG_DIR=/tmp/ros-log ROS_HOME=/tmp/ros \
    ROS_DOMAIN_ID=78 \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
USER 10001:10001
WORKDIR /opt/robot-mqtt-gateway
ENTRYPOINT ["/usr/local/bin/robot-mqtt-entrypoint"]
# An unconfigured image invocation only prints CLI help. No runtime starts.
CMD ["--help"]
