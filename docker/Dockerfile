FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
ENV LANG=en_US.UTF-8
ENV LC_ALL=en_US.UTF-8

# ---------------------------------------------
# Basic Ubuntu packages
# ---------------------------------------------
RUN apt-get update && apt-get install -y \
    locales \
    software-properties-common \
    curl \
    wget \
    ca-certificates \
    gnupg2 \
    lsb-release \
    sudo \
    git \
    nano \
    vim \
    build-essential \
    cmake \
    python3 \
    python3-pip \
    python3-dev \
    python3-venv \
    python3-serial \
    usbutils \
    v4l-utils \
    iproute2 \
    iputils-ping \
    net-tools \
    && locale-gen en_US.UTF-8

# ---------------------------------------------
# Ubuntu Universe
# ---------------------------------------------
RUN add-apt-repository universe -y

# ---------------------------------------------
# ROS 2 repository key
# ---------------------------------------------
RUN curl -sSL \
    https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg

# ---------------------------------------------
# ROS 2 repository for Ubuntu 22.04 Jammy
# ---------------------------------------------
RUN echo \
"deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu jammy main" \
> /etc/apt/sources.list.d/ros2.list

# ---------------------------------------------
# ROS 2 Humble
# ---------------------------------------------
RUN apt-get update && apt-get install -y \
    ros-humble-desktop \
    ros-dev-tools \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-vcstool \
    ros-humble-teleop-twist-keyboard \
    ros-humble-robot-localization \
    ros-humble-slam-toolbox \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup

# ---------------------------------------------
# Create normal ubuntu user
# ---------------------------------------------
RUN if ! id ubuntu >/dev/null 2>&1; then \
      groupadd -g 1000 ubuntu && \
      useradd -m -u 1000 -g 1000 -s /bin/bash ubuntu; \
    fi && \
    usermod -aG sudo,dialout,video,audio ubuntu && \
    echo "ubuntu ALL=(ALL) NOPASSWD:ALL" \
    > /etc/sudoers.d/ubuntu

# ---------------------------------------------
# Automatically load ROS
# ---------------------------------------------
RUN echo "source /opt/ros/humble/setup.bash" \
    >> /home/ubuntu/.bashrc

# Automatically load HSMIBot workspace when available
RUN echo \
'if [ -f /home/ubuntu/ros2_ws/install/setup.bash ]; then source /home/ubuntu/ros2_ws/install/setup.bash; fi' \
    >> /home/ubuntu/.bashrc

RUN chown -R ubuntu:ubuntu /home/ubuntu

USER ubuntu

WORKDIR /home/ubuntu

CMD ["/bin/bash"]
