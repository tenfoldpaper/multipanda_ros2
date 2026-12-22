# =======================================================================================
# Docker Development Environment for multipanda_ros2 (ROS 2 Jazzy)
#
# The image contains no user-specific data. The "developer" user is created by
# entrypoint.sh when the container starts, with the UID/GID of the host user, so the same
# image works for everyone.
# =======================================================================================
FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive
ENV PIP_DISABLE_PIP_VERSION_CHECK=1

# libfranka 0.9.2 is the last release that supports the Panda (FER)
ARG LIBFRANKA_VERSION=0.9.2

# *********************************************************
# Core Ubuntu Packages
# *********************************************************
# The base image ships an "ubuntu" user with UID 1000, which would clash with host users.
RUN (userdel -r ubuntu 2>/dev/null || true) && \
    echo 'root:install' | chpasswd && \
    apt-get update && apt-get install -y \
    software-properties-common build-essential cmake ninja-build git wget curl zip sudo gosu \
    nano net-tools lsof pulseaudio iputils-ping iproute2 \
    clang clang-format clang-tidy \
    libpoco-dev libeigen3-dev libyaml-cpp-dev libboost-thread-dev libboost-chrono-dev \
    libgl1 libgl1-mesa-dri \
    python3-pip python3-argcomplete python3-serial python3-matplotlib python3-scipy python3-pytest \
    && ln -sf /usr/bin/python3 /usr/bin/python \
    && rm -rf /var/lib/apt/lists/*

# NumPy stays below 2, because the ROS 2 Jazzy Python packages are built against 1.26
RUN python3 -m pip install --break-system-packages "numpy<2" panda-python

# *********************************************************
# Source Builds
# *********************************************************
# libfranka (installed to /opt/libfranka)
# <cstdint> is included explicitly, because 0.9.2 relies on older GCC versions doing so.
RUN git clone --branch ${LIBFRANKA_VERSION} --depth 1 --recurse-submodules --shallow-submodules \
        https://github.com/frankarobotics/libfranka.git /tmp/libfranka && \
    cmake -S /tmp/libfranka -B /tmp/libfranka/build -G Ninja \
        -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF \
        -DCMAKE_CXX_FLAGS="-include cstdint" \
        -DCMAKE_INSTALL_PREFIX=/opt/libfranka && \
    cmake --build /tmp/libfranka/build && \
    cmake --install /tmp/libfranka/build && \
    rm -rf /tmp/libfranka && \
    echo /opt/libfranka/lib > /etc/ld.so.conf.d/libfranka.conf && ldconfig

ENV CMAKE_PREFIX_PATH=/opt/libfranka

# *********************************************************
# ROS 2 and Special Repositories
# *********************************************************
RUN add-apt-repository -y ppa:dqrobotics-dev/release && \
    apt-get update && apt-get install -y \
    libdqrobotics \
    ros-jazzy-ament-clang-format \
    ros-jazzy-ament-cmake-clang-format \
    ros-jazzy-ament-cmake-clang-tidy \
    ros-jazzy-ament-flake8 \
    ros-jazzy-angles \
    ros-jazzy-backward-ros \
    ros-jazzy-camera-info-manager \
    ros-jazzy-control-msgs \
    ros-jazzy-control-toolbox \
    ros-jazzy-controller-interface \
    ros-jazzy-controller-manager \
    ros-jazzy-force-torque-sensor-broadcaster \
    ros-jazzy-generate-parameter-library \
    ros-jazzy-hardware-interface \
    ros-jazzy-hardware-interface-testing \
    ros-jazzy-joint-state-broadcaster \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-joint-trajectory-controller \
    ros-jazzy-joy \
    ros-jazzy-launch-testing \
    ros-jazzy-moveit \
    ros-jazzy-nav-msgs \
    ros-jazzy-realtime-tools \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-control-test-assets \
    ros-jazzy-rosbridge-server \
    ros-jazzy-rqt \
    ros-jazzy-rqt-common-plugins \
    ros-jazzy-rqt-controller-manager \
    ros-jazzy-rqt-graph \
    ros-jazzy-rqt-plot \
    ros-jazzy-rqt-reconfigure \
    ros-jazzy-rqt-robot-steering \
    ros-jazzy-rqt-tf-tree \
    ros-jazzy-rviz2 \
    ros-jazzy-teleop-twist-joy \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-warehouse-ros-sqlite \
    ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

# *********************************************************
# Environment Config
# *********************************************************
# Copied into the home folder of the developer user by entrypoint.sh
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /etc/skel/.bashrc && \
    echo '[ -f ~/multipanda_ws/install/setup.bash ] && source ~/multipanda_ws/install/setup.bash' >> /etc/skel/.bashrc

COPY --chmod=755 entrypoint.sh /usr/local/bin/entrypoint.sh

WORKDIR /home/developer/multipanda_ws
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
