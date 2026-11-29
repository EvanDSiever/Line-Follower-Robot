FROM osrf/ros:humble-desktop

ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000

# Install Gazebo Classic 11, ROS 2 vision/control tools, and OpenGL/X11 test utilities
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-xacro \
    ros-humble-joint-state-publisher \
    ros-humble-robot-state-publisher \
    ros-humble-rqt-image-view \
    ros-humble-rqt-graph \
    ros-humble-cv-bridge \
    python3-opencv \
    python3-numpy \
    python3-matplotlib \
    python3-pil \
    python3-colcon-common-extensions \
    mesa-utils \
    libgl1-mesa-dri \
    libgl1-mesa-glx \
    x11-apps \
    && rm -rf /var/lib/apt/lists/*

# Create non-root user matching host UID/GID for clean WSLg socket & bind-mount permissions
RUN groupadd --gid "${USER_GID}" "${USERNAME}" \
    && useradd --uid "${USER_UID}" --gid "${USER_GID}" -m -s /bin/bash "${USERNAME}"

WORKDIR /ros2_ws

COPY ros2_ws/src /ros2_ws/src
RUN mkdir -p /ros2_ws/output && chown -R "${USERNAME}:${USERNAME}" /ros2_ws

# Pre-build workspace inside image so container starts turnkey
RUN bash -c "source /opt/ros/humble/setup.bash && colcon build --symlink-install" \
    && chown -R "${USERNAME}:${USERNAME}" /ros2_ws

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

USER ${USERNAME}

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
