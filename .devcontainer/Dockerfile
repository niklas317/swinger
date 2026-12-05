FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /ros2_ws

# System and development dependencies
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential \
    git \
    libgl1-mesa-dri \
    libglfw3 \
    liburdfdom-tools \
    python3-colcon-common-extensions \
    python3-pip \
    python3-rosdep \
    ros-jazzy-rviz2 \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-xacro \
    ros-jazzy-moveit \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-tf2-tools \
    && rm -rf /var/lib/apt/lists/*

COPY src/ src/
COPY requirements.txt /tmp/requirements.txt
RUN apt-get update \
    && if [[ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]]; then rosdep init; fi \
    && rosdep update --rosdistro "${ROS_DISTRO}" \
    && rosdep install --from-paths src --ignore-src --rosdistro "${ROS_DISTRO}" -y \
    && python3 -m pip install --no-cache-dir --break-system-packages -r /tmp/requirements.txt \
    && rm -rf /var/lib/apt/lists/*

RUN printf '\nsource /opt/ros/%s/setup.bash\n' "${ROS_DISTRO}" >> /root/.bashrc \
    && printf '%s\n' \
        "alias src='source install/setup.bash'" \
        "alias remove='rm -rf build install log'" >> /root/.bashrc

USER root
CMD ["bash"]
