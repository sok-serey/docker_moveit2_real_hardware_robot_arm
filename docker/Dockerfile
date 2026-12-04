# ROS 2 Jazzy + MoveIt 2 + Gazebo Harmonic + RViz, with a browser desktop (noVNC)
# so it runs the same on Windows, macOS and Linux.
FROM osrf/ros:jazzy-desktop-full

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=jazzy \
    WS=/home/ubuntu/ws

RUN apt-get update && apt-get install -y --no-install-recommends \
      # MoveIt 2 (includes Setup Assistant, move_group, RViz plugin) + Python API
      ros-jazzy-moveit \
      ros-jazzy-moveit-py \
      # ros2_control + Gazebo bridge
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-gz-ros2-control \
      ros-jazzy-ros-gz \
      # URDF tools
      ros-jazzy-xacro \
      ros-jazzy-joint-state-publisher-gui \
      ros-jazzy-robot-state-publisher \
      # Build tools
      python3-colcon-common-extensions python3-rosdep python3-pip \
      git nano vim less sudo \
      # Browser desktop: VNC server + noVNC + light desktop
      tigervnc-standalone-server novnc websockify \
      xfce4 xfce4-terminal dbus-x11 x11-xserver-utils mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# noVNC: open http://localhost:6080 directly
RUN ln -sf /usr/share/novnc/vnc.html /usr/share/novnc/index.html

# Use the default non-root user (uid 1000) of the Ubuntu 24.04 image,
# so files created in the mounted src/ folder are owned by you on Linux.
RUN echo "ubuntu ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu

COPY docker/entrypoint.sh /entrypoint.sh
COPY docker/start-desktop.sh /usr/local/bin/start-desktop.sh
RUN chmod +x /entrypoint.sh /usr/local/bin/start-desktop.sh

USER ubuntu
WORKDIR ${WS}

RUN mkdir -p ${WS}/src \
    && echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc \
    && echo '[ -f ~/ws/install/setup.bash ] && source ~/ws/install/setup.bash' >> ~/.bashrc \
    && echo 'cd ~/ws' >> ~/.bashrc

# Pre-build whatever is in src/ at image build time (optional; src/ is also mounted at runtime)
COPY --chown=ubuntu:ubuntu src ${WS}/src
RUN . /opt/ros/jazzy/setup.sh \
    && colcon build --symlink-install || true

EXPOSE 6080
ENTRYPOINT ["/entrypoint.sh"]
CMD ["start-desktop.sh"]
