FROM osrf/ros:humble-desktop

# Everything the assessment needs: TurtleBot3, Nav2, Gazebo, SLAM, plus dev/test tooling.
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-turtlebot3 \
    ros-humble-turtlebot3-msgs \
    ros-humble-turtlebot3-simulations \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-nav2-simple-commander \
    ros-humble-slam-toolbox \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-launch-testing \
    ros-humble-launch-testing-ament-cmake \
    ros-humble-foxglove-bridge \
    xvfb \
    python3-colcon-common-extensions \
    python3-pip \
    python3-pytest \
    git \
    wget \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir "pytest<8" pytest-cov

# Non-root user matching the typical host UID, so files created in the
# mounted workspace aren't owned by root.
ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=$USER_UID

RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m -s /bin/bash $USERNAME \
    && usermod -aG sudo $USERNAME \
    && echo "$USERNAME ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

RUN echo "source /opt/ros/humble/setup.bash" >> /home/$USERNAME/.bashrc \
    && echo "if [ -f /workspaces/sprobat/install/setup.bash ]; then source /workspaces/sprobat/install/setup.bash; fi" >> /home/$USERNAME/.bashrc \
    && echo "export TURTLEBOT3_MODEL=burger" >> /home/$USERNAME/.bashrc \
    && echo "export GAZEBO_MODEL_PATH=\$GAZEBO_MODEL_PATH:/opt/ros/humble/share/turtlebot3_gazebo/models" >> /home/$USERNAME/.bashrc

USER $USERNAME
WORKDIR /workspaces/sprobat
