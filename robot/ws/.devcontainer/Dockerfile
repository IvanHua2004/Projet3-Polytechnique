FROM ros:humble-ros-core-jammy
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=$USER_UID

# Delete user if it exists in container (e.g Ubuntu Noble: ubuntu)
RUN if id -u $USER_UID ; then userdel `id -un $USER_UID` ; fi

# Create the user
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME \
    #
    # [Optional] Add sudo support. Omit if you don't need to install software after connecting.
    && apt-get update \
    && apt-get install -y sudo \
    && echo $USERNAME ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

RUN apt-get update && apt-get upgrade -y

# --- Core dev tools ---
RUN apt-get install -y \
    python3-pip \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-vcstool \
    build-essential \
    git \
    lsb-release \
    gnupg \
    curl \
    mesa-utils

# --- Bootstrap rosdep (must run as root, before switching USER) ---
RUN rosdep init && rosdep update --rosdistro $ROS_DISTRO

# --- ROS base (rclcpp, rclpy, launch, common msgs, CLI tools) ---
RUN apt-get install -y ros-${ROS_DISTRO}-ros-base

# --- RViz2 ---
RUN apt-get install -y ros-${ROS_DISTRO}-rviz2

# --- Gazebo Classic + Go2 (CHAMP controller) dependencies ---
# On Ubuntu 22.04 (Jammy), Gazebo Classic ships from Ubuntu's own repos as "gazebo" (not "gazebo11")
RUN apt-get install -y \
    gazebo \
    ros-${ROS_DISTRO}-gazebo-ros-pkgs \
    ros-${ROS_DISTRO}-gazebo-ros2-control \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-robot-localization \
    ros-${ROS_DISTRO}-ros2-controllers \
    ros-${ROS_DISTRO}-ros2-control \
    ros-${ROS_DISTRO}-velodyne \
    ros-${ROS_DISTRO}-velodyne-gazebo-plugins \
    ros-${ROS_DISTRO}-velodyne-description

RUN rm -rf /var/lib/apt/lists/*

# --- Nav2 + SLAM (navigation stack + mapping) ---
RUN apt-get update && apt-get install -y \
    ros-${ROS_DISTRO}-navigation2 \
    ros-${ROS_DISTRO}-nav2-bringup \
    ros-${ROS_DISTRO}-slam-toolbox \
    && rm -rf /var/lib/apt/lists/*

ENV SHELL=/bin/bash

# ********************************************************
# * Anything else you want to do like clean up goes here *
# ********************************************************

# [Optional] Set the default user. Omit if you want to keep the default as root.
USER $USERNAME

RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> /home/$USERNAME/.bashrc

CMD ["/bin/bash"]