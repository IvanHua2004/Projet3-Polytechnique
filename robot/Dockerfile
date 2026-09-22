FROM ros:jazzy-ros-base-noble

ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000
ENV DEBIAN_FRONTEND=noninteractive

# The ros:jazzy images ship an "ubuntu" user at uid 1000. Free the id so ours
# can take it, otherwise files written into the bind mount are owned by the
# wrong user on the host.
RUN if id -u ${USER_UID} >/dev/null 2>&1; then userdel -r "$(id -un ${USER_UID})"; fi \
 && groupadd --gid ${USER_GID} ${USERNAME} \
 && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
 && apt-get update && apt-get install -y --no-install-recommends sudo \
 && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
 && chmod 0440 /etc/sudoers.d/${USERNAME} \
 && rm -rf /var/lib/apt/lists/*

# Build tooling. rosdep is already initialised in the ros: base images, so
# do not call rosdep init here.
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      git \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-vcstool \
 && rm -rf /var/lib/apt/lists/*

# Linters. These already arrive as a transitive dependency of something else,
# but every package of ours now does find_package(ament_cmake_flake8 REQUIRED)
# and friends, so name them: a hard build dependency that exists only by
# accident breaks at the worst possible moment, and the error points at CMake
# rather than at this file.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ament-cmake-flake8 \
      ros-jazzy-ament-cmake-lint-cmake \
      ros-jazzy-ament-cmake-pep257 \
      ros-jazzy-ament-cmake-xmllint \
 && rm -rf /var/lib/apt/lists/*

# The Socket.IO client go2_controller uses to reach the website backend. There
# is no C++ client for this protocol in the archive, and the one library that
# exists speaks Engine.IO 3, which the backend's python-socketio 5.x server no
# longer accepts; hence a Python node for that one job. See the note in
# robot/README.md under "Web dashboard bridge".
#
# All three already arrive as a transitive dependency of something else in the
# image today, which is exactly why they are named here: see the comment on the
# linters above for what that accident costs when it stops being true.
# python3-websocket is what lets the client upgrade from HTTP long polling to a
# real WebSocket.
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-engineio \
      python3-socketio \
      python3-websocket \
 && rm -rf /var/lib/apt/lists/*

# Gazebo Harmonic, ros_gz, ros2_control and robot description dependencies.
# gz-ros2-control is the Jazzy replacement for gazebo-ros2-control, which does
# not exist on this distro. realsense2-description is required because
# realsense_d455.xacro includes it unconditionally, so every xacro expansion
# fails without it, not just the D455 path.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
      ros-jazzy-gz-ros2-control \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-xacro \
      ros-jazzy-robot-localization \
      ros-jazzy-realsense2-description \
      ros-jazzy-rviz2 \
      ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-joint-state-publisher-gui \
 && rm -rf /var/lib/apt/lists/*

# Mapping and navigation. pointcloud-to-laserscan flattens the 3D Velodyne
# cloud into the LaserScan that slam_toolbox and the Nav2 costmaps need.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-slam-toolbox \
      ros-jazzy-pointcloud-to-laserscan \
      ros-jazzy-tf2-tools \
 && rm -rf /var/lib/apt/lists/*

# Software rendering, so ogre2 works on machines without a usable GPU driver.
RUN apt-get update && apt-get install -y --no-install-recommends \
      libgl1-mesa-dri \
      mesa-utils \
 && rm -rf /var/lib/apt/lists/*

COPY ros_setup.sh /etc/ros_setup.sh
COPY entrypoint.sh /usr/local/bin/entrypoint.sh

# Three hooks, because no single one covers every way of getting a shell here.
# In particular `docker compose exec` skips the entrypoint, so the entrypoint
# on its own would leave `ros2` missing in the documented daily workflow.
RUN chmod 0755 /usr/local/bin/entrypoint.sh \
 && chmod 0644 /etc/ros_setup.sh \
 && printf '. /etc/ros_setup.sh\n' > /etc/profile.d/10-ros.sh \
 && printf '\n# Set up ROS and the workspace overlay.\n. /etc/ros_setup.sh\n' \
      >> /home/${USERNAME}/.bashrc

# The GPU override adds the container user to the host's render group by
# numeric gid, since that is the only thing the kernel checks. The name is a
# separate matter: with no group of that gid in /etc/group, every shell greets
# you with "groups: cannot find name for group ID 992". Harmless, but it reads
# like an error. Naming the gid silences it.
# Declared here, near the end, so changing it does not invalidate the apt
# layers above.
ARG RENDER_GID=992
RUN if ! getent group ${RENDER_GID} >/dev/null 2>&1; then \
      groupadd -g ${RENDER_GID} render; \
    fi

# Qt wants a runtime dir it owns at mode 700. Without it every GUI app prints
# "XDG_RUNTIME_DIR not set" and falls back to a path it may not be able to use.
RUN mkdir -p /tmp/runtime-${USERNAME} \
 && chown ${USERNAME}:${USERNAME} /tmp/runtime-${USERNAME} \
 && chmod 700 /tmp/runtime-${USERNAME}
ENV XDG_RUNTIME_DIR=/tmp/runtime-dev

ENV SHELL=/bin/bash
USER ${USERNAME}
WORKDIR /home/ws

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
