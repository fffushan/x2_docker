# X2 AimDK development image: Ubuntu 22.04 + ROS 2 Humble.
#
# The AgiBot SDK's prebuilt MuJoCo simulator (extra/x2_rl_deploy/x2_rl_deploy_mujoco)
# is an x86-64 binary whose ROS 2 plugin was compiled against Humble
# (the library contains the literal string /opt/ros/humble), so the host's
# Ubuntu 24.04 cannot run it directly: ROS 2 has no cross-distro ABI guarantee.
# This image provides the matching Humble userland.
#
# Build via ./x2-dev.sh build  (passes USER_UID/USER_GID from the host so that
# files created in the /work mount stay owned by you).

FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000

# Package mirrors. The upstream defaults measured 0.02 MiB/s (packages.ros.org)
# and 0.43 MiB/s (archive.ubuntu.com) from this host, versus ~2 MiB/s for TUNA,
# so the image defaults to the mirror and needs no proxy at all.
#
# The Ubuntu mirror must be plain *http*: the ubuntu:22.04 base image ships no
# CA bundle, so an https mirror fails with "Certificate verification failed ...
# No system certificates available" before ca-certificates can be installed.
# Apt still verifies everything by GPG signature, and the ROS mirror below is
# https once ca-certificates exists.
# Override, e.g.:  --build-arg ROS_APT_MIRROR=http://packages.ros.org/ros2/ubuntu
ARG UBUNTU_MIRROR=http://mirrors.tuna.tsinghua.edu.cn/ubuntu
ARG ROS_APT_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu

ENV LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    TZ=Asia/Shanghai \
    ROS_DISTRO=humble \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all

# --- point the base image at the fast mirror before touching apt ---
# http for this layer (no CA bundle yet), see the ARG comments above.
RUN set -eux; \
    sed -i -e "s|http://archive.ubuntu.com/ubuntu|${UBUNTU_MIRROR}|g" \
           -e "s|http://security.ubuntu.com/ubuntu|${UBUNTU_MIRROR}|g" \
           /etc/apt/sources.list; \
    grep -vE '^#|^$' /etc/apt/sources.list | head -5

# --- base tooling, SDK prerequisites, and GL/X11 runtime libs for the viewer ---
# libpcl-common1.12: the prebuilt sim links against PCL (its lidar sensor module);
# without it aima-sim-app fails with "libpcl_common.so.1.12: cannot open shared
# object file". Verified by ldd over the binary and every bundled plugin: it is
# the only external library the vendor binaries need that Ubuntu does not ship.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates \
      curl gnupg lsb-release sudo git vim less jq unzip \
      build-essential cmake pkg-config \
      python3 python3-pip python3-venv python3-dev \
      libgflags-dev libyaml-cpp-dev libeigen3-dev \
      libncurses-dev libcurl4-openssl-dev \
      libpcl-common1.12 \
      libgl1 libegl1 libglfw3 libglew2.2 libosmesa6 \
      libx11-6 libxext6 libxrender1 libxi6 libsm6 libice6 libxrandr2 libxinerama1 libxcursor1 \
      locales tzdata x11-utils \
    && rm -rf /var/lib/apt/lists/*

# --- ROS 2 apt source: signing key, then our own mirror-aware sources entry ---
# Key: the official ros2-apt-source deb (which also carries the keyring), or
# rosdistro's ros.key as a fallback. The sources file it writes is replaced by
# ours so the repository points at ROS_APT_MIRROR (jammy = Humble).
RUN set -eux; \
    cd /tmp; \
    ver="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
            | grep -F '"tag_name"' | head -1 | cut -d'"' -f4 || true)"; \
    if [ -n "${ver:-}" ]; then \
      curl -fsSL -o ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.jammy_all.deb" \
        && dpkg -i ros2-apt-source.deb || true; \
    fi; \
    if [ ! -s /usr/share/keyrings/ros-archive-keyring.gpg ]; then \
      echo "using rosdistro ros.key"; \
      curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg; \
    fi; \
    rm -f /etc/apt/sources.list.d/ros2.list /etc/apt/sources.list.d/ros2.sources; \
    printf 'deb [arch=%s signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] %s jammy main\n' \
      "$(dpkg --print-architecture)" "${ROS_APT_MIRROR}" > /etc/apt/sources.list.d/ros2.list; \
    cat /etc/apt/sources.list.d/ros2.list

# --- ROS 2 Humble + the packages the X2 SDK sim/controller need ---
# joy / grid-map / cyclonedds: required by the vendor sim (start_sim.sh sets
# RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; the docs list the other three).
# Note: no --no-install-recommends here. The ROS meta-packages put ros2cli and
# rclpy behind Recommends, so excluding them yields an install with no `ros2`
# command at all; they are also listed explicitly to be safe.
RUN apt-get update && apt-get install -y \
      ros-humble-ros-base \
      ros-dev-tools \
      ros-humble-ros2cli \
      ros-humble-rclpy \
      ros-humble-sensor-msgs \
      ros-humble-joy \
      ros-humble-grid-map-msgs \
      ros-humble-grid-map-ros \
      ros-humble-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*

# --- onnxruntime 1.23.2 (the version the AimDK docs specify) ---
# The upstream tarball ships headers and libraries but no CMake package config,
# while x2_rl_deploy_controller does `find_package(onnxruntime REQUIRED)` and
# links `onnxruntime::onnxruntime`, so we provide the config file ourselves.
RUN set -eux; \
    if curl -fsSL -o /tmp/onnxruntime.tgz \
         https://github.com/microsoft/onnxruntime/releases/download/v1.23.2/onnxruntime-linux-x64-1.23.2.tgz; then \
      tar -xzf /tmp/onnxruntime.tgz -C /opt; \
      mkdir -p /usr/local/include/onnxruntime; \
      cp -r /opt/onnxruntime-linux-x64-1.23.2/include/* /usr/local/include/onnxruntime/; \
      cp -r /opt/onnxruntime-linux-x64-1.23.2/lib/* /usr/local/lib/; \
      mkdir -p /usr/local/lib/cmake/onnxruntime; \
      printf '%s\n' \
        'get_filename_component(ONNXRUNTIME_ROOT "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)' \
        'set(ONNXRUNTIME_INCLUDE_DIRS "${ONNXRUNTIME_ROOT}/include/onnxruntime")' \
        'set(ONNXRUNTIME_LIBRARIES "${ONNXRUNTIME_ROOT}/lib/libonnxruntime.so")' \
        'if(NOT TARGET onnxruntime::onnxruntime)' \
        '  add_library(onnxruntime::onnxruntime SHARED IMPORTED)' \
        '  set_target_properties(onnxruntime::onnxruntime PROPERTIES' \
        '    IMPORTED_LOCATION "${ONNXRUNTIME_LIBRARIES}"' \
        '    INTERFACE_INCLUDE_DIRECTORIES "${ONNXRUNTIME_INCLUDE_DIRS}")' \
        'endif()' \
        'set(onnxruntime_FOUND TRUE)' \
        > /usr/local/lib/cmake/onnxruntime/onnxruntimeConfig.cmake; \
      ldconfig; \
      rm -f /tmp/onnxruntime.tgz; \
    else \
      echo "WARNING: could not download onnxruntime 1.23.2; x2_rl_deploy_controller will not build until it is installed"; \
    fi

# --- headless operation --------------------------------------------------------
# The sim is GUI-driven: closing the MuJoCo window ends the process, and there is no
# headless flag in its config or CLI. Xvfb + Mesa's software rasterizer make it
# scriptable instead (verified: 16 topics at ~999 Hz with DISPLAY=:99 and
# LIBGL_ALWAYS_SOFTWARE=1, no window on screen).
RUN apt-get update && apt-get install -y --no-install-recommends \
      xvfb libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# --- non-root user matching the host UID/GID (so /work files stay yours) ---
RUN set -eux; \
    if getent group "${USER_GID}" >/dev/null; then \
      gname="$(getent group "${USER_GID}" | cut -d: -f1)"; \
    else \
      groupadd --gid "${USER_GID}" "${USERNAME}"; gname="${USERNAME}"; \
    fi; \
    if getent passwd "${USER_UID}" >/dev/null; then \
      uname_existing="$(getent passwd "${USER_UID}" | cut -d: -f1)"; \
      usermod -l "${USERNAME}" -d "/home/${USERNAME}" -m "${uname_existing}" || true; \
      usermod -g "${USER_GID}" "${USERNAME}"; \
    else \
      useradd --uid "${USER_UID}" --gid "${gname}" -m -s /bin/bash "${USERNAME}"; \
    fi; \
    echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}"; \
    chmod 0440 "/etc/sudoers.d/${USERNAME}"; \
    mkdir -p /work

USER ${USERNAME}
WORKDIR /work
# Make ROS available to every login shell. ~/.bashrc alone is not enough:
# it returns early for non-interactive shells, so `docker exec ... bash -lc`
# (which is what x2-dev.sh run uses) would otherwise have no `ros2` on PATH.
RUN printf '%s\n' 'source /opt/ros/humble/setup.bash' \
      | sudo tee /etc/profile.d/ros2-humble.sh >/dev/null; \
    sudo chmod 0644 /etc/profile.d/ros2-humble.sh; \
    printf '%s\n' \
      'source /opt/ros/humble/setup.bash' \
      'export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}' \
      >> "/home/${USERNAME}/.bashrc"

CMD ["sleep", "infinity"]
