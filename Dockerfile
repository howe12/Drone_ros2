# syntax=docker/dockerfile:1
#
# Drone_ros2 仿真平台 —— 一键部署镜像
# ===================================
# 目标：把"装 ROS2 + Gazebo + 编译 PX4/工作区"这些一次性重活固化进镜像，
#       使用方只需要 `docker load` 或 `docker pull` + 一条 `docker run`。
#
# 构建（在能联网的机器上，约 40–60 分钟，产出 ~5 GB / 压缩后 ~2 GB）:
#   bash scripts/docker_build.sh
#   或: docker build -t drone_ros2_platform:latest -f Dockerfile .
#
# 使用方（WSL 里）:
#   docker load -i drone_ros2_platform.tar
#   docker run -d --name drone --network host drone_ros2_platform:latest
#   # 浏览器打开 http://127.0.0.1:8091/
#
# 说明：容器内用静默模式（Xvfb）跑 Gazebo，不需要把 X11 挂进容器。

FROM ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8

# ---------------------------------------------------------------- 系统依赖
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake ninja-build git curl gnupg lsb-release \
        python3-pip python3-dev \
        libeigen3-dev libxml2-dev libyaml-cpp-dev libspdlog-dev libfmt-dev \
        xvfb ffmpeg \
        ros-humble-ros-gz-sim ros-humble-ros-gz-bridge ros-humble-ros-gz-image \
        ros-humble-slam-toolbox ros-humble-nav2-bringup ros-humble-tf2-tools \
        ros-humble-actuator-msgs ros-humble-gps-msgs ros-humble-vision-msgs \
        ros-humble-pcl-ros ros-humble-tf2-geometry-msgs \
        libceres-dev libeigen3-dev x11-utils python3-xlib \
        xdotool wmctrl imagemagick \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------- Gazebo Harmonic
RUN curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update && apt-get install -y --no-install-recommends gz-harmonic \
 && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------- 平台 Python 依赖
RUN /usr/bin/python3 -m pip install --no-cache-dir \
        aiohttp websockets pillow numpy pyyaml py_trees empy==3.3.4 jinja2 jsonschema kconfiglib

# ---------------------------------------------------------------- 代码
WORKDIR /opt/drone_ros2
COPY . .

# 只装平台运行需要的档位（不装 Point-LIO / VINS / Ego-Planner，省约 700 MB 源码 + 构建时间）
ENV PROFILE=platform
RUN bash scripts/setup_workspace.sh --profile platform

# ---------------------------------------------------------------- 运行时
ENV DISPLAY=:99
EXPOSE 8091

# 容器内自带 Xvfb：进入容器后的脚本负责拉起
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD []
