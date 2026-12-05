FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

# Force Qt apps (rviz2, rqt) to use X11/XWayland instead of the wayland
# platform plugin, since the container has no direct Wayland socket.
ENV QT_QPA_PLATFORM=xcb

# --- Locale (UTF-8, required by ROS 2) ---
RUN apt-get update && apt-get install -y --no-install-recommends \
        locales \
    && locale-gen en_US en_US.UTF-8 \
    && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
    && rm -rf /var/lib/apt/lists/*

ENV LANG=en_US.UTF-8

# --- Basic packages ---
RUN apt-get update && apt-get install -y --no-install-recommends \
        software-properties-common \
        ca-certificates \
        curl \
        gnupg \
        git \
        tmux \
        vim \
        fzf \
        direnv \
        build-essential \
        python3-pip \
        zsh \
    && rm -rf /var/lib/apt/lists/*

# --- Neovim ---
# Official release tarball: Ubuntu 22.04's apt neovim is too old (0.6) for
# most modern plugin configs.
ARG NVIM_VERSION=v0.12.5
RUN curl -fsSL https://github.com/neovim/neovim/releases/download/${NVIM_VERSION}/nvim-linux-x86_64.tar.gz \
        | tar -xz -C /opt \
    && ln -s /opt/nvim-linux-x86_64/bin/nvim /usr/local/bin/nvim

# --- VS Code ---
# Installed inside the container (not the host) so its integrated terminal,
# IntelliSense, and extensions see the ROS environment and workspace overlay.
# Export it to the host launcher with: distrobox-export --app code
RUN curl -fsSL https://packages.microsoft.com/keys/microsoft.asc | gpg --dearmor -o /usr/share/keyrings/vscode.gpg \
    && echo "deb [arch=amd64 signed-by=/usr/share/keyrings/vscode.gpg] https://packages.microsoft.com/repos/code stable main" > /etc/apt/sources.list.d/vscode.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends code \
    && rm -rf /var/lib/apt/lists/*

# --- Ubuntu Universe + ROS 2 apt repository ---
# Uses the ros-apt-source .deb (the method currently documented at
# https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html),
RUN add-apt-repository universe \
    && export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}') \
    && curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb" \
    && dpkg -i /tmp/ros2-apt-source.deb \
    && rm -f /tmp/ros2-apt-source.deb \
    && rm -rf /var/lib/apt/lists/*

# --- ROS 2 Humble Desktop + dev tools ---
RUN apt-get update && apt-get upgrade -y \
    && apt-get install -y --no-install-recommends \
        ros-humble-desktop \
        ros-dev-tools \
        ros-humble-navigation2 \
        ros-humble-nav2-bringup \
        mesa-utils \
        vulkan-tools \
    && rm -rf /var/lib/apt/lists/*

# --- TurtleBot3 (robot packages + Gazebo simulation) ---
# Separate layer so changing this doesn't redo the big ROS Desktop install.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-turtlebot3 \
        ros-humble-turtlebot3-simulations \
        gazebo \
        ros-humble-gazebo-ros-pkgs \
    && rm -rf /var/lib/apt/lists/*

# Model used by the TurtleBot3 launch files (burger, waffle, or waffle_pi).
ENV TURTLEBOT3_MODEL=burger
ENV ROS_DOMAIN_ID=32

# --- rosdep ---
RUN rosdep init && rosdep update

# Source the ROS 2 environment in every interactive shell started inside the container and colcon autocomplete
RUN echo "source /opt/ros/humble/setup.zsh" >> /etc/zsh/zshrc \
    && echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.zsh" >> /etc/zsh/zshrc

# Workspace specific
RUN printf '%s\n' \
        'if [ -f ~/repos/ros_ws/install/setup.zsh ]; then' \
        '    source ~/repos/ros_ws/install/setup.zsh' \
        'fi' >> /etc/zsh/zshrc