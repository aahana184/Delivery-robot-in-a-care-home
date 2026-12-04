# Pinned ros:jazzy-ros-base-noble manifest; native arm64 on Apple Silicon.
FROM ros@sha256:00b8d47a6e6384a2834e3d01fa87ae767876543baa574f2d64a75c04ea33c698

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git sudo \
    python3-colcon-common-extensions python3-rosdep python3-venv \
    python3-numpy python3-matplotlib python3-shapely \
    && rm -rf /var/lib/apt/lists/*

COPY ros2_ws/src/carehome_interfaces/package.xml /tmp/rosdeps/carehome_interfaces/package.xml
COPY ros2_ws/src/carehome_task_manager/package.xml /tmp/rosdeps/carehome_task_manager/package.xml
COPY ros2_ws/src/carehome_simulation/package.xml /tmp/rosdeps/carehome_simulation/package.xml
COPY ros2_ws/src/carehome_navigation/package.xml /tmp/rosdeps/carehome_navigation/package.xml
RUN if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then rosdep init; fi \
    && rosdep update --rosdistro jazzy \
    && apt-get update \
    && rosdep install --from-paths /tmp/rosdeps --ignore-src --rosdistro jazzy -y \
    && rm -rf /var/lib/apt/lists/* /tmp/rosdeps

# Software-rendered browser desktop; no host X server or GPU passthrough required.
RUN apt-get update && apt-get install -y --no-install-recommends \
    xvfb fluxbox x11vnc novnc python3-websockify python3-pil \
    libgl1-mesa-dri libegl1 libglx-mesa0 mesa-utils x11-utils curl \
    && rm -rf /var/lib/apt/lists/*

RUN useradd --create-home --uid 1001 --shell /bin/bash ros \
    && echo 'ros ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/ros \
    && chmod 0440 /etc/sudoers.d/ros \
    && printf '\nsource /opt/ros/jazzy/setup.bash\nif [ -f /workspaces/Robot-carehome/ros2_ws/install/setup.bash ]; then source /workspaces/Robot-carehome/ros2_ws/install/setup.bash; fi\n' >> /home/ros/.bashrc

USER ros
WORKDIR /workspaces/Robot-carehome
