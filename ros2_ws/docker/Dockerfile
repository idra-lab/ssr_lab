# ROS 2 Jazzy image for the turtlesim and LIMO labs.
FROM ros:jazzy-ros-base

# turtlesim, NumPy, matplotlib with a GUI backend (Tk) for the plot windows,
# CycloneDDS (used by the LIMOs), iproute2 (`ip`, used by utils/host/setup.sh),
# rviz2 with Mesa OpenGL (software rendering, works without GPU drivers in the container).
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-turtlesim python3-numpy python3-matplotlib python3-tk \
        ros-jazzy-rmw-cyclonedds-cpp iproute2 \
        ros-jazzy-rviz2 libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# Source ROS and the workspace (built by run.sh) in every shell.
RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc \
    && echo "[ -f /tmp/ros2_ws/install/setup.bash ] && source /tmp/ros2_ws/install/setup.bash" >> /etc/bash.bashrc

# Workspace folder writable by any user (run.sh uses the host uid).
RUN mkdir -p /tmp/ros2_ws && chmod 777 /tmp/ros2_ws
