#!/bin/bash
# Start a ROS 2 Jazzy shell with this workspace built inside the container.
#   ./run.sh                 interactive shell
#   ./run.sh ros2 launch ... run one command
# The sources (ros2_ws/src) are mounted: edits on the host are seen at the next build.
# Build files stay inside the container, so the host (Humble) build is not touched.
# corso_ssr/utils is mounted at /tmp/utils: `source /tmp/utils/host/setup.sh` to reach a LIMO.
set -e
SRC="$(cd "$(dirname "$0")/../src" && pwd)"
# Network setup scripts for the LIMOs (corso_ssr/utils), mounted at /tmp/utils.
UTILS="$(cd "$(dirname "$0")/../../utils" && pwd)"
# Allow the container to open windows on this display (turtlesim, matplotlib, rviz2).
# rviz2 uses software OpenGL: the host NVIDIA driver is not available inside the container.
xhost +local: >/dev/null 2>&1 || true
COMMAND="${*:-bash}"
# Interactive terminal only when there is one.
TTY=""
[ -t 0 ] && TTY="-it"
exec docker run $TTY --rm \
    --net=host --ipc=host \
    --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1 \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    -e ROS_AUTOMATIC_DISCOVERY_RANGE -e ROS_STATIC_PEERS \
    -v "$SRC":/tmp/ros2_ws/src \
    -v "$UTILS":/tmp/utils \
    -w /tmp/ros2_ws \
    ssr-jazzy \
    bash -c "source /opt/ros/jazzy/setup.bash \
             && colcon build --symlink-install > /tmp/build.log 2>&1 || { cat /tmp/build.log; exit 1; }; \
             source install/setup.bash && $COMMAND"
