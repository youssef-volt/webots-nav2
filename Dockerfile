# The same image and the same packages the CI job uses, so "it builds in Docker" and "it builds in
# CI" are one claim rather than two.
#
#   docker build -t wnav .
#   docker run --rm wnav                      # the drive check
#   docker run --rm wnav bash check/nav_check.sh   # the navigation run
#
# Webots is a Qt application and needs a display; there is no GPU here and none is needed. xvfb
# gives it a virtual one and Mesa renders in software.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    WEBOTS_HOME=/usr/local/webots \
    LIBGL_ALWAYS_SOFTWARE=1

RUN apt-get update -qq && \
    apt-get install -y --no-install-recommends ca-certificates curl gnupg && \
    curl -fsSL https://cyberbotics.com/Cyberbotics.asc | gpg --dearmor -o /usr/share/keyrings/cyberbotics.gpg && \
    echo "deb [signed-by=/usr/share/keyrings/cyberbotics.gpg] http://cyberbotics.com/debian/ binary-amd64/" \
      > /etc/apt/sources.list.d/cyberbotics.list && \
    apt-get update -qq && \
    apt-get install -y --no-install-recommends \
      webots ros-jazzy-webots-ros2 ros-jazzy-webots-ros2-driver python3-pil python3-numpy \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
      libxcb-cursor0 libxkbcommon-x11-0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 \
      libxcb-randr0 libxcb-render-util0 libxcb-shape0 libxcb-xinerama0 libxcb-xfixes0 xvfb && \
    rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY . /ws/src
RUN . /opt/ros/jazzy/setup.bash && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    colcon test --event-handlers console_direct+ && colcon test-result --verbose

# The default command is the check that can fail, not a launch that sits there.
CMD ["bash", "-lc", ". /opt/ros/jazzy/setup.bash && . install/setup.bash && \
     ros2 launch wnav_bringup sim.launch.py > /tmp/sim.log 2>&1 & \
     sleep 1 && xvfb-run -a -s '-screen 0 1280x800x24' python3 src/check/drive_check.py --timeout 420"]
