FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz \
        ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
        ros-jazzy-slam-toolbox \
        ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher \
        ros-jazzy-cv-bridge python3-opencv \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
# Only the capstone packages: smaller image, clearer dependencies
COPY src/my_bot_description src/my_bot_description
COPY src/my_bot_gazebo      src/my_bot_gazebo
COPY src/my_bot_navigation  src/my_bot_navigation
COPY src/my_bot_mission     src/my_bot_mission

# rosdep proves package.xml is complete: a missing <depend> fails HERE, not at runtime
RUN apt-get update && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths src --ignore-src -y --rosdistro jazzy \
    && rm -rf /var/lib/apt/lists/*

RUN . /opt/ros/jazzy/setup.sh && colcon build

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]