# OpenAisle development image: ROS 2 Jazzy, Gazebo Harmonic, Nav2, MoveIt 2 and the Python stack.
FROM ros:jazzy-ros-base-noble

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-moveit \
      ros-jazzy-cv-bridge ros-jazzy-tf2-geometry-msgs python3-opencv python3-venv python3-pip \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /openaisle
COPY . .
RUN python3 -m venv --system-site-packages .venv \
    && .venv/bin/pip install --no-cache-dir -e ".[web,test]" \
    && bash -c "source /opt/ros/jazzy/setup.bash && colcon build --base-paths src --symlink-install"

ENV PYTHONPATH=/openaisle/.venv/lib/python3.12/site-packages
CMD ["bash", "-c", "source /opt/ros/jazzy/setup.bash && source install/local_setup.bash && bash"]
