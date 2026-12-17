FROM ros:jazzy-ros-base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get -o Acquire::Retries=3 update && \
    DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Retries=3 install -y --no-install-recommends \
      build-essential python3-colcon-common-extensions ros-jazzy-rosidl-default-generators \
      ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-navigation2 \
      ros-jazzy-nav2-common libegl-mesa0 libgl1-mesa-dri tini && \
    rm -rf /var/lib/apt/lists/*
WORKDIR /opt/aisleops
COPY src/ src/
RUN source /opt/ros/jazzy/setup.bash && \
    CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src --packages-up-to aisleops_mission \
      --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release && \
    rm -rf build log
COPY . .
RUN useradd --create-home --shell /bin/bash robot && chmod 755 docker/entrypoint.sh
USER robot
ENV HOME=/home/robot ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
STOPSIGNAL SIGINT
ENTRYPOINT ["/usr/bin/tini", "--", "/opt/aisleops/docker/entrypoint.sh"]
CMD ["/usr/bin/python3", "docker/warehouse.py"]
