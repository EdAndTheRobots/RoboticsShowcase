# ROS 2 Jazzy with Unity's TCP endpoint, arm teleop, the camera pipeline, Foxglove and reaching.
#   docker compose -f ros2/compose.yaml up --build
FROM ros:jazzy-ros-base

# Unity's endpoint is plain rclpy, so it builds from source on any ROS 2 distro.
# Pinned to the ROS 2 release that matches ROS-TCP-Connector v0.7.0 in Unity.
ARG ENDPOINT_COMMIT=54c1a64b6d5ef6ffa0a0431570bb74329b79b15b
RUN apt-get update && apt-get install -y --no-install-recommends git python3-numpy python3-pil python3-pytest \
        ros-jazzy-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/* \
    && git clone https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git /ros2_ws/src/ros_tcp_endpoint \
    && git -C /ros2_ws/src/ros_tcp_endpoint checkout ${ENDPOINT_COMMIT}

COPY src/reachy_teleop /ros2_ws/src/reachy_teleop
EXPOSE 10000 10001 8765
COPY src/frame_bridge /ros2_ws/src/frame_bridge
COPY src/reachy_vision /ros2_ws/src/reachy_vision
COPY src/reachy_arm /ros2_ws/src/reachy_arm
WORKDIR /ros2_ws
RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install

# Every shell in the container (docker exec included) gets the workspace sourced.
RUN echo 'source /ros2_ws/install/setup.bash' >> /root/.bashrc
COPY entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "reachy_vision", "sim.launch.py"]
