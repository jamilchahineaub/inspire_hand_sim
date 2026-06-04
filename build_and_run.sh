#!/bin/bash
# Builds the hand_mujoco Docker image and launches the container.
# Mirrors unitree_mujoco/build_and_run.sh in structure.
#
# Volumes:
#   model/   and  scripts/  are live-mounted so edits on host are instant.
#   ~/unitree_ros/robots/g1_description  mounted read-only as /workspace/robot_assets
#   (the MJCF meshdir and URDF files are resolved there inside the container)
#
# Networking:
#   --network host   — same network namespace as host; CycloneDDS multicast works
#                      transparently, enabling future ROS 2 camera topic subscription.
#   ROS_DOMAIN_ID=0  — matches g1_upperbody_ros2 default.

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"

docker build -t hand_mujoco:v1 .
xhost +local:docker

docker run -it --rm --name hand_mujoco \
  --network host \
  --gpus all \
  --runtime=nvidia \
  --device /dev/dri \
  -e DISPLAY=$DISPLAY \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
  -e __NV_PRIME_RENDER_OFFLOAD=1 \
  -e ROS_DOMAIN_ID=0 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v $SCRIPT_DIR/model:/workspace/hand_mujoco/model \
  -v $SCRIPT_DIR/scripts:/workspace/hand_mujoco/scripts \
  -v $HOME/unitree_ros/robots/g1_description:/workspace/robot_assets:ro \
  -v $SCRIPT_DIR/ros2_ws:/workspace/hand_mujoco/ros2_ws \
  -v $SCRIPT_DIR/../inspire_hand_teleop/src/hand_perception_msgs:/workspace/hand_mujoco/ros2_ws/src/hand_perception_msgs:ro \
  hand_mujoco:v1
