# ROS 2 Humble CI base image for rebotarm-ros2-stack.
#
# Bakes: apt deps from workspace package.xml trees (via rosdep) + pytest/yaml/ccache.
# Does NOT bake: full workspace source, colcon install space, hardware overlays,
#                stararm102_description, or micro_ros_agent.
#
# Image: ghcr.io/phamstered/rebotarm-ros2-ci
# Follow-up PR will pin .github/workflows/ci.yml to this image @sha256:<digest>.

FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble

# Use bash: Ubuntu /bin/sh (dash) has no pipefail.
SHELL ["/bin/bash", "-c"]

# BuildKit exposes every package to rosdep without adding sources to image layers.
RUN --mount=type=bind,source=src,target=/tmp/ws/src,readonly \
    set -euo pipefail \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-setuptools \
      python3-pytest \
      python3-yaml \
      ccache \
 && rosdep update --rosdistro "${ROS_DISTRO}" \
 && rosdep install --from-paths /tmp/ws/src --ignore-src -y \
      --rosdistro "${ROS_DISTRO}" \
      --skip-keys "stararm102_description micro_ros_agent ament_python" \
 && rm -rf /var/lib/apt/lists/*
