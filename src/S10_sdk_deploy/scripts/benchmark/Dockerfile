FROM ros:humble-ros-base-jammy
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake git python3-pip python3-colcon-common-extensions \
    libjsoncpp-dev libgl1 libglfw3 procps \
    ros-humble-rosidl-default-generators ros-humble-geometry-msgs ros-humble-sensor-msgs \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir --target /opt/s10-sim \
      numpy==1.24.4 scipy==1.10.1 mujoco==3.3.7
ENV S10_SIM_PATH=/opt/s10-sim
WORKDIR /ws
