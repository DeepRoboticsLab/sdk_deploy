FROM ros:humble-ros-base-jammy@sha256:c9216ad36f6d7c69994cb192df28f6d325766dc2e0851f0c2809f438d7e5c221
RUN apt-get -o Dir::Etc::sourceparts=- update && DEBIAN_FRONTEND=noninteractive apt-get -o Dir::Etc::sourceparts=- install -y --no-install-recommends python3-pip libgl1 libglfw3 && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir --only-binary=:all: numpy==1.26.4 scipy==1.15.3 mujoco==3.3.7
ENV HOME=/tmp/ros-user
USER 1000:1000
WORKDIR /tmp
