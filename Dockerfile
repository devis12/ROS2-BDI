FROM ghcr.io/ros-tooling/setup-ros-docker/setup-ros-docker-ubuntu-resolute-ros-lyrical-ros-base:master@sha256:95a4d9252ea812072b60f1e6958e67d87d2a836ca385ccc2ceec1422be9cf9d0

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install --no-install-recommends -y \
    build-essential \
    git \
    libboost-dev \
    libsqlite3-dev \
    libyaml-cpp-dev \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-vcstool \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /tmp
