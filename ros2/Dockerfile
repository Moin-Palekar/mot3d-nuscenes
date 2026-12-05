FROM ros:jazzy

RUN apt-get update && apt-get install -y --no-install-recommends \
      git \
      ninja-build \
      python3-colcon-common-extensions \
      ros-jazzy-vision-msgs \
      ros-jazzy-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
