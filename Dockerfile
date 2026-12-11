FROM osrf/ros:humble-desktop-full
SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends gazebo libgazebo-dev ros-humble-gazebo-ros-pkgs python3-pip python3-numpy python3-scipy python3-opencv python3-matplotlib python3-pil && rm -rf /var/lib/apt/lists/*
WORKDIR /travail
ENTRYPOINT ["/bin/bash"]
