FROM osrf/ros:jazzy-desktop

RUN apt-get update && apt-get install -y \
        vim \
		plocate \
        mesa-utils \
		tree \
		python3-colcon-clean \
		wget \
  && apt-get clean \
  && rm -rf /var/lib/apt/lists/* \
  && updatedb

RUN echo "ubuntu ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu

USER ubuntu

RUN rosdep update --rosdistro jazzy

WORKDIR /ros2_ws
