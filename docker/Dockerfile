# LI-Init on ROS 2 Jazzy (Ubuntu 24.04)
# Original ROS 1 Dockerfile author: Tae Young Kim (tyoung96@yonsei.ac.kr)

FROM ros:jazzy

ENV DEBIAN_FRONTEND=noninteractive

# PCL, Eigen, Ceres (2.2), matplotlib for the result plots, RViz2
RUN apt-get update && apt-get install -y --no-install-recommends \
      cmake git libeigen3-dev libpcl-dev libceres-dev \
      python3-dev python3-numpy python3-matplotlib python3-tk \
      ros-jazzy-pcl-conversions ros-jazzy-tf2-ros ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/*

# Livox-SDK2 (needed by livox_ros_driver2)
WORKDIR /opt
RUN git clone --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git \
    && cmake -S Livox-SDK2 -B Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build Livox-SDK2/build -j"$(nproc)" \
    && cmake --install Livox-SDK2/build \
    && rm -rf Livox-SDK2

# livox_ros_driver2 (provides livox_ros_driver2/msg/CustomMsg)
WORKDIR /home/ws_livox/src
RUN git clone --depth 1 https://github.com/Livox-SDK/livox_ros_driver2.git \
    && /bin/bash -c '. /opt/ros/jazzy/setup.bash && cd livox_ros_driver2 && ./build.sh jazzy'

# LI-Init itself is mounted at /home/ros2_ws/src/LiDAR_IMU_Init (see docker_start.md)
COPY ./ros_entrypoint.sh /
RUN chmod 755 /ros_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh"]

CMD ["bash"]
