FROM ros:noetic-ros-core

SHELL ["/bin/bash", "-c"]

# Install system dependencies early for better caching
RUN apt update && apt install -y --no-install-recommends \
    build-essential \
    python3-catkin-tools \
    python3-pip \
    python3-rosdep \
    ros-noetic-cv-bridge \
    ros-noetic-message-filters \
    ros-noetic-tf2-ros \
    ros-noetic-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# Create a catkin workspace and copy this repository as one source tree.
WORKDIR /root/catkin_ws
COPY . /root/catkin_ws/src/yolo_ros

# Install ROS dependencies
RUN rosdep init 2>/dev/null || true
RUN rosdep update --include-eol-distros --rosdistro noetic && \
    apt-get update && \
    rosdep install --from-paths src --ignore-src -r -y --rosdistro noetic && \
    rm -rf /var/lib/apt/lists/*

# Keep the default image CPU-only. Installing PyTorch from PyPI directly would
# also pull several gigabytes of CUDA runtime libraries into this image.
RUN python3 -m pip install --no-cache-dir typing-extensions==4.13.2
RUN python3 -m pip install --no-cache-dir \
    torch==2.0.1+cpu torchvision==0.15.2+cpu \
    --index-url https://download.pytorch.org/whl/cpu

# Install the remaining Python inference dependencies.
RUN python3 -m pip install --no-cache-dir -r src/yolo_ros/requirements.txt

# Build the ROS 1 workspace.
RUN source /opt/ros/noetic/setup.bash && catkin_make

RUN echo "source /root/catkin_ws/devel/setup.bash" >> /root/.bashrc

ENV YOLO_CONFIG_DIR=/tmp/Ultralytics

CMD ["bash"]
