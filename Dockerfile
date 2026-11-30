FROM nvidia/cuda:13.2.1-devel-ubuntu24.04

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 ROS_DISTRO=jazzy

# ROS and build tools. CUDA stays inside the container.
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates curl gnupg git build-essential cmake pkg-config \
    python3-dev python3-venv python3-pip python3-socks \
    libusb-1.0-0-dev libssl-dev libudev-dev libgl1 libglib2.0-0 \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-base ros-dev-tools ros-jazzy-ackermann-msgs \
    ros-jazzy-vision-msgs ros-jazzy-cv-bridge ros-jazzy-foxglove-bridge \
    ros-jazzy-joy ros-jazzy-robot-state-publisher \
    ros-jazzy-tf2-geometry-msgs ros-jazzy-image-view ros-jazzy-image-transport \
    ros-jazzy-diagnostic-updater ros-jazzy-xacro ros-jazzy-launch-xml \
    ros-jazzy-serial-driver ros-jazzy-ament-cmake-auto \
    python3-numpy python3-scipy python3-opencv python3-transforms3d \
    && rm -rf /var/lib/apt/lists/*

# Keep Jazzy's NumPy/OpenCV ABI while adding the CUDA Python stack.
RUN python3 -m venv --system-site-packages /opt/venv
ENV PATH=/opt/venv/bin:$PATH
RUN printf 'numpy==1.26.4\nopencv-python==4.10.0.84\ntorch==2.10.0\ntorchvision==0.25.0\n' > /opt/python-constraints.txt \
    && pip install --no-cache-dir --index-url https://download.pytorch.org/whl/cu130 torch==2.10.0 torchvision==0.25.0
RUN pip install --no-cache-dir --extra-index-url https://pypi.nvidia.com -c /opt/python-constraints.txt \
       ultralytics==8.4.215 tensorrt-cu13==10.16.1.11 pycuda==2026.1 \
       git+https://github.com/william-mx/ros2_pydata.git@040a9fd5933005dd053857d93338435496e560eb

# RealSense uses USB directly; no host kernel patch or SDK is needed.
RUN git clone --depth 1 --branch v2.58.4 https://github.com/realsenseai/librealsense.git /tmp/librealsense \
    && cmake -S /tmp/librealsense -B /tmp/librealsense/build \
       -DCMAKE_BUILD_TYPE=Release -DFORCE_RSUSB_BACKEND=ON \
       -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF \
    && cmake --build /tmp/librealsense/build -j2 \
    && cmake --install /tmp/librealsense/build && ldconfig \
    && rm -rf /tmp/librealsense

# Manufacturer packages belong to the image, outside the student workspace.
WORKDIR /opt/vendor_ws
RUN mkdir src \
    && git clone --depth 1 --branch 4.58.4 https://github.com/realsenseai/realsense-ros.git src/realsense-ros \
    && git clone --branch ros2 https://github.com/Slamtec/rplidar_ros.git src/rplidar_ros \
    && git -C src/rplidar_ros checkout 24cc9b6dea97e045bda1408eaa867ce730fd3fc3 \
    && git clone https://github.com/f1tenth/vesc.git src/vesc \
    && git -C src/vesc checkout 153998df8545fe1781b975df88e411b4e71d4bfe \
    && git clone https://github.com/micro-ROS/micro-ROS-Agent.git src/micro-ROS-Agent \
    && git -C src/micro-ROS-Agent checkout 7c932329ad5591ef23942ef1962534258c16b000 \
    && git clone --depth 1 --branch jazzy https://github.com/micro-ROS/micro_ros_msgs.git src/micro_ros_msgs \
    && source /opt/ros/jazzy/setup.bash \
    && rosdep init && rosdep update --rosdistro jazzy \
    && apt-get update && apt-get install -y --no-install-recommends ros-jazzy-asio-cmake-module libasio-dev \
    && rosdep install --from-paths src --ignore-src --rosdistro jazzy -y --skip-keys librealsense2 \
    && rm -rf /var/lib/apt/lists/*
# Two compiler jobs keep the build within the Orin's 8 GB RAM.
RUN source /opt/ros/jazzy/setup.bash \
    && MAKEFLAGS=-j2 colcon build --merge-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log

# Generate student ROS entrypoints with the Python environment that contains AI packages.
RUN pip install --no-cache-dir --ignore-installed --no-deps colcon-core==0.21.3

# Bundle the default detector so students can start without a model download.
RUN mkdir -p /opt/models \
    && curl -fLsS https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo11n.pt -o /opt/models/yolo11n.pt \
    && echo '0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1  /opt/models/yolo11n.pt' | sha256sum -c -

COPY ros_entrypoint.sh /ros_entrypoint.sh
COPY .bash_aliases /root/.bash_aliases
COPY --chmod=755 scripts/reset_micro /usr/local/bin/reset_micro
# Use the JetPack driver; Toolkit 1.19 cannot parse the bundled Orin compat library.
RUN rm -rf /usr/local/cuda/compat /usr/local/cuda/compat_orin \
    && chmod +x /ros_entrypoint.sh \
    && echo 'source /ros_entrypoint.sh; set +e' >> /root/.bashrc
WORKDIR /mxck2_ws
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
