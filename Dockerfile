FROM ros:humble-ros-core-jammy@sha256:8f9b5c6fcf5ba806087556ff7a66033c9bb45b3082270cef5684d239a4f54045
ARG TARGETARCH
ARG SDK_REV=814556d15970dd2ecf1c9984e845ca02ab07e206
ENV DEBIAN_FRONTEND=noninteractive CYCLONEDDS_HOME=/opt/cyclone LD_LIBRARY_PATH=/opt/cyclone/lib PYTHONDONTWRITEBYTECODE=1
RUN test "$TARGETARCH" = arm64 && apt-get update && apt-get install -y --no-install-recommends \
    git ca-certificates python3-venv python3-dev build-essential cmake libusb-1.0-0 libudev1 libgl1 libglib2.0-0 \
    ros-humble-rclpy ros-humble-sensor-msgs ros-humble-std-msgs ros-humble-rmw-fastrtps-cpp && rm -rf /var/lib/apt/lists/*
RUN git clone --depth 1 -b 0.10.2 https://github.com/eclipse-cyclonedds/cyclonedds.git /tmp/dds && \
    cmake -S /tmp/dds -B /tmp/dds/build -DCMAKE_INSTALL_PREFIX=/opt/cyclone -DCMAKE_INSTALL_LIBDIR=lib -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF && \
    cmake --build /tmp/dds/build -j2 --target install
WORKDIR /opt/rua
COPY wheel/ wheel/
RUN python3 -m venv .venv-orin && .venv-orin/bin/python -m pip install -U pip 'setuptools<81' wheel && \
    .venv-orin/bin/pip install -r wheel/requirements_orin.txt wheel/*.whl pyserial python-can \
    av==17.1.0 pyrealsense2==2.59.2.11152 'opencv-python<4.12' 'cyclonedds==0.10.2' \
    "git+https://github.com/unitreerobotics/unitree_sdk2_python.git@$SDK_REV" && .venv-orin/bin/pip check
COPY orin/ orin/
COPY run_orin_container.sh ./
RUN bash -c 'source /opt/ros/humble/setup.bash && .venv-orin/bin/python -c "import sys, platform; assert platform.machine()==\"aarch64\" and sys.version_info >= (3,10); sys.path.insert(0,\"orin\"); import rclpy, sensor_msgs.msg, pyrealsense2, cyclonedds, tongyuan_rua, g1_bridge, g1_measured, g1_lab, g1_control, std_msgs.msg; from unitree_sdk2py.core.channel import ChannelSubscriber; from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_; from unitree_sdk2py.utils.crc import CRC; CRC()"'
ENV HOME=/data RUA_SITE_CONFIG=/site/site.yaml RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENTRYPOINT ["/ros_entrypoint.sh","bash","orin/start_g1_readonly.sh"]
