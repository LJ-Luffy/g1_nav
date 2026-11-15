FROM ros:humble-ros-base-jammy
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

RUN sed -i 's|http://ports.ubuntu.com|https://ports.ubuntu.com|g' /etc/apt/sources.list \
    && apt-get -o Acquire::Retries=3 update \
    && apt-get -o Acquire::Retries=3 install -y --no-install-recommends \
    build-essential cmake git ca-certificates pkg-config iproute2 iputils-ping \
    libssl-dev libapr1-dev libeigen3-dev libpcl-dev nlohmann-json3-dev \
    python3-dev python3-pip python3-setuptools python3-wheel python3-venv \
    python3-colcon-common-extensions python3-numpy python3-scipy python3-yaml \
    python3-opencv python3-matplotlib fonts-noto-cjk \
    ros-humble-ament-cmake-python ros-humble-navigation2 ros-humble-nav2-bringup \
    ros-humble-rtabmap-ros ros-humble-pcl-ros ros-humble-pcl-conversions \
    ros-humble-robot-state-publisher ros-humble-rmw-cyclonedds-cpp \
    ros-humble-rviz2 ros-humble-rviz-default-plugins \
    ros-humble-ament-cmake-gtest ros-humble-demo-nodes-cpp \
    && rm -rf /var/lib/apt/lists/*

RUN git clone --branch v1.3.1 --depth 1 \
      https://github.com/Livox-SDK/Livox-SDK2.git /tmp/Livox-SDK2 \
    && cmake -S /tmp/Livox-SDK2 -B /tmp/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/Livox-SDK2/build --parallel 2 \
    && cmake --install /tmp/Livox-SDK2/build \
    && ldconfig && rm -rf /tmp/Livox-SDK2

RUN git clone --branch 0.10.2 --depth 1 \
      https://github.com/eclipse-cyclonedds/cyclonedds.git /tmp/cyclonedds \
    && cmake -S /tmp/cyclonedds -B /tmp/cyclonedds/build \
      -DCMAKE_INSTALL_PREFIX=/opt/unitree-cyclonedds -DBUILD_EXAMPLES=OFF \
    && cmake --build /tmp/cyclonedds/build --parallel 2 \
    && cmake --install /tmp/cyclonedds/build && rm -rf /tmp/cyclonedds

ENV CYCLONEDDS_HOME=/opt/unitree-cyclonedds
ENV LD_LIBRARY_PATH=/opt/unitree-cyclonedds/lib
RUN /usr/bin/python3 -m pip install --no-cache-dir --no-binary=cyclonedds 'cyclonedds==0.10.2'

ARG NAV_UID=1000
ARG NAV_GID=1000
RUN groupadd --gid ${NAV_GID} unitree \
    && useradd --create-home --uid ${NAV_UID} --gid ${NAV_GID} --shell /bin/bash unitree
USER unitree
ENV HOME=/home/unitree
ENV OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
WORKDIR /home/unitree/g1_nav
CMD ["sleep", "infinity"]
