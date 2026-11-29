# base pinned 2026-11-29 (multi-arch index digest; bump deliberately)
FROM ros:jazzy-ros-base-noble@sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6
ARG PX4_TAG=v1.16.2
ARG PX4_MSGS_BRANCH=release/1.16
ARG XRCE_TAG=v2.4.3
ARG JOBS=4
ENV DEBIAN_FRONTEND=noninteractive MAKEFLAGS=-j${JOBS} PX4_DIR=/opt/PX4-Autopilot PX4_WS=/opt/px4_ws

RUN apt-get update && apt-get install -y --no-install-recommends \
      git sudo lsb-release wget curl ca-certificates build-essential cmake ninja-build \
      python3-pip python3-colcon-common-extensions \
      ros-jazzy-rosbag2-storage-mcap ros-jazzy-foxglove-bridge \
      libgl1-mesa-dri xvfb ffmpeg \
    && rm -rf /var/lib/apt/lists/*

# PX4 deps (gz-harmonic from OSRF repo, python reqs); NuttX toolchain not needed for SITL
RUN git clone --depth 1 --branch ${PX4_TAG} --recursive --shallow-submodules -j4 \
      https://github.com/PX4/PX4-Autopilot.git ${PX4_DIR}

# PIP_IGNORE_INSTALLED: debian-owned numpy has no RECORD file, pip cannot uninstall it
RUN apt-get update && PIP_IGNORE_INSTALLED=1 PIP_BREAK_SYSTEM_PACKAGES=1 bash ${PX4_DIR}/Tools/setup/ubuntu.sh --no-nuttx \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --break-system-packages --ignore-installed --no-cache-dir numpy scipy osqp matplotlib pandas

# shallow NuttX submodule has no tags; px_update_git_header.py requires one (value unused for SITL)
RUN git -C ${PX4_DIR}/platforms/nuttx/NuttX/nuttx tag nuttx-12.4.0 \
    && cd ${PX4_DIR} && make px4_sitl_default && rm -rf build/px4_sitl_default/src build/px4_sitl_default/_deps

RUN git clone --depth 1 --branch ${XRCE_TAG} https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/xrce \
    && cmake -S /tmp/xrce -B /tmp/xrce/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/xrce/build -j${JOBS} && cmake --install /tmp/xrce/build && ldconfig \
    && rm -rf /tmp/xrce

RUN mkdir -p ${PX4_WS}/src && git clone --depth 1 --branch ${PX4_MSGS_BRANCH} https://github.com/PX4/px4_msgs.git ${PX4_WS}/src/px4_msgs \
    && . /opt/ros/jazzy/setup.sh && cd ${PX4_WS} && colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

# acados v0.5.3 (same as the host, see docs/nmpc-setup.md); layer kept after the PX4 layers for the build cache
ARG ACADOS_TAG=v0.5.3
ARG TERA_TAG=v0.2.1
ENV ACADOS_SOURCE_DIR=/opt/acados LD_LIBRARY_PATH=/opt/acados/lib
RUN git clone --depth 1 --branch ${ACADOS_TAG} --recursive --shallow-submodules https://github.com/acados/acados.git ${ACADOS_SOURCE_DIR} \
    && cmake -S ${ACADOS_SOURCE_DIR} -B ${ACADOS_SOURCE_DIR}/build -DCMAKE_BUILD_TYPE=Release -DACADOS_WITH_QPOASES=OFF \
         -DBLASFEO_TARGET=ARMV8A_ARM_CORTEX_A57 \
    && cmake --build ${ACADOS_SOURCE_DIR}/build -j${JOBS} && cmake --install ${ACADOS_SOURCE_DIR}/build \
    && rm -rf ${ACADOS_SOURCE_DIR}/build \
    && pip3 install --break-system-packages --no-cache-dir casadi==3.8.2 --use-pep517 -e ${ACADOS_SOURCE_DIR}/interfaces/acados_template \
    && wget -q -O ${ACADOS_SOURCE_DIR}/bin/t_renderer https://github.com/acados/tera_renderer/releases/download/${TERA_TAG}/t_renderer-${TERA_TAG}-linux-arm64 \
    && chmod +x ${ACADOS_SOURCE_DIR}/bin/t_renderer

RUN printf '. /opt/ros/jazzy/setup.bash\n. %s/install/setup.bash\n' ${PX4_WS} >> /root/.bashrc
ENV LIBGL_ALWAYS_SOFTWARE=1
WORKDIR /workspace
CMD ["sleep", "infinity"]
