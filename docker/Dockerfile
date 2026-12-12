# Multi-arch (amd64 / arm64) reproducible development & runtime container for OmniMorph Runtime.
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base

ARG ORT_VERSION=1.19.2
ARG BUILD_EDGE_ONLY=0
ARG ENABLE_PINOCCHIO=0

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=${ROS_DISTRO} \
    OMNIMORPH_RUNTIME_ROOT=/workspace/omnimorph_runtime

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ccache \
    cmake \
    curl \
    git \
    libeigen3-dev \
    liblz4-dev \
    libyaml-cpp-dev \
    libzstd-dev \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-pip \
    python3-yaml \
    ros-${ROS_DISTRO}-ament-cmake-gtest \
    ros-${ROS_DISTRO}-ament-index-cpp \
    ros-${ROS_DISTRO}-rmw-fastrtps-cpp \
    && rm -rf /var/lib/apt/lists/*

# Install matching architecture ONNX Runtime release
RUN ARCH="$(uname -m)" && \
    if [ "${ARCH}" = "x86_64" ]; then ORT_ARCH="x64"; \
    elif [ "${ARCH}" = "aarch64" ]; then ORT_ARCH="aarch64"; \
    else echo "Unsupported arch: ${ARCH}" && exit 1; fi && \
    curl -fsSL "https://github.com/microsoft/onnxruntime/releases/download/v${ORT_VERSION}/onnxruntime-linux-${ORT_ARCH}-${ORT_VERSION}.tgz" \
      -o /tmp/ort.tgz && \
    mkdir -p /opt/onnxruntime && \
    tar -xzf /tmp/ort.tgz --strip-components=1 -C /opt/onnxruntime && \
    rm -f /tmp/ort.tgz

ENV ONNXRUNTIME_ROOT=/opt/onnxruntime \
    LD_LIBRARY_PATH=/opt/onnxruntime/lib:${LD_LIBRARY_PATH}

WORKDIR /workspace/omnimorph_runtime
COPY . /workspace/omnimorph_runtime

RUN bash -lc 'source /opt/ros/${ROS_DISTRO}/setup.bash && \
    if [ "${BUILD_EDGE_ONLY}" = "1" ]; then \
      ./script/build_edge.sh --edge-only --jobs 2; \
    else \
      ./script/build_edge.sh --edge-only --with-tests --jobs 2; \
    fi'

ENTRYPOINT ["/bin/bash", "-lc"]
CMD ["source /opt/ros/${ROS_DISTRO}/setup.bash && source install/setup.bash && bash"]
