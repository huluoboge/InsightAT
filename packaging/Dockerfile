# InsightAT desktop release image: Ubuntu 22.04 + CUDA 12.8 + cuDSS 0.7 + Ceres hy.
# Produces one integrated GUI + Viewer + CLI AppImage from the Ubuntu 22.04 baseline.
#
# Local development does NOT need this image — use packaging/linux/build.sh
# with system Ceres (apt libceres-dev). This Dockerfile is for CI/release GPU BA.
#
#   docker build -t insightat:cuda12.8-ubuntu22.04 -f packaging/Dockerfile .
#   ./packaging/docker-build.sh run

FROM nvidia/cuda:12.8.0-devel-ubuntu22.04

ENV DEBIAN_FRONTEND=noninteractive \
    TZ=UTC \
    CUDA_HOME=/usr/local/cuda \
    PATH=/usr/local/cuda/bin:${PATH} \
    LD_LIBRARY_PATH=/usr/local/cuda/lib64:${LD_LIBRARY_PATH}

WORKDIR /workspace/insightat

# cuDSS 0.7.1.4 from NVIDIA redistributable (not apt 0.8.x — breaks Ceres hy API).
ARG CUDSS_VERSION=0.7.1.4
ARG CUDSS_ARCHIVE=libcudss-linux-x86_64-${CUDSS_VERSION}_cuda12-archive
ARG CUDSS_URL=https://developer.download.nvidia.com/compute/cudss/redist/libcudss/linux-x86_64/${CUDSS_ARCHIVE}.tar.xz
ENV CUDSS_ROOT=/opt/nvidia/cudss/${CUDSS_VERSION}
ENV LD_LIBRARY_PATH=${CUDSS_ROOT}/lib:${CUDSS_ROOT}/lib64:${LD_LIBRARY_PATH}
ENV CMAKE_PREFIX_PATH=${CUDSS_ROOT}

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    git \
    python3 \
    python3-pip \
    libeigen3-dev \
    libgflags-dev \
    libgoogle-glog-dev \
    libopencv-dev \
    libgdal-dev \
    libglew-dev \
    libegl1-mesa-dev \
    libopengl0 \
    libsuitesparse-dev \
    libmetis-dev \
    libtbb-dev \
    libopenblas-dev \
    liblapack-dev \
    liblapacke-dev \
    libboost-filesystem-dev \
    libboost-program-options-dev \
    libboost-system-dev \
    libasound2 \
    libnss3 \
    libatk1.0-0 \
    libatk-bridge2.0-0 \
    libx11-xcb1 \
    libxcomposite1 \
    libxdamage1 \
    libxrandr2 \
    libxss1 \
    libgbm1 \
    libgtk-3-0 \
    p7zip-full \
    wget \
    xz-utils \
    file \
    fuse \
    libfuse2 \
    squashfs-tools \
    dpkg-dev \
    patchelf \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir "cmake>=3.24" \
    && cmake --version \
    && mkdir -p /opt/nvidia/cudss \
    && wget -q "${CUDSS_URL}" -O /tmp/cudss.tar.xz \
    && tar -xJf /tmp/cudss.tar.xz -C /opt/nvidia/cudss \
    && mv "/opt/nvidia/cudss/${CUDSS_ARCHIVE}" "${CUDSS_ROOT}" \
    && rm -f /tmp/cudss.tar.xz \
    && test -f "${CUDSS_ROOT}/include/cudss.h" \
    && (test -d "${CUDSS_ROOT}/lib/cmake/cudss" || test -d "${CUDSS_ROOT}/lib64/cmake/cudss") \
    && echo "cuDSS ${CUDSS_VERSION} installed at ${CUDSS_ROOT}"

# Official Node.js 20 linux-x64 binaries target an older glibc than Ubuntu 22.04.
# Do not copy Node from a newer Debian image.
ARG NODE_VERSION=20.19.4
RUN wget -q "https://nodejs.org/dist/v${NODE_VERSION}/node-v${NODE_VERSION}-linux-x64.tar.xz" -O /tmp/node.tar.xz \
    && tar -xJf /tmp/node.tar.xz -C /usr/local --strip-components=1 \
    && rm -f /tmp/node.tar.xz \
    && node --version \
    && npm --version

# Custom Ceres-Solver (CUDA 12 + cuDSS 0.7) — CUDA BA fallback.
RUN git clone --branch hy --depth 1 --recurse-submodules https://github.com/huluoboge/ceres-solver.git /tmp/ceres-solver \
    && cd /tmp/ceres-solver \
    && chmod +x build_cuda12.sh \
    && CUDSS_CMAKE_DIR="$(find "${CUDSS_ROOT}" -type d -path '*/cmake/cudss' | head -1)" \
    && test -n "${CUDSS_CMAKE_DIR}" \
    && sed -i "s|CUDSS_CMAKE_DIR=\".*\"|CUDSS_CMAKE_DIR=\"${CUDSS_CMAKE_DIR}\"|" build_cuda12.sh \
    && ./build_cuda12.sh \
    && cd build_cuda128 \
    && make install \
    && rm -rf /tmp/ceres-solver

COPY . .

ARG CMAKE_CUDA_ARCHITECTURES="60;61;70;75;80;86;89;90-virtual"
ARG INSIGHTAT_VERSION=0.3.3-cuda12.8
ENV CMAKE_CUDA_ARCHITECTURES=${CMAKE_CUDA_ARCHITECTURES} \
    INSIGHTAT_NVCC=/usr/local/cuda/bin/nvcc \
    CUDAToolkit_ROOT=/usr/local/cuda \
    CUDA_LIBS_DIR=/usr/local/cuda/lib64 \
    VERSION=${INSIGHTAT_VERSION} \
    APPIMAGE_EXTRACT_AND_RUN=1

RUN chmod +x ./build.sh ./packaging/linux/build.sh ./packaging/appimage/*.sh ./packaging/electron/*.sh \
    && ./build.sh package \
    && build/isat_project --help 2>&1 | head -5 \
    && echo "Smoke test OK" \
    && appimage="$(find build/sfm-gui -maxdepth 1 -type f -name '*.AppImage' -print -quit)" \
    && test -n "${appimage}" \
    && mkdir -p build/release \
    && release_appimage="build/release/InsightAT-desktop-${VERSION}-linux-x86_64.AppImage" \
    && cp -a "${appimage}" "${release_appimage}" \
    && (cd build/release && sha256sum "$(basename "${release_appimage}")" > "$(basename "${release_appimage}").sha256")

CMD ["/bin/bash"]
