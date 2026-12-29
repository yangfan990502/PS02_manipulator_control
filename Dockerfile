# PS02 机械臂运动控制学习项目运行环境
# Ubuntu 22.04 + Python 3.10 + MuJoCo 3.10.0
# 支持：无渲染物理仿真、OSMesa/CPU 离屏渲染、EGL GPU 离屏渲染、GLFW/X11 窗口渲染

FROM ubuntu:22.04

ARG MUJOCO_VERSION=3.10.0
ARG USERNAME=mujoco
ARG USER_UID=1000
ARG USER_GID=1000
# 国内网络可在构建时传入 USE_CN_MIRROR=1，改用阿里云 apt / PyPI 源
ARG USE_CN_MIRROR=0

LABEL org.opencontainers.image.title="PS02 MuJoCo" \
      org.opencontainers.image.description="MuJoCo ${MUJOCO_VERSION} runtime for PS02 manipulator control" \
      org.opencontainers.image.source="https://github.com/google-deepmind/mujoco"

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PIP_NO_CACHE_DIR=1 \
    MUJOCO_VERSION=${MUJOCO_VERSION}

# 按需切换软件源。默认使用 Ubuntu / PyPI 官方源，便于在其他电脑上直接构建。
RUN if [ "${USE_CN_MIRROR}" = "1" ]; then \
        sed -i 's|http://archive.ubuntu.com|http://mirrors.aliyun.com|g' /etc/apt/sources.list; \
        sed -i 's|http://security.ubuntu.com|http://mirrors.aliyun.com|g' /etc/apt/sources.list; \
        apt-get update; \
        apt-get install -y --no-install-recommends ca-certificates; \
        sed -i 's|http://mirrors.aliyun.com|https://mirrors.aliyun.com|g' /etc/apt/sources.list; \
    fi \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        curl \
        git \
        libegl1 \
        libgl1 \
        libgl1-mesa-dri \
        libglvnd0 \
        libglew2.2 \
        libglfw3 \
        libosmesa6 \
        libx11-6 \
        libxcursor1 \
        libxext6 \
        libxi6 \
        libxinerama1 \
        libxrandr2 \
        libxrender1 \
        mesa-utils \
        python3 \
        python3-dev \
        python3-pip \
        vim \
        wget \
    && rm -rf /var/lib/apt/lists/*

COPY requirements.txt /tmp/requirements.txt

RUN if [ "${USE_CN_MIRROR}" = "1" ]; then \
        PIP_INDEX_ARGS="-i https://mirrors.aliyun.com/pypi/simple/ --trusted-host mirrors.aliyun.com"; \
    else \
        PIP_INDEX_ARGS=""; \
    fi \
    && python3 -m pip install --no-cache-dir --upgrade pip setuptools wheel ${PIP_INDEX_ARGS} \
    && python3 -m pip install --no-cache-dir ${PIP_INDEX_ARGS} -r /tmp/requirements.txt \
    && python3 -c "import mujoco; assert mujoco.__version__ == '${MUJOCO_VERSION}', mujoco.__version__" \
    && rm -f /tmp/requirements.txt

# 使用与宿主机一致的 UID/GID，挂载项目目录后新建文件仍归当前用户所有
RUN groupadd --gid "${USER_GID}" "${USERNAME}" \
    && useradd --uid "${USER_UID}" \
        --gid "${USER_GID}" \
        --create-home \
        --shell /bin/bash \
        "${USERNAME}"

ENV HOME=/home/${USERNAME}

WORKDIR /workspace

# 将项目文件复制进镜像，其他电脑即使不挂载目录也可以直接运行
COPY --chown=${USERNAME}:${USERNAME} . /workspace

USER ${USERNAME}

CMD ["/bin/bash"]
