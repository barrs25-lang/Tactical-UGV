# Image that builds and runs the Chrono simulation of the tactical UGV stack (see README.md).
# Contents: Ubuntu 22.04, CUDA, ROS 2 Humble, VulkanSceneGraph, OptiX, Chrono, the ARTcar simulation and the
# dependencies of the stack. The stack's source is not copied in: docker-compose.yml mounts this repository.
FROM ubuntu:22.04

ARG CUDA_VERSION=12-2
# Oldest GPU architecture to build the CUDA code for (75 = RTX 20 series; newer GPUs also run it)
ARG CUDA_ARCH=75
ARG OPTIX_INSTALLER=NVIDIA-OptiX-SDK-9.0.0-linux64-x86_64.sh
ARG CHRONO_COMMIT=9faf13dd8f1128dd75ed233a9627027b0422c3f7
ARG CHRONO_ROS_INTERFACES_COMMIT=a15959da579a653694fedde18ce8759674a8ab10
# Parallel compile jobs; raise it if the machine has plenty of RAM
ARG NINJA_JOBS=2
ARG USER_UID=1000
ARG USER_GID=1000
ARG DEBIAN_FRONTEND=noninteractive

# ---- Base packages and user ----------------------------------------------------------------------------------------
RUN apt-get update && apt-get install --no-install-recommends -y \
        sudo ca-certificates curl wget gnupg lsb-release software-properties-common unzip git vim \
        build-essential cmake ninja-build python3-pip python3-numpy python3-matplotlib \
        libeigen3-dev libxxf86vm-dev freeglut3-dev libglu1-mesa-dev libglew-dev libglfw3-dev \
        libblas-dev liblapack-dev xorg-dev && \
    rm -rf /var/lib/apt/lists/*

RUN groupadd -o -g ${USER_GID} ugv && \
    useradd -o -u ${USER_UID} -g ${USER_GID} -G video,dialout --create-home --shell /bin/bash ugv && \
    echo "ugv ALL=(ALL) NOPASSWD: ALL" > /etc/sudoers.d/ugv && chmod 0440 /etc/sudoers.d/ugv

# ---- CUDA ----------------------------------------------------------------------------------------------------------
RUN wget -q https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb && \
    dpkg -i cuda-keyring_1.1-1_all.deb && rm cuda-keyring_1.1-1_all.deb && \
    apt-get update && apt-get install --no-install-recommends -y cuda-toolkit-${CUDA_VERSION} && \
    rm -rf /var/lib/apt/lists/*

# ---- ROS 2 Humble, and the packages used by the simulation and the stack -------------------------------------------
RUN add-apt-repository -y universe && \
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    echo "deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
        > /etc/apt/sources.list.d/ros2.list && \
    apt-get update && apt-get install -y \
        ros-humble-ros-base python3-colcon-common-extensions python3-rosdep \
        ros-humble-rviz2 ros-humble-robot-state-publisher \
        ros-humble-octomap-server ros-humble-octomap-msgs ros-humble-octomap-rviz-plugins \
        ros-humble-ackermann-msgs \
        libncurses-dev libx11-dev libxrandr-dev libxi-dev libboost-dev \
        libatlas-base-dev libmumps-seq-dev libsdpa-dev && \
    rm -rf /var/lib/apt/lists/*
RUN rosdep init

# ---- Vulkan SDK ----------------------------------------------------------------------------------------------------
RUN wget -qO- https://packages.lunarg.com/lunarg-signing-key-pub.asc > /etc/apt/trusted.gpg.d/lunarg.asc && \
    wget -qO /etc/apt/sources.list.d/lunarg-vulkan.list \
        http://packages.lunarg.com/vulkan/lunarg-vulkan-jammy.list && \
    apt-get update && apt-get install -y vulkan-sdk && \
    rm -rf /var/lib/apt/lists/*

USER ugv
ENV HOME=/home/ugv
WORKDIR /home/ugv
RUN rosdep update

# ---- chrono_ros_interfaces -----------------------------------------------------------------------------------------
RUN git clone https://github.com/projectchrono/chrono_ros_interfaces.git packages/workspace/src/chrono_ros_interfaces && \
    git -C packages/workspace/src/chrono_ros_interfaces checkout ${CHRONO_ROS_INTERFACES_COMMIT} && \
    cd packages/workspace && . /opt/ros/humble/setup.sh && colcon build --packages-select chrono_ros_interfaces

# ---- Chrono sources, with the patch for the VulkanSceneGraph version used ------------------------------------------
RUN git clone --recursive https://github.com/projectchrono/chrono.git && \
    git -C chrono checkout ${CHRONO_COMMIT} && \
    git -C chrono submodule update --init --recursive
COPY patches/vsg.patch /tmp/vsg.patch
RUN git -C chrono apply /tmp/vsg.patch

# ---- VulkanSceneGraph (built with Chrono's script) -----------------------------------------------------------------
# The script does not stop on errors, so check that the packages Chrono needs were installed
RUN mkdir /tmp/vsg-build && cd /tmp/vsg-build && \
    bash /home/ugv/chrono/contrib/build-scripts/linux/buildVSG.sh /home/ugv/packages/vsg && \
    test -d /home/ugv/packages/vsg/lib/cmake/vsg && \
    test -d /home/ugv/packages/vsg/lib/cmake/vsgImGui && \
    test -d /home/ugv/packages/vsg/lib/cmake/vsgXchange && \
    rm -rf /tmp/vsg-build

# ---- OptiX ---------------------------------------------------------------------------------------------------------
COPY ${OPTIX_INSTALLER} /tmp/optix.sh
RUN mkdir -p packages/optix && bash /tmp/optix.sh --prefix=/home/ugv/packages/optix --skip-license

# ---- Chrono, then the simulation -----------------------------------------------------------------------------------
RUN . /opt/ros/humble/setup.sh && . /home/ugv/packages/workspace/install/setup.sh && \
    VSG=/home/ugv/packages/vsg/lib/cmake && \
    cmake -S chrono -B chrono/build -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/home/ugv/packages/chrono \
        -DBUILD_DEMOS=OFF -DBUILD_BENCHMARKING=OFF -DBUILD_TESTING=OFF \
        -DCH_ENABLE_MODULE_ROS=ON \
        -DCH_ENABLE_MODULE_VSG=ON \
        -DCH_ENABLE_MODULE_VEHICLE=ON \
        -DCH_ENABLE_MODULE_SENSOR=ON \
        -Dvsg_DIR=$VSG/vsg -DvsgImGui_DIR=$VSG/vsgImGui -DvsgXchange_DIR=$VSG/vsgXchange \
        -DOptiX_INSTALL_DIR=/home/ugv/packages/optix \
        -DUSE_CUDA_NVRTC=ON \
        -DCHRONO_CUDA_ARCHITECTURES=${CUDA_ARCH} \
        -DCMAKE_LIBRARY_PATH=$(find /usr/local/cuda/ -type d -name stubs) \
        -DEigen3_DIR=/usr/lib/cmake/eigen3 && \
    ninja -C chrono/build -j${NINJA_JOBS} && ninja -C chrono/build install && \
    rm -rf chrono/build

COPY --chown=ugv demo sim/src
RUN . /opt/ros/humble/setup.sh && . /home/ugv/packages/workspace/install/setup.sh && \
    VSG=/home/ugv/packages/vsg/lib/cmake && \
    cmake -S sim/src -B sim/build -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DChrono_DIR=/home/ugv/packages/chrono/lib/cmake/Chrono \
        -Dvsg_DIR=$VSG/vsg -DvsgImGui_DIR=$VSG/vsgImGui -DvsgXchange_DIR=$VSG/vsgXchange \
        -DEigen3_DIR=/usr/lib/cmake/eigen3 && \
    ninja -C sim/build

# ---- Run-time environment ------------------------------------------------------------------------------------------
ENV CHRONO_SIM_BIN=/home/ugv/sim/build/demo_ROS_artcar_depth
ENV VSG_FILE_PATH=/home/ugv/packages/vsg/share/vsgExamples
ENV PATH=/usr/local/cuda/bin:${PATH}
ENV LD_LIBRARY_PATH=/usr/local/cuda/lib:/home/ugv/packages/vsg/lib:/home/ugv/packages/chrono/lib
RUN echo ". /opt/ros/humble/setup.bash" >> .bashrc && \
    echo ". /home/ugv/packages/workspace/install/setup.bash" >> .bashrc && \
    echo '[ -f /home/ugv/Tactical-UGV/install/setup.bash ] && . /home/ugv/Tactical-UGV/install/setup.bash' >> .bashrc

WORKDIR /home/ugv/Tactical-UGV
CMD ["/bin/bash"]
