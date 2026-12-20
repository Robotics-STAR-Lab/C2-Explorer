# C2-Explorer (IROS 2026) - replication image: ROS Noetic, headless, GPU LiDAR renderer (CPU fallback).
# "C2-Explorer: Contiguity-Driven Task Allocation with Connectivity-Aware Task Representation
#  for Decentralized Multi-UAV Exploration"
#
# Build (from the repo root, at most 3 parallel compile jobs):
#   docker build --progress=plain -t osrr/robotics-star-lab__c2-explorer:demo .
# Run the default headless demo (4 UAVs, Open-plan Office, the README Quick Start scene) with the
# upstream OpenGL LiDAR renderer on the GPU (Xvfb + VirtualGL/EGL):
#   docker run --rm --name osrr_c2explorer --cpus=3 --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
#       osrr/robotics-star-lab__c2-explorer:demo
# Options: -e MAP=cubicle_office|octa_maze|open_plan_office  -e DRONES=2|3|4  -e TIMEOUT=300
#          -e TRIALS=2  -e OUT_DIR=/out (with -v <host dir>:/out to keep the logs)
#          -e RENDER=cpu (CPU pcl_render_node, use_gpu:=false; add -e NVIDIA_VISIBLE_DEVICES=void)
# The README trigger (RViz "2D Nav Goal") is replaced by a /move_base_simple/goal message and
# RViz is not started.
FROM osrf/ros:noetic-desktop-full

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive
# The image's apt source snapshots.ros.org/noetic/final now answers 403; all ROS packages needed
# are already in the image, so drop that source and install only Ubuntu packages.
RUN grep -rl snapshots.ros.org /etc/apt/sources.list.d | xargs -r rm -f \
    && apt-get update && apt-get install -y --no-install-recommends \
        git curl cmake build-essential libarmadillo-dev libglfw3-dev libglew-dev \
        python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# NLopt v2.7.1 as required by the README (bspline_opt links /usr/local/lib/libnlopt.so)
RUN git clone --depth 1 -b v2.7.1 https://github.com/stevengj/nlopt.git /tmp/nlopt \
    && cmake -S /tmp/nlopt -B /tmp/nlopt/build -DCMAKE_BUILD_TYPE=Release \
         -DNLOPT_PYTHON=OFF -DNLOPT_OCTAVE=OFF -DNLOPT_MATLAB=OFF -DNLOPT_GUILE=OFF -DNLOPT_SWIG=OFF \
    && make -C /tmp/nlopt/build -j"${JOBS}" install && ldconfig && rm -rf /tmp/nlopt

# LKH-3.0.6 binary at /usr/local/bin/LKH as required by the README (mtsp_node runs it for the
# ACVRP task allocation). The author's server (akira.ruc.dk) does not answer any more; fall back
# to the Internet Archive copy of the same tarball (sha256 a96bb567...bd94).
ARG LKH_URL=http://akira.ruc.dk/~keld/research/LKH-3/LKH-3.0.6.tgz
ARG LKH_MIRROR=https://web.archive.org/web/2023id_/http://akira.ruc.dk/~keld/research/LKH-3/LKH-3.0.6.tgz
ARG LKH_SHA256=a96bb567a4e91b8acb6df9340db02dca07a7c21442708516ef02b7af3025bd94
RUN cd /tmp && (curl -fsSL --max-time 60 -o lkh.tgz "${LKH_URL}" \
        || curl -fsSL --retry 3 --max-time 300 -o lkh.tgz "${LKH_MIRROR}") \
    && echo "${LKH_SHA256}  lkh.tgz" | sha256sum -c - \
    && tar xzf lkh.tgz && make -C LKH-3.0.6 -j"${JOBS}" && cp LKH-3.0.6/LKH /usr/local/bin/LKH \
    && rm -rf /tmp/lkh.tgz /tmp/LKH-3.0.6

COPY src/swarm_exploration /catkin_ws/src/swarm_exploration
COPY src/MARSIM /catkin_ws/src/MARSIM
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws/src && catkin_init_workspace \
    && cd /catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j"${JOBS}" -l"${JOBS}"

# VirtualGL: the MARSIM OpenGL LiDAR renderer (opengl_render_node, the upstream default
# use_gpu:=true) opens a hidden GLFW window with an OpenGL 4.6 core context; under Xvfb, vglrun
# redirects it to the NVIDIA driver through EGL.
ARG VIRTUALGL_VERSION=3.1.1
RUN curl -fsSL -o /tmp/virtualgl.deb \
        https://github.com/VirtualGL/virtualgl/releases/download/${VIRTUALGL_VERSION}/virtualgl_${VIRTUALGL_VERSION}_amd64.deb \
    && apt-get update && apt-get install -y --no-install-recommends xvfb x11-utils /tmp/virtualgl.deb \
    && rm -rf /tmp/virtualgl.deb /var/lib/apt/lists/*

COPY docker /opt/demo
RUN useradd -m -u 1000 demo && chown -R demo:demo /catkin_ws/src/swarm_exploration/utils
ENV ROS_MASTER_URI=http://localhost:11330 ROS_DOMAIN_ID=30 ROSCONSOLE_STDOUT_LINE_BUFFERED=1
USER demo
CMD ["/opt/demo/run_demo.sh"]
