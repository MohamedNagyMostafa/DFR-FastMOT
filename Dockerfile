# DFR-FastMOT (ICRA 2023) -- headless replication image, CPU only.
#
# Build:   docker build -t osrr/mohamednagymostafa__dfr-fastmot:demo .
# Run:     docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/mohamednagymostafa__dfr-fastmot:demo
#
# The default command builds nothing at run time: it runs the upstream unit test
# (test/KF_test.cpp -> TestTracker3D) and then docker/run_demo.sh, which tracks
# all 21 KITTI training sequences from the pretrained detections bundled in
# src/advanced_detection/det_2d and det_3d (no KITTI images/point clouds needed)
# and compares the KITTI-format outputs with the ones shipped in src/tracking.
# Upstream targets Tracking_3D (needs the KITTI dataset, YOLOv3 weights and a
# display) and TestTracker3D are compiled with the upstream CMakeLists.txt.
#
# Options:  -e DFR_SEQS="0002 0006"   track a subset of sequences
#           -v <out>:/home/demo/tracking   keep the tracking outputs

FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libopencv-dev libpcl-dev libeigen3-dev python3 \
    && rm -rf /var/lib/apt/lists/*

COPY . /dfr
WORKDIR /dfr

# Upstream CMake project (Tracking_3D + TestTracker3D) and the headless driver.
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build -j3 \
    && cmake -S docker -B build-headless -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build-headless -j3 \
    && cp build-headless/dfr_headless build/

# src/util.cpp reads detections and writes results at the authors' absolute
# paths; map them with symlinks instead of patching upstream code.
RUN useradd -m demo \
    && mkdir -p "/home/mohamed/Desktop/Thesis Project/3D-MOT-FeatureBased/src" \
                "/media/nagy/New Volume/Ubuntu/Desktop/Thesis Project/3D-MOT-FeatureBased/src" \
    && ln -s /dfr/src/advanced_detection "/home/mohamed/Desktop/Thesis Project/3D-MOT-FeatureBased/src/advanced_detection" \
    && ln -s /home/demo/tracking "/media/nagy/New Volume/Ubuntu/Desktop/Thesis Project/3D-MOT-FeatureBased/src/tracking" \
    && mkdir -p /home/demo/tracking && chown demo:demo /home/demo/tracking

USER demo
CMD ["/dfr/docker/run_demo.sh"]
