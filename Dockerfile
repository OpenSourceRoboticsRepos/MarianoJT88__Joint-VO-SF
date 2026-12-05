# Joint-VO-SF (Jaimez et al., ICRA 2017) - headless replication image.
#
# Ubuntu 18.04 ships MRPT 1.5.5 (the version the README asks for), OpenCV 3.2,
# OpenNI2 and TBB, so everything comes from apt. The upstream sources are built
# untouched (library + the 4 GUI executables); docker/ adds two headless drivers:
#   VO-SF-ImagePair-Headless <dir/>        bundled image pairs -> scene flow, segmentation, PNG viz
#   VO-SF-TUM <tum_seq_dir> <out.txt> [N]  TUM RGB-D sequence (png folders) -> trajectory file
# The VO_SF class owns an MRPT CDisplayWindow3D, so a display is still needed:
# run_demo.sh starts Xvfb.
#
# Build:
#   docker build --progress=plain -t osrr/marianojt88__joint-vo-sf:demo .
# Run (bundled image pairs only):
#   docker run --rm --name osrr_jvosf osrr/marianojt88__joint-vo-sf:demo
# Run (plus TUM fr3/walking_xyz odometry + ATE/RPE; dataset downloaded if not mounted, ~530 MB):
#   docker run --rm --name osrr_jvosf -v /path/to/tum:/data/tum -v $PWD/out:/out \
#       osrr/marianojt88__joint-vo-sf:demo /opt/jvosf/docker/run_demo.sh --tum
FROM ubuntu:18.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake pkg-config libmrpt-dev libopencv-dev libopenni2-dev libtbb-dev \
      xvfb xauth libgl1-mesa-dri python python-numpy python-matplotlib python-h5py \
      curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*
COPY . /opt/jvosf
WORKDIR /opt/jvosf
RUN mkdir build && cd build && cmake ../docker -DCMAKE_BUILD_TYPE=Release && make -j$(nproc) && ls
ENV PATH=/opt/jvosf/build:$PATH
CMD ["/opt/jvosf/docker/run_demo.sh"]
