# VOOM (ICRA 2024) and the ORB-SLAM2 baseline, headless, CPU only.
#
#   docker build -t voom:demo .
#   docker/fetch_data.sh <data>            # TUM RGB-D + LM-Data, 9.3 GB (or: docker/fetch_data.sh <data> fr3_office)
#   docker run --rm --init -v <data>:/data:ro voom:demo          # one VOOM run on fr3_office
#   docker/run_all.sh <data> <out>         # 7 sequences x 3 methods x 5 runs, then the table
#
# The code is compiled with -march=native, as upstream does: build on the machine that runs it.
FROM ubuntu:18.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake curl ca-certificates libopencv-dev libeigen3-dev libdlib-dev libopenblas-dev liblapack-dev \
      libprotobuf-dev protobuf-compiler libglew-dev libgl1-mesa-dev libx11-dev python3 python3-numpy \
 && rm -rf /var/lib/apt/lists/*
ARG JOBS=2

RUN mkdir -p /tmp/pangolin && cd /tmp/pangolin \
 && curl -fsSL --retry 5 https://codeload.github.com/stevenlovegrove/Pangolin/tar.gz/refs/tags/v0.6 | tar xz --strip-components=1 \
 && cmake -H. -Bbuild -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_PANGOLIN_PYTHON=OFF \
 && make -C build -j${JOBS} install && ldconfig && rm -rf /tmp/pangolin

# Baseline: ORB-SLAM2 from its own repository
RUN mkdir -p /opt/orbslam2 && cd /opt/orbslam2 \
 && curl -fsSL --retry 5 https://codeload.github.com/raulmur/ORB_SLAM2/tar.gz/f2e6f51cdc8d067655d90a78c06261378e07e8f3 \
    | tar xz --strip-components=1 --exclude='*/Vocabulary/*'
COPY docker/patch_orbslam2.sh /opt/docker/
RUN bash /opt/docker/patch_orbslam2.sh /opt/orbslam2 && cd /opt/orbslam2 \
 && for d in Thirdparty/DBoW2 Thirdparty/g2o .; do \
      cmake -H$d -B$d/build -DCMAKE_BUILD_TYPE=Release || exit 1; \
      if [ $d = . ]; then make -C build -j${JOBS} rgbd_tum || exit 1; else make -C $d/build -j${JOBS} || exit 1; fi; done

COPY CMakeLists.txt /opt/voom/
COPY Cameras /opt/voom/Cameras
COPY Data /opt/voom/Data
COPY Examples /opt/voom/Examples
COPY Thirdparty /opt/voom/Thirdparty
COPY Vocabulary /opt/voom/Vocabulary
COPY include /opt/voom/include
COPY src /opt/voom/src
COPY docker/patch_voom.sh /opt/docker/
# the dlib CMake target links sqlite3, which libdlib-dev does not pull in
RUN apt-get update && apt-get install -y --no-install-recommends libsqlite3-dev && rm -rf /var/lib/apt/lists/*
# dlib 19.10 has one dynamic exception specification, which C++17 forbids
RUN sed -i -E '1608s/throw *\([^)]*\)//' /usr/include/dlib/matrix/matrix.h
RUN bash /opt/docker/patch_voom.sh /opt/voom && cd /opt/voom \
 && (cd Thirdparty/Osmap && sh build.sh) && tar -xf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary \
 && for d in Thirdparty/DBoW2 Thirdparty/g2o .; do \
      cmake -H$d -B$d/build -DCMAKE_BUILD_TYPE=Release && make -C $d/build -j${JOBS} || exit 1; done \
 && chmod -R a+rX /opt && useradd -m voom
COPY docker/run_one.sh docker/ate.py /opt/docker/
USER voom
WORKDIR /home/voom
CMD ["bash", "/opt/docker/run_one.sh", "voom", "fr3_office"]
