# NDD: A 3D Point Cloud Descriptor Based on Normal Distribution for Loop Closure Detection (IROS 2022)
# MATLAB reference implementation run with GNU Octave (no MATLAB licence needed). The few MATLAB
# toolbox functions the code uses (pointCloud, pcdownsample 'gridAverage', pca, mean2) are provided
# by small Octave stand-ins in docker/octave_shims/. CPU only; the bundled KITTI 08 scans are used.
#
# Build:   docker build -t ndd .
# Run the demo (NDD_demo.m on KITTI 08 scans 1684 / 209, non-loop KITTI 00 control scans and a
# rotation check; prints [demo] RESULT: PASS|FAIL):
#          docker run --rm ndd
# Keep the descriptor image:
#          docker run --rm -v "$PWD/out:/out" -e NDD_OUT=/out ndd
# Interactive Octave session with the shims on the path:
#          docker run --rm -it ndd octave --no-gui --eval "addpath('docker/octave_shims','-end'); addpath(genpath('src'))" --persist

FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        octave gnuplot-nox fonts-freefont-otf \
    && rm -rf /var/lib/apt/lists/*

# Non-loop control scans for the demo: six KITTI 00 scans bundled with Patchwork++ (pinned commit),
# ~2 MB each. The demo compares them with the bundled KITTI 08 loop pair.
ARG NEG_URL=https://raw.githubusercontent.com/url-kaist/patchwork-plusplus/3e6903a1d5537a4cc2ace897b0bbb98a92d6014c/data
ADD ${NEG_URL}/000000.bin ${NEG_URL}/000001.bin ${NEG_URL}/000002.bin \
    ${NEG_URL}/000003.bin ${NEG_URL}/000004.bin ${NEG_URL}/000005.bin /opt/ndd_negatives/
RUN chmod 644 /opt/ndd_negatives/*.bin

RUN useradd -m -u 1000 ndd
WORKDIR /ndd
COPY --chown=ndd:ndd . /ndd

USER ndd
CMD ["octave", "--no-gui", "--no-window-system", "--quiet", "docker/run_demo.m"]
