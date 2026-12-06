# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Joint-VO-SF (Jaimez, Kerl, Gonzalez-Jimenez, Cremers, ICRA 2017): joint visual odometry and piecewise-rigid scene flow
from RGB-D pairs. The scene is split into 24 geometric clusters (K-means on 3D coords), camera motion is estimated
with a robust (Cauchy) dense photometric+geometric solver, clusters are segmented static/dynamic (continuous b in [0,1]),
odometry is re-solved on the static part and each dynamic cluster gets its own rigid motion -> dense scene flow.
QVGA (240x320) solver, coarse-to-fine pyramid, CPU only (TBB/OpenMP-style parallel structs, AVX).

## Architecture

- `joint_vo_sf.h` - class `VO_SF` (everything: pyramids, solver, clustering, segmentation, 3D scene, I/O).
  It owns an MRPT `CDisplayWindow3D window` member, so constructing `VO_SF` needs an X display (use Xvfb headless).
- `solver.cpp` - ctor (fov 62.5x48.5 deg, ctf levels, solver params), image loading (`loadImagePairFromFiles`,
  `loadImageFromSequence`, `saveFlowAndSegmToFile`), pyramid, warping, `run_VO_SF()` main loop, pose update.
- `kmeans.cpp` (clustering), `segmentation_background.cpp` (static/dynamic), `normal_equation.cpp` + `dvo/` (SSE normal equations, from DVO),
  `visualization.cpp` (MRPT 3D scenes, `createImagesOfSegmentations` -> `labels_image`, `backg_image`: red = moving, blue = static).
- `datasets.cpp` - reads TUM sequences as MRPT `.rawlog` (+ groundtruth.txt), flips images in both axes, writes TUM trajectory.
- `camera.cpp` - OpenNI2 live camera.
- Mains (all GUI, keyboard-driven, paths hard-coded): `VO-SF-Camera`, `VO-SF-Datasets`, `VO-SF-ImagePair`, `VO-SF-ImageSeq`.
- Internal image convention: row 0 = bottom of the image (vertically flipped); MRPT camera frame (x fwd, y left, z up).
  `datasets.cpp` additionally flips columns; `loadImagePairFromFiles`/`loadImageFromSequence` do not (mirrored scene, harmless for scene flow).
- `data/<name>/{color,depth}{0,1}.png` - 6 bundled RGB-D pairs (depth scaled by 5000).

## Build (native)

Deps: MRPT 1.x (base gui opengl obs; >= 1.5 for `flipHorizontal`), OpenCV 2/3, OpenNI2, TBB. `mkdir build && cd build && cmake .. && make`.
Does not build against MRPT 2.x (`mrpt/utils.h`, `CObservationPtr`, ...).

## Docker (replication)

Files added for the replication: `Dockerfile`, `docker/` (`CMakeLists.txt` wrapper building the untouched upstream
project plus two headless drivers, `viz_helpers.h`, `vo_sf_imagepair_headless.cpp`, `vo_sf_tum.cpp`, `run_demo.sh`,
`tum_tools/` = TUM benchmark `evaluate_ate.py`/`evaluate_rpe.py`/`associate.py` (python2)).
Base `ubuntu:18.04` (apt MRPT 1.5.5, OpenCV 3.2).

```bash
docker build --progress=plain -t osrr/marianojt88__joint-vo-sf:demo .
# bundled image pairs -> /out/pairs/<name>/{ClusterFlow.xml, Segmentation_*.png, sceneflow_panel.png}
docker run --rm --name osrr_jvosf -v $PWD/out:/out osrr/marianojt88__joint-vo-sf:demo
# + TUM sequence (downloaded into /data/tum if missing) -> trajectory, ATE, RPE per second, scene-flow PNG
docker run --rm --name osrr_jvosf -v /path/tum:/data/tum -v $PWD/out:/out \
  osrr/marianojt88__joint-vo-sf:demo /opt/jvosf/docker/run_demo.sh --tum rgbd_dataset_freiburg3_walking_xyz
```
`VO-SF-TUM <seq_dir> <out.txt> [max_frames] [viz_frame] [viz_png]` reads the plain TUM folder layout (no rawlog needed),
mimics `Datasets::loadFrameAndPoseFromDataset`, initializes with the ground-truth pose, writes `timestamp tx ty tz qx qy qz qw`.
Ends with `[demo] RESULT: PASS|FAIL`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/marianojt88__joint-vo-sf:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/marianojt88__joint-vo-sf:demo osrr/marianojt88__joint-vo-sf:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
