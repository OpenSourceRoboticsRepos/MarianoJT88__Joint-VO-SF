---
venue: ICRA
year: 2017
repo: MarianoJT88__Joint-VO-SF
url: https://github.com/MarianoJT88/Joint-VO-SF
commit: 40f3265
paper: Fast odometry and scene flow from RGB-D cameras based on geometric clustering
languages: C++
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/CMakeLists.txt, docker/viz_helpers.h, docker/vo_sf_imagepair_headless.cpp, docker/vo_sf_tum.cpp, docker/run_demo.sh, docker/tum_tools/{evaluate_ate.py,evaluate_rpe.py,associate.py}
base_image: ubuntu:18.04
gpu_required: "no"
data: bundled (6 RGB-D pairs in data/); downloaded TUM RGB-D fr3/walking_xyz (530 MB), fr3/walking_static, fr1/desk (each < 600 MB)
demo: headless scene flow + static/dynamic segmentation on the 6 bundled pairs (PNG panels, ClusterFlow.xml); with --tum, odometry on a TUM sequence evaluated with the TUM ATE / RPE(1 s) tools
run_command: docker build --progress=plain -t osrr/marianojt88__joint-vo-sf:demo . && docker run --rm --name osrr_jvosf -v $PWD/tum:/data/tum -v $PWD/out:/out osrr/marianojt88__joint-vo-sf:demo /opt/jvosf/docker/run_demo.sh --tum rgbd_dataset_freiburg3_walking_xyz
result: success
result_detail: "6/6 bundled pairs segmented (scene flow saved); TUM RPE/s trans/rot vs paper Table II: fr3/walk_xyz 27.95 cm/s 5.20 deg/s (paper 30.4, 5.69), fr3/walk_static 9.29, 1.57 (11.1, 1.83), fr1/desk 3.80, 1.78 (3.79, 1.88); walk_xyz ATE 0.879 m; ~21-30 ms/frame"
fixes: MRPT 1.5 via Ubuntu 18.04 apt; wrapper CMake (cmake 3.10, no -S/-B; re-find MRPT/OpenCV for include dirs); headless drivers replacing GUI/keyboard mains with hard-coded paths; TUM runner reading plain TUM png folders instead of MRPT .rawlog (rawlog download page needed by the upstream runner); Xvfb for the CDisplayWindow3D member of VO_SF; TUM eval scripts from a GitHub mirror (svncvpr.in.tum.de dead)
image_size: 1.15 GB
build_minutes: 3
work_minutes: 60
date: "2026-12-05"
---

## Summary

Joint-VO-SF builds unmodified against MRPT 1.5.5 / OpenCV 3.2 on Ubuntu 18.04. Two headless drivers (in `docker/`) replace the interactive GUI mains. The bundled image pairs produce sensible scene flow and static/dynamic segmentations. The TUM runner reproduces the paper's Table II odometry numbers closely: for fr3/walking_xyz, the RPE per second is 27.95 cm/s and 5.20 deg/s, against 30.4 cm/s and 5.69 deg/s in the paper. The two other sequences tested (fr3/walking_static and fr1/desk) also match within about 20%. The method is CPU only and runs at about 21-30 ms per frame (QVGA).

## Repository

- Single CMake project: `vo_sf_lib` (solver, K-means clustering, static/dynamic segmentation, MRPT visualization, OpenNI2 camera, rawlog dataset reader) plus 4 GUI executables (Camera, Datasets, ImagePair, ImageSeq). All 4 are keyboard-driven in an MRPT 3D window, with input paths hard-coded in `main()`.
- Dependencies: MRPT 1.x (base gui opengl obs), OpenCV, OpenNI2, TBB. No upstream Docker files.
- `data/`: 6 RGB-D pairs (cleaning whiteboard, opening door, person standing, robot, two people moving, two people walking).
- The dataset runner expects MRPT `.rawlog` conversions of the TUM sequences.

## Steps

1. Read the README and sources. `VO_SF` has a `mrpt::gui::CDisplayWindow3D window` member, so any use needs an X display; I used Xvfb.
2. Dockerfile: `ubuntu:18.04` with apt `libmrpt-dev` (1.5.5), `libopencv-dev` (3.2), `libopenni2-dev`, `libtbb-dev`, Xvfb, and python2 with numpy/matplotlib/h5py for the TUM tools.
3. `docker/CMakeLists.txt` wraps the untouched upstream `CMakeLists.txt` (`add_subdirectory(..)`) and adds two drivers.
   - Error: `cmake -S/-B` is not supported by CMake 3.10. Fix: `mkdir build && cd build && cmake ../docker`.
   - Error: `fatal error: mrpt/system.h: No such file or directory` for my targets, because the include dirs are directory-scoped. Fix: `find_package(MRPT ...)` and `find_package(OpenCV)` again in the wrapper.
   - The upstream library and the 4 GUI apps also build.
4. `VO-SF-ImagePair-Headless <dir> <out>` runs the same code path as `main_vo_sf_imagepair.cpp`, without the 3D scene and `getch`. It calls the upstream `saveFlowAndSegmToFile` (ClusterFlow.xml, Segmentation_backg_color.png, Segmentation_kmeans.png). It also writes a 2x2 PNG panel (intensity | static-blue/moving-red | clusters | scene-flow magnitude) and prints stats.
5. `VO-SF-TUM <seq_dir> <out.txt>` reads the plain TUM folder (rgb.txt/depth.txt association < 20 ms, groundtruth.txt). Instead of the MRPT rawlog, it feeds frames exactly as `Datasets::loadFrameAndPoseFromDataset` does: every 2nd pixel, flip in both axes, depth/5000 m, cut at 6 m. It initializes the pose with the ground truth and writes `t x y z qx qy qz qw` in the TUM frame (cam_pose composed with the inverse of the upstream axis transform). It also writes the trajectory with the verbatim upstream `writeTrajectoryFile` quaternion convention (`*.upstream_format.txt`). The ATE is identical for both files.
6. TUM `evaluate_ate.py` / `evaluate_rpe.py` / `associate.py`: the original svncvpr.in.tum.de URL returns 404. I took them from the GitHub mirror jbriales/rgbd_benchmark_tools; this copy imports h5py, so python-h5py is installed. RPE is run with `--fixed_delta --delta 1 --delta_unit s`, which is the paper's metric ("RMS translational and rotational drifts per second").
7. I took the paper's Table II from the TUM CVG PDF and ran the 3 sequences it shares with my selection.

## Result

Bundled pairs (`docker run --rm osrr/marianojt88__joint-vo-sf:demo`):
```
=== image pair: two people moving
[pair] odometry twist (vx vy vz wx wy wz) = 0.0011 -0.0057 0.0024 0.0007 -0.0019 -0.0041
[pair] clusters: 15 static, 9 dynamic; valid px 67622; moving-pixel fraction 0.339; mean |SF| 0.0190 m; max |SF| 0.1188 m
[pair] OK
... (6/6 OK)
[demo] RESULT: PASS
```
In the panels, both people are segmented red (moving) and the background is blue; the scene-flow magnitude is concentrated on the walking person.

TUM (run_demo.sh --tum <seq>):
```
##### rgbd_dataset_freiburg3_walking_xyz
[tum] 827 associated frames, 2884 gt poses
[tum] processed 827 frames, mean solver time 21.2 ms/frame
[tum] ATE rmse (m): 0.878545
compared_pose_pairs 797 pairs
translational_error.rmse 0.279539 m
rotational_error.rmse 5.200619 deg
[demo] RESULT: PASS
```

| Sequence | RPE trans (cm/s) ours | paper | RPE rot (deg/s) ours | paper | ATE rmse (m) |
|---|---|---|---|---|---|
| fr3/walking_xyz | 27.95 | 30.4 | 5.20 | 5.69 | 0.879 |
| fr3/walking_static | 9.29 | 11.1 | 1.57 | 1.83 | 0.335 |
| fr1/desk | 3.80 | 3.79 | 1.78 | 1.88 | 0.063 |

The ATE of 0.879 m on walking_xyz is also consistent with the 0.874 m reported for VO-SF in later work (StaticFusion), quoted from memory and not re-checked. The paper reports 80 ms/frame on a 2014 laptop; here it is 21-30 ms/frame.

Outputs: `/data/ecervera/replication_scratch/MarianoJT88__Joint-VO-SF/out/pairs/*/sceneflow_panel.png` and `out/tum/*_{jvosf.txt,rpe.txt,ate.png,sceneflow.png,run.log}`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/MarianoJT88__Joint-VO-SF.git
cd MarianoJT88__Joint-VO-SF
docker build --progress=plain -t osrr/marianojt88__joint-vo-sf:demo .
docker run --rm --name osrr_jvosf -v $PWD/out:/out osrr/marianojt88__joint-vo-sf:demo                 # bundled pairs
docker run --rm --name osrr_jvosf -v /path/tum:/data/tum -v $PWD/out:/out osrr/marianojt88__joint-vo-sf:demo \
    /opt/jvosf/docker/run_demo.sh --tum rgbd_dataset_freiburg3_walking_xyz                         # downloads if missing
# env: MAX_FRAMES=N (0 = all), VIZ_FRAME=k (frame whose scene-flow panel is saved)
```
Build log: `/data/ecervera/replication_scratch/MarianoJT88__Joint-VO-SF/build.log`; TUM runs: `tum_runs.log` in the same folder.

## Limitations / notes

- The upstream GUI executables (`VO-SF-*`) are built but not run: they need keyboard interaction and hard-coded paths. The upstream `Datasets` rawlog reader was replaced by an equivalent png-folder reader, so the MRPT rawlog download page is not needed. Live-camera mode (OpenNI2) was not tested.
- The trajectories are initialized with the ground-truth pose, as upstream does. Scene flow is reported in meters in the world frame: static regions get 0 flow (e.g. walking_xyz frames 150 and 300 have no person in view, so the moving fraction is 0).
- `loadImagePairFromFiles` / `loadImageFromSequence` flip only vertically, whereas `datasets.cpp` also flips columns. The image-pair path therefore works on a mirrored scene, which is harmless for scene flow.
- CPU only; no GPU path exists. Compiled with `-mavx`, so the host needs AVX.
- Containers ran as root, so the downloaded TUM folders in the scratch dir are root-owned.
