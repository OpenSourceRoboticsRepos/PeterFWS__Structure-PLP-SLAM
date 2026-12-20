# CLAUDE.md

## What this is

Structure PLP-SLAM (Shu et al., ICRA 2023): a sparse feature-based visual SLAM system built on an
early-2021 OpenVSLAM. It adds line segments (LSD + LBD, Plücker / orthonormal representation in the
bundle adjustment, line-aware loop closing) and planes (fitted with Graph-Cut RANSAC to map points
inside CNN instance-segmentation masks from PlaneRecNet) to ORB points. Monocular, RGB-D and stereo
cameras; TUM RGB-D, ICL-NUIM, EuRoC MAV and KITTI examples; map-based re-localization with points
and lines.

## Build

Dependencies: Eigen 3, yaml-cpp, OpenCV (3.4.16 tested upstream, 4.x accepted by CMake), g2o
(with CSparse), DBoW2 (OpenVSLAM fork, `loadFromBinaryFile`), optional Pangolin for the viewer.
The LBD line descriptor is bundled in `src/PLPSLAM/feature/line_descriptor`.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DUSE_PANGOLIN_VIEWER=OFF \
      -DUSE_SOCKET_PUBLISHER=OFF -DBOW_FRAMEWORK=DBoW2 -DBUILD_TESTS=OFF
cmake --build build -j3
```

## Run

Executables in `build/` (see `example/CMakeLists.txt`):

- `run_tum_rgbd_slam`, `run_euroc_slam`, `run_kitti_slam`: points only (OpenVSLAM baseline)
- `run_tum_rgbd_slam_with_line`, `run_euroc_slam_with_line`, `run_kitti_slam_with_line`: point + line
- `run_slam_planeSeg`, `run_euroc_slam_planeSeg`, `run_image_slam_planeSeg`: point + line + plane;
  need `mask/` + `mask.txt` (TUM/ICL) or `cam0/seg/` (EuRoC) from the authors' OneDrive share
- `run_image_localization_point_line`: re-localization against a saved `--map-db`

Common flags: `-v orb_vocab/orb_vocab.dbow2 -d <sequence> -c example/<dataset>/<cfg>.yaml
--no-sleep --auto-term --eval-log`. With `--eval-log` the run writes `frame_trajectory.txt`,
`keyframe_trajectory.txt` (TUM format) and `track_times.txt` into the current directory.
Mono or RGB-D is chosen by `Camera.setup` in the YAML.

The plane mode reads `./src/PLPSLAM/planar_mapping_parameters.yaml` relative to the working
directory (hard-coded in `system.h`, `planar_mapping_module.h`, `pangolin_viewer/viewer.h`); run from
the repo root or symlink `src/PLPSLAM` into the working directory.

## Architecture

- `src/PLPSLAM/system.cc`: entry, threads for tracking, mapping, global optimization, planar mapping
- `tracking_module.cc`, `mapping_module.cc`, `global_optimization_module.cc`: OpenVSLAM modules
  extended with lines (`data/landmark_line.*`, `feature/line_extractor.*`, `optimize/` line edges)
- `planar_mapping_module.cc`: plane fitting / merging / refinement (`solve/` holds Graph-Cut RANSAC)
- `example/util/`: dataset readers (TUM rgb.txt/depth.txt, EuRoC, KITTI, mask lists)

## Docker

`Dockerfile` (Ubuntu 24.04, no viewer; Eigen 3.4.1 and OpenCV 3.4.16 from source, the versions
the README names; g2o pinned to the 2026-07-12 commit the README names; DBoW2 from
shinsumicco/DBoW2; bundled spdlog compiled against the system fmt 9; evo in a venv).
Do not use Ubuntu's Eigen 3.4.0: with the upstream `-ffast-math` it turns
`Quaterniond(identity)` into (0,0,0,0.707) and the trajectories and ATE are corrupted. `docker/run_demo.sh` runs point+line SLAM (mono and
RGB-D, 2 runs each) on TUM fr3_structure_texture_far, computes the keyframe ATE RMSE with evo and
prints `[demo] RESULT: PASS|FAIL` against 2x the paper's Table II / Table IV values.

```
docker build --progress=plain -t osrr/peterfws__structure-plp-slam:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data \
    osrr/peterfws__structure-plp-slam:demo
```
