# CLAUDE.md

## What this is

CameraLidarCalibrator: code for M. Nowicki, "Spatiotemporal Calibration of Camera and 3D Laser Scanner",
IEEE RA-L 5(4), 2020 (doi 10.1109/LRA.2020.3014639, arXiv 2006.16081). It estimates the 6-DoF
LiDAR-in-camera transform **and** the camera-LiDAR time offset from a moving chessboard (5x8 inner
corners, 10 cm squares): camera chessboard plane detections are interpolated in time with a cumulative
B-spline on SE(3), each LiDAR point gets its own timestamp (estimated from the beam rotation of a
VLP-16 or SICK MRS6124), and point-to-plane residuals are minimised in g2o over (T, dt).

The README says the refactor is unfinished: automatic LiDAR chessboard detection is experimental; the
supported paths are manual marking of 4 corners on a depth image (OpenCV GUI) or reading stored markings.

## Build (upstream way)

ROS 1 Melodic, catkin package `camera_lidar_calibrator`.
1. `bash buildThirdparty.sh` - builds the bundled g2o in `EXTERNAL/g2o` (libs land in `EXTERNAL/g2o/lib`,
   which `CMakeLists.txt` links by absolute path).
2. `catkin build --cmake-args -DCMAKE_BUILD_TYPE=Release` - builds `libcamera_lidar_calibrator.so`
   (into `<pkg>/lib`), `camera_lidar_calibrator_node` (rosbag) and `camera_lidar_calibrator_sim`.

## Run

- `bash prepareExemplaryData.sh` downloads `stereo_velo.zip` (~494 MB) into `exemplaryData/`.
- `roslaunch camera_lidar_calibrator run_rosbag_velo.launch`: VLP-16 + left stereo camera. Paths in the
  launch file are relative to the package directory (`ros::package::getPath`). With
  `read_chessboards_from_file` / `read_countours_from_file` = true it is fully headless; setting
  `read_countours_from_file=false` opens an OpenCV window for manual corner marking.
- `roslaunch camera_lidar_calibrator run_sim.launch` (the README misspells it `run_sin.launch`):
  synthetic run with known ground truth; prints metric / rotation / time errors.
- Outputs: `<pkg>/log/result0.txt` (time shift, 4x4 laser-in-camera, rmse/good/total edges),
  `log/chessboards.txt`, `log/convex.txt`, speeds; the simulation writes under
  `log/<pkg path>/sim/` relative to the current directory.

## Architecture

- `src/CameraLaserCalibration.cpp` - main pipeline `calibrate()`: camera detections, LiDAR range-image
  construction with per-point relative time, contour reading/marking, point selection, plane fit,
  initial guess per sensor type, optimisation, result files.
- `src/Optimization.cpp` - g2o problem: `VertexOne` (time), SE3 vertex, `EdgeSE3Time` point-to-plane
  edges with B-spline interpolated chessboard planes (`src/utils/BSpline.cpp`), Huber kernel, outlier
  rejection loop.
- `src/detections/CameraDetection.cpp` - OpenCV chessboard detection + solvePnP -> plane equations;
  read/write of stored detections. `LaserDetection.cpp` - experimental automatic LiDAR detection.
- `src/local_g2o/` - custom g2o vertices/edges, minimal plane representation.
- `examples/rosbag`, `examples/simulation` - the two executables.

## Docker (replication)

- `Dockerfile` (root): `ros:melodic-perception-bionic`, builds g2o with `-j3`, the catkin package, and
  bakes in the exemplary data at `/opt/exemplaryData` (symlinked to `<pkg>/exemplaryData`).
- `docker/run_demo.sh [all|real|sim]` (default CMD `all`): headless real-data calibration (left camera,
  stored detections) + simulation; prints `[demo] RESULT: PASS|FAIL`. `docker/check_real.py` parses
  `result_*.txt` and compares the time offset with the paper (3.99 ms).
- ROS master runs on port `11300+ROS_DOMAIN_ID`.

```
docker build --progress=plain -t osrr/lrmput__cameralidarcalibrator:demo .
docker run --rm --cpus=3 --name osrr_clc -e ROS_DOMAIN_ID=284 osrr/lrmput__cameralidarcalibrator:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/lrmput__cameralidarcalibrator:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/lrmput__cameralidarcalibrator:demo osrr/lrmput__cameralidarcalibrator:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
