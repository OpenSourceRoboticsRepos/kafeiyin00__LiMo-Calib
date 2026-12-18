# CLAUDE.md

## What this is

LiMo-Calib (IROS 2025): target-free extrinsic calibration between a Livox LiDAR and the motor
that spins it on a quadruped robot (panoramic 3D sensing). The rotating LiDAR's points are
mapped to the body frame as `Rz(motor_angle) * (R_ex * p + t_ex)`; the extrinsic `R_ex, t_ex`
is optimized (Ceres) so that points of the same local plane seen at motor angles that differ
by more than 60 deg agree along the plane normal. ROS 1 Noetic catkin package `motor_lidar_calib`.

## Build

Inside a catkin workspace, the repo must be at `<ws>/src/<name>` (CMakeLists includes
`./../../devel/include`):

    catkin_make -DCMAKE_BUILD_TYPE=Release

Dependencies: ROS Noetic (roscpp, rosbag, pcl_ros, tf, tf_conversions, eigen_conversions,
image_transport), Ceres (1.14 from apt works; the code uses `ceres::LocalParameterization`,
removed in Ceres 2.2), Sophus (header-only, templated API), fmt, pybind11.

## Run (upstream workflow)

1. `roslaunch motor_lidar_calib visualization.launch` — `motor_lidar_calib_node`
   (`src/rot_radar_lidar_node.cpp`) reads the bag in `config/calib.yaml` offline, interpolates
   the motor angle (`/rotorpos`, `std_msgs/String "Position:<deg>,..."`) for each Livox point
   (`/livox/lidar`, `CustomMsg`), publishes the panoramic cloud and writes a text file with
   9 columns: projected xyz, raw xyz, intensity, motor angle (rad), time.
2. `scripts/convertTXT2NP.py` — TXT -> NPZ (hard-coded paths).
3. `scripts/rotorlidar.py` — loads the NPZ, calls the pybind11 module `pyCalib`
   (`devel/lib/pyCalib.so`, `src/pyCalib.cpp`): `ProjectionUsingCalibParam` (writes PCD),
   `Calib(init, data, iters, voxel)` (voxel + radius-search plane fitting, Huber loss) and
   `Calib_reweight(init, data, iters, voxel)` (kNN planes, planarity / condition filters,
   normal binning). Params `[yaw, pitch, roll, x, y, z, dt]`, initial `[0, -60deg, 0, 0, 0, 0, 0]`.

`src/calibration_node.cpp` is an older variant of the extraction node (`calibration.launch`).

## Architecture notes

- Rotation is updated only in roll/pitch (`RollPitchSO3Parameterization`); translation is a
  free 3-vector (the XY parameterization is defined but unused), so z is a gauge direction.
- `dt` is a parameter block but does not enter the residual (zero gradient, stays 0).
- In `Calib_reweight` the normal binning/sampling only records normals for the optional
  `normal_vectors_{before,after}.txt` dumps; it does not select correspondences. The dumps
  are flushed only when voxel index `j % 1000 == 0` passes the planarity test, so they may
  not be written.
- `saveLiDARRotorFile` writes only the scans still queued after `SpinOffline` (on the sample
  bag: the last ~7.6 s, 1.3 M points), which is what the calibration uses.

## Docker

    docker/fetch_data.sh <data>                       # 445 MB sample bag -> <data>/a.bag
    docker build -t osrr/kafeiyin00__limo-calib:demo .
    docker run --rm -v <data>:/data:ro -v <out>:/out -e DEMO_OUT=/out osrr/kafeiyin00__limo-calib:demo

- `Dockerfile`: `ros:noetic-perception-focal` + apt Ceres 1.14/fmt/pybind11 + Sophus 1.22.10
  from source; workspace `/catkin_ws`, non-root user `limo`.
- `docker/demo/run_demo.bash`: `extract.launch` (headless `visualization.launch` with bag/output
  arguments) then `calib_demo.py`.
- `docker/demo/calib_demo.py`: convertTXT2NP + rotorlidar.py steps with output paths, reuses
  rotorlidar.py via `runpy`, adds a per-voxel plane-fit MSE check and prints
  `[demo] RESULT: PASS|FAIL`. Env: `DEMO_BAG`, `DEMO_ROWS` (default 500000), `DEMO_OUT`.
- CPU only; no GPU code.
