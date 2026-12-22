# CLAUDE.md

## What this is

Slip Detection (DOB): right-invariant EKF with a disturbance observer for a Husky robot (Yu et al., "Fully
Proprioceptive Slip-Velocity-Aware State Estimation for Mobile Robots via Invariant Kalman Filtering and Disturbance
Observer", IROS 2023, arXiv 2209.15140). It estimates orientation, velocity, position and slip velocity from an IMU
and wheel encoders, and flags slip with a chi-square test. ROS 1 package `husky_inekf`, C++17.

## Layout

- `src/core/InEKF.cpp` - filter: `Propagate` (slip velocity decays with `decaying_rate`), `CorrectVelocity`.
- `src/estimator/body_estimator.cpp` - bias and state initialisation, IMU and velocity updates.
- `src/system/husky_system.cpp` - `step()` loop, adaptive covariance (Eq. 16), `slipEstimator` (Eq. 15), text logs.
- `src/communication/` - subscribers, pose/path publishers. `src/husky_estimator.cpp` - main node.
- `config/` - `settings.yaml`, `noise.yaml` (Table I), `prior.yaml`. `launch/husky_estimator.launch`.
- `matlab/` - plotting scripts with the authors' local paths; the hand-made slip labels are in `soap_theo.m`,
  `plot_data.m` (soap) and `mars_tingjun.m` (sand). `build/` is a committed build tree with a `CATKIN_IGNORE`.

## Build / run (upstream)

`catkin_make`, then `roslaunch husky_inekf husky_estimator.launch` and `rosbag play` with `/gx5_1/imu/data`
(sensor_msgs/Imu) and `/joint_states` (sensor_msgs/JointState).

Notes: `settings.yaml` sets `enable_cov_adaptation`, but the code reads `/settings/enable_body_vel_est`; without that key
`wheel_vel_cov_adapt_` is used uninitialised. The code also reads `settings/rotation_imu_body`, not `rotation_body_imu`.

## Docker (replication)

- `Dockerfile` - Noetic, builds the unmodified package plus `docker/replay` with `catkin_make -j3`. CPU only.
- `docker/fetch_inputs.sh` - filter inputs of the paper's two sequences, from commit 139f1c1 of the git history (the
  README's rosbag folders are empty), and the authors' own logs.
- `docker/make_bag.py` - text inputs to a rosbag; `docker/params.sh` - upstream config plus overrides.
- `docker/run_demo.sh` (default) - both sequences through the node with `rosbag play`; `docker/evaluate.py` - Table III.
- `docker/variants.sh` - deterministic replays (`docker/replay/offline_replay.cpp`), no-DOB baseline, authors' logs, and
  `docker/figure_check.py`: approximate Tables II and IV against curves digitised from the figures.

```bash
docker build -t slip_detection_dob .
docker run --rm slip_detection_dob
docker run --rm slip_detection_dob docker/variants.sh
```
