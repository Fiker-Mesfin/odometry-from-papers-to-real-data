# Odometry from Papers to Real Data

**Course:** Introduction to Robotics and Intelligent Systems  
**Program:** BSc Software Engineering  
**Assignment:** Odometry from Papers to Real Data  
**Combination:** 8 — GenZ-ICP and Point-LIO and Part 6 Additional analysis
**Academic Year:** 2026

---

## 1. Project Overview

This project studies and compares two LiDAR odometry methods:

- **GenZ-ICP:** Adaptive point-to-plane and point-to-point ICP odometry (LiDAR-only).
- **Point-LIO:** Point-wise LiDAR-Inertial Odometry, a tightly coupled LiDAR-IMU method.

The practical experiment replicates GenZ-ICP using the SubT-MRS Hawkins Long Corridor RC2 dataset. Its estimated trajectory is evaluated against the provided ground truth using Absolute Trajectory Error (ATE) and Relative Pose Error (RPE).

An additional sensitivity experiment investigates the effect of changing the GenZ-ICP voxel size from 0.25 m to 0.50 m.

**Scope clarification:** GenZ-ICP is the method experimentally replicated in this project. Point-LIO is studied through its research paper and used for the theoretical comparison; it is not claimed as a second experimental implementation.

## 2. Repository Structure

**Note:** This repository corresponds to the **Odometry from Papers to Real Data** assignment (Combination 8). Local scripts and workspace paths originally developed under `odometry_assignment` are kept for compatibility with existing logs and commands.


```text
odometry-from-papers-to-real-data/
├── configs/
│   ├── baseline.yaml
│   ├── sensitivity_voxel_050.yaml
│   └── velodyne_transform.yaml
├── datasets/
│   └── ground_truth/
│       ├── ground_truth_path.csv
│       └── SubT_MRS_Hawkins_Long_Corridor_RC_Extrinsics.yaml
├── logs/
│   ├── cpu.txt
│   ├── memory.txt
│   ├── os.txt
│   ├── ros_distribution.txt
│   ├── genz_commit.txt
│   └── ...
├── results/
│   ├── plots/
│   │   ├── 3d_trajectory.png
│   │   ├── position_error.png
│   │   └── xy_trajectory.png
│   ├── genz_icp_trajectory.tum
│   ├── genz_icp_imu.tum
│   ├── genz_icp_metrics.txt
│   ├── genz_icp_voxel050_trajectory_clean.tum
│   ├── genz_icp_voxel050_imu.tum
│   ├── genz_icp_voxel050_metrics.txt
│   └── error_analysis.txt
├── scripts/
│   └── export_odometry.py
├── evaluate_genz_icp.py
├── evaluate_voxel050.py
├── plot_genz_icp.py
├── record_trajectory.py
├── genz_icp_baseline_visualization.mp4
├── .gitignore
└── README.md
```

Large raw and converted ROS bag files are intentionally excluded from Git because of their size.

## 3. Experimental Environment

The experiment was conducted inside an Ubuntu virtual machine running in VirtualBox.

| Component | Configuration |
|---|---|
| Operating system | Ubuntu 22.04 |
| ROS distribution | ROS 2 Humble |
| Virtualization | Oracle VirtualBox |
| CPU | AMD Ryzen 7 7735HS |
| Assigned virtual CPUs | 8 |
| Available VM memory | Approximately 9.3 GiB |
| LiDAR conversion | `velodyne_pointcloud` |
| LiDAR calibration | VLP-16 |

### GenZ-ICP implementation

- Repository: https://github.com/cocel-postech/genz-icp
- Local workspace: `~/colcon_ws/src/genz-icp`
- Commit: `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`
- Commit date: `2026-12-10`

### Python dependencies

The main Python libraries used include:

- NumPy
- Matplotlib
- rosbags
- rclpy
- nav_msgs
-  evo

The recorded package versions are available in `logs/python_packages.txt`.

## 4. Dataset and Preprocessing

### 4.1 Dataset

The experiment uses the **SubT-MRS Hawkins Long Corridor RC2** sequence.

The original dataset contains:

- Velodyne LiDAR packet measurements.
- IMU measurements.
- Camera measurements.
- Ground-truth trajectory.
- Sensor extrinsic calibration.

The original ROS 1 bag was converted into ROS 2 bag format for use with ROS 2 Humble.
During conversion, metadata.yaml was updated to set ros_distro to humble and normalize offered_qos_profiles (keeping a .bak backup of the original metadata).

The converted bag contains the following relevant topics:

| Topic | Message type | Purpose |
|---|---|---|
| `/velodyne_packets` | Velodyne packets | Raw LiDAR measurements |
| `/imu/data` | IMU | Inertial measurements |
| `/camera_1/image_raw` | Image | Camera data |
Note: The converted bag does not contain /tf or /tf_static topics.

### 4.2 LiDAR preprocessing

GenZ-ICP requires a point cloud rather than raw Velodyne packets.

The ROS 2 `velodyne_pointcloud` package was used to convert `/velodyne_packets` into `/velodyne_points`, using the VLP-16 calibration file (VLP16db.yaml passed as the calibration parameter, not --params-file).

The transformation configuration is stored in:

`configs/velodyne_transform.yaml`

### 4.3 Dataset files

The ground-truth trajectory and extrinsic calibration are stored in:

- `datasets/ground_truth/ground_truth_path.csv`
- `datasets/ground_truth/SubT_MRS_Hawkins_Long_Corridor_RC_Extrinsics.yaml`

The original and converted ROS bags are not included in this repository. Obtain the dataset from its original source and place the converted ROS 2 bag at:

`datasets/long_corridor_ros2/`

The bag directory should contain its ROS 2 metadata and database file.

## 5. Installation and Execution

### 5.1 Prerequisites

The following should already be installed:

- Ubuntu 22.04
- ROS 2 Humble
- GenZ-ICP built in a ROS 2 workspace
- `velodyne_pointcloud`
- Python 3
- NumPy and Matplotlib
- rosbags

Source the ROS 2 environment and the workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash
```

### 5.2 Convert Velodyne packets into point clouds

Open terminal 1:

```bash
source /opt/ros/humble/setup.bash

ros2 run velodyne_pointcloud velodyne_transform_node \
  --ros-args \
  --params-file ~/odometry-from-papers-to-real-data/configs/velodyne_transform.yaml \
  -r velodyne_packets:=/velodyne_packets \
  -r velodyne_points:=/velodyne_points
```

This node subscribes to `/velodyne_packets` and publishes `/velodyne_points`.

### 5.3 Launch GenZ-ICP

Open terminal 2:

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

ros2 launch genz_icp odometry.launch.py \
  topic:=/velodyne_points \
  config_file:=$HOME/odometry-from-papers-to-real-data/configs/baseline.yaml \
  visualize:=false
```

The baseline configuration is stored in:

`configs/baseline.yaml`

### 5.4 Record the estimated trajectory

Open terminal 3:

```bash
source /opt/ros/humble/setup.bash
source ~/colcon_ws/install/setup.bash

python3 ~/odometry-from-papers-to-real-data/record_trajectory.py \
  --output ~/odometry-from-papers-to-real-data/results/genz_icp_trajectory.tum
```

The recorder subscribes to `/genz/trajectory` and saves the accumulated poses in TUM trajectory format.

### 5.5 Play the dataset

Open terminal 4:

```bash
source /opt/ros/humble/setup.bash

ros2 bag play ~/odometry-from-papers-to-real-data/datasets/long_corridor_ros2 \
  --rate 0.5
```

The playback rate is set to 0.5 to allow the processing pipeline to operate reliably in the virtual machine.

### 5.6 Evaluate the trajectory

After recording the baseline trajectory:

```bash
cd ~/odometry-from-papers-to-real-data

python3 evaluate_genz_icp.py

python3 evaluate_voxel050.py
evo_ape tum datasets/ground_truth/ground_truth_tum.tum results/genz_icp_imu.tum -a --plot
evo_rpe tum datasets/ground_truth/ground_truth_tum.tum results/genz_icp_imu.tum -d 1 -u m
```


The evaluation script:

1. Loads the estimated trajectory.
2. Loads the ground-truth trajectory.
3. Interpolates the estimated poses at ground-truth timestamps.
4. Applies the configured LiDAR-to-IMU transformation.
5. Calculates unaligned and aligned ATE.
6. Calculates translational and rotational RPE at one-second intervals.
7. Saves the corrected trajectory and evaluation metrics.

### 5.7 Generate plots

```bash
cd ~/odometry-from-papers-to-real-data

python3 plot_genz_icp.py
```

The generated plots are saved under `results/plots/`.

## 6. Experimental Results

### 6.1 Baseline experiment

The baseline experiment uses the original GenZ-ICP configuration with a voxel size of 0.25 m.

| Metric | Result |
|---|---:|
| Matched poses | 1,384 |
| Time coverage | 278.96 s |
| Unaligned ATE RMSE | 21.329 m |
| Aligned ATE RMSE | 1.838 m |
| Aligned ATE mean | 1.574 m |
| Aligned ATE median | 1.302 m |
| Aligned ATE maximum | 3.934 m |
| 1-second translational RPE RMSE | 0.188 m |
| 1-second rotational RPE RMSE | 1.983° |

The aligned ATE measures the trajectory error after rigid alignment with the ground truth. The unaligned ATE also reflects the initial coordinate-frame and alignment difference.

### 6.2 Trajectory visualization

The following plots are generated by the evaluation scripts:

**XY trajectory comparison**

`results/plots/xy_trajectory.png`

**3D trajectory comparison**

`results/plots/3d_trajectory.png`

**Position error over time**

`results/plots/position_error.png`

The RViz visualization recording is:

`genz_icp_baseline_visualization.mp4`

### 6.3 Comparison with the paper

The GenZ-ICP paper reports an APE RMSE of approximately 1.99 m and translational RPE RMSE of 0.09 m (interval not stated) for its Long Corridor experiment.

The reproduced experiment obtained:

- Aligned ATE RMSE: 1.838 m.
- One-second translational RPE RMSE: 0.188 m.
- Consecutive-pose translational RPE RMSE: 0.106 m.

The results are in a similar range for absolute trajectory error, while the reproduced translational RPE is higher. Differences may arise from hardware, preprocessing, parameter settings, implementation version, playback conditions, and evaluation conventions.

The comparison should be interpreted with the extrinsic-calibration caveat described in Section 8.

## 7. Additional Analysis: Voxel-Size Sensitivity Study

An additional experiment was conducted by changing the GenZ-ICP voxel size from 0.25 m to 0.50 m.

All other baseline parameters were kept unchanged.

The modified configuration is stored in:

`configs/sensitivity_voxel_050.yaml`

### 7.1 Results

| Metric | Baseline (0.25 m) | Sensitivity (0.50 m) |
|---|---:|---:|
| Matched poses | 1,384 | 1,385 |
| Aligned ATE RMSE | 1.838 m | 65.638 m |
| Aligned ATE mean | 1.574 m | 39.125 m |
| Aligned ATE median | 1.302 m | 29.780 m |
| Aligned ATE maximum | 3.934 m | 354.167 m |
| 1-second translational RPE RMSE | 0.188 m | 71.562 m |
| 1-second rotational RPE RMSE | 1.983° | 64.993° |

### 7.2 Interpretation

Increasing the voxel size from 0.25 m to 0.50 m was associated with severe trajectory instability.

The sensitivity experiment produced substantially larger ATE and RPE errors than the baseline. The estimated trajectory also contained unusually large position jumps.

This demonstrates that voxel-size selection can have a major effect on the performance and stability of the tested configuration.

The experiment establishes an observed relationship between the parameter change and the degraded result; it does not independently establish the exact internal cause of the instability.

## 8. Evaluation Limitations and Caveats

The evaluator converts the estimated LiDAR trajectory into an IMU trajectory using the extrinsic calibration matrix supplied with the dataset.

The evaluator currently assumes a particular direction for the laser_to_imu transformation. Reversing the extrinsic matrix in the evaluation changed baseline ATE RMSE by less than 0.04 m (1.873 m vs. 1.838 m), so the transform direction does not change the main conclusions.


Other experimental limitations include:

- The experiment was conducted inside a virtual machine rather than on dedicated robotics hardware.
- The point-cloud processing rate was constrained by the virtualized environment.
- The Point-LIO method was not independently replicated.
- The sensitivity experiment produced an unstable trajectory, and its exact internal cause remains unresolved.
- The comparison with the paper is affected by possible differences in preprocessing and evaluation conventions.

These limitations should be considered when interpreting the results.

## 9. Research Papers

The two methods studied in this assignment are:

1. D. Lee, H. Lim, and S. Han, “GenZ-ICP: Generalizable and degeneracy-robust LiDAR odometry using an adaptive weighting,” IEEE Robotics and Automation Letters, vol. 10, no. 1, pp. 152–159, 2025. doi: 10.1109/LRA.2024.3498779.

2. **Point-LIO:**

   D. He, W. Xu, N. Chen, F. Kong, C. Yuan, and F. Zhang, “Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry,” *Advanced Intelligent Systems*, vol. 5, no. 7, Art. no. 2200459, 2023. doi: 10.1002/aisy.202200459.

## 10. Reproducibility Notes

- Use the same SubT-MRS Hawkins Long Corridor RC2 sequence.
- Use ROS 2 Humble and the corresponding GenZ-ICP implementation.
- Keep the baseline configuration unchanged for the baseline experiment.
- Change only `voxel_size` when reproducing the sensitivity experiment.
- Ensure that `/velodyne_points` is published before starting GenZ-ICP.
- Record the `/genz/trajectory` topic.
- Use the provided ground-truth CSV and extrinsic calibration file for evaluation.
- The trajectory recorder writes the accumulated ROS Path on each callback. The raw sensitivity recording contained duplicate timestamps, which were removed before evaluation.

---

**Project status:** GenZ-ICP baseline replication and voxel-size sensitivity experiment completed. Point-LIO literature comparison completed. Extrinsic transformation verification remains an evaluation limitation.
