# Odometry from Papers to Real Data

**Course:** Introduction to Robotics and Intelligent Systems  
**Program:** BSc Software Engineering  
**Assignment:** Odometry from Papers to Real Data  
**Combination:** 8 — GenZ-ICP and Point-LIO  
**Academic Year:** 2026

---

## 1. Project Overview

This project studies two LiDAR odometry methods:

- **GenZ-ICP:** A LiDAR-only odometry method based on generalized iterative closest point registration.
- **Point-LIO:** A tightly coupled LiDAR-inertial odometry method that processes individual LiDAR points.

The practical experiment replicates GenZ-ICP using the SubT-MRS Hawkins Long Corridor RC2 dataset. The estimated trajectory is evaluated against ground truth using Absolute Trajectory Error (ATE) and Relative Pose Error (RPE).

An additional sensitivity experiment investigates the effect of changing the GenZ-ICP voxel size from 0.25 m to 0.50 m.

**Scope:** GenZ-ICP is experimentally evaluated. Point-LIO is reviewed through its research paper and used for theoretical comparison; it is not claimed as a second experimental implementation.
