import csv
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path.home() / "odometry_assignment"
RESULTS = ROOT / "results"
PLOTS = RESULTS / "plots"
PLOTS.mkdir(parents=True, exist_ok=True)

# Load estimated IMU trajectory (TUM format)
est = np.loadtxt(RESULTS / "genz_icp_imu.tum")
est_t = est[:, 0]
est_p = est[:, 1:4]

# Load ground truth
gt_file = ROOT / "datasets/ground_truth/ground_truth_path.csv"

with open(gt_file, newline="") as f:
    rows = list(csv.DictReader(f))

gt_t = np.array([int(r["timestamp"]) * 1e-9 for r in rows])
gt_p = np.array([
    [float(r["p_w_b_x"]), float(r["p_w_b_y"]), float(r["p_w_b_z"])]
    for r in rows
])

# Match timestamps using interpolation
mask = (gt_t >= est_t[0]) & (gt_t <= est_t[-1])
times = gt_t[mask]
gt = gt_p[mask]

estimated = np.column_stack([
    np.interp(times, est_t, est_p[:, i])
    for i in range(3)
])

# Rigid alignment (same approach as ATE evaluation)
est_mean = estimated.mean(axis=0)
gt_mean = gt.mean(axis=0)

X = estimated - est_mean
Y = gt - gt_mean

U, S, Vt = np.linalg.svd(X.T @ Y)
R = U @ Vt

if np.linalg.det(R) < 0:
    U[:, -1] *= -1
    R = U @ Vt

aligned = X @ R + gt_mean

errors = np.linalg.norm(aligned - gt, axis=1)
time_seconds = times - times[0]

# 1. XY trajectory
plt.figure(figsize=(10, 8))
plt.plot(gt[:, 0], gt[:, 1], label="Ground Truth", linewidth=2)
plt.plot(aligned[:, 0], aligned[:, 1],
         label="GenZ-ICP", linewidth=1.5)
plt.xlabel("X position (m)")
plt.ylabel("Y position (m)")
plt.title("Long Corridor: XY Trajectory Comparison")
plt.axis("equal")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.savefig(PLOTS / "xy_trajectory.png", dpi=200)
plt.close()

# 2. 3D trajectory
fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection="3d")
ax.plot(gt[:, 0], gt[:, 1], gt[:, 2],
        label="Ground Truth", linewidth=2)
ax.plot(aligned[:, 0], aligned[:, 1], aligned[:, 2],
        label="GenZ-ICP", linewidth=1.5)
ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_zlabel("Z (m)")
ax.set_title("Long Corridor: 3D Trajectory Comparison")
ax.legend()
plt.tight_layout()
plt.savefig(PLOTS / "3d_trajectory.png", dpi=200)
plt.close()

# 3. Position error over time
plt.figure(figsize=(11, 5))
plt.plot(time_seconds, errors, linewidth=1)
plt.xlabel("Time (seconds)")
plt.ylabel("Position error (m)")
plt.title("GenZ-ICP Position Error Over Time")
plt.grid(True)
plt.tight_layout()
plt.savefig(PLOTS / "position_error.png", dpi=200)
plt.close()

print("Plots saved successfully:")
for p in sorted(PLOTS.glob("*.png")):
    print(f"{p} ({p.stat().st_size / 1024:.1f} KB)")

print(f"\nMatched poses: {len(times)}")
print(f"Plotting ATE RMSE: {np.sqrt(np.mean(errors**2)):.4f} m")
