import csv
import re
from pathlib import Path

import numpy as np

ROOT = Path.home() / "odometry_assignment"
EST_FILE = ROOT / "results/genz_icp_voxel050_trajectory_clean.tum"
GT_FILE = ROOT / "datasets/ground_truth/ground_truth_path.csv"
EXT_FILE = ROOT / "datasets/ground_truth/SubT_MRS_Hawkins_Long_Corridor_RC_Extrinsics.yaml"

OUT_FILE = ROOT / "results/genz_icp_voxel050_imu.tum"
METRICS_FILE = ROOT / "results/genz_icp_voxel050_metrics.txt"


def qnorm(q):
    return q / np.linalg.norm(q)


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array([
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
        aw*bw - ax*bx - ay*by - az*bz
    ])


def qconj(q):
    return np.array([-q[0], -q[1], -q[2], q[3]])


def qrot(q, v):
    qv = np.array([v[0], v[1], v[2], 0.0])
    return qmul(qmul(q, qv), qconj(q))[:3]


def qmatrix(q):
    x, y, z, w = qnorm(q)
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
    ])


def matrix_quaternion(R):
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        q = np.array([
            (R[2,1]-R[1,2])/s,
            (R[0,2]-R[2,0])/s,
            (R[1,0]-R[0,1])/s,
            0.25*s
        ])
    elif R[0,0] > R[1,1] and R[0,0] > R[2,2]:
        s = np.sqrt(1 + R[0,0] - R[1,1] - R[2,2]) * 2
        q = np.array([
            0.25*s,
            (R[0,1]+R[1,0])/s,
            (R[0,2]+R[2,0])/s,
            (R[2,1]-R[1,2])/s
        ])
    elif R[1,1] > R[2,2]:
        s = np.sqrt(1 + R[1,1] - R[0,0] - R[2,2]) * 2
        q = np.array([
            (R[0,1]+R[1,0])/s,
            0.25*s,
            (R[1,2]+R[2,1])/s,
            (R[0,2]-R[2,0])/s
        ])
    else:
        s = np.sqrt(1 + R[2,2] - R[0,0] - R[1,1]) * 2
        q = np.array([
            (R[0,2]+R[2,0])/s,
            (R[1,2]+R[2,1])/s,
            0.25*s,
            (R[1,0]-R[0,1])/s
        ])
    return qnorm(q)


def slerp(q0, q1, a):
    q0, q1 = qnorm(q0), qnorm(q1)
    dot = np.dot(q0, q1)

    if dot < 0:
        q1 = -q1
        dot = -dot

    dot = np.clip(dot, -1.0, 1.0)

    if dot > 0.9995:
        return qnorm(q0 + a * (q1 - q0))

    theta = np.arccos(dot)
    return (
        np.sin((1-a)*theta) * q0 +
        np.sin(a*theta) * q1
    ) / np.sin(theta)


def load_extrinsic():
    content = EXT_FILE.read_text()
    match = re.search(
        r"laser_to_imu:\s*.*?data:\s*\[([^\]]+)\]",
        content,
        re.S
    )
    if not match:
        raise ValueError("Could not find laser_to_imu matrix")

    values = [float(x) for x in re.findall(
        r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?",
        match.group(1)
    )]

    if len(values) != 16:
        raise ValueError(f"Expected 16 calibration values, got {len(values)}")

    return np.array(values).reshape(4, 4)


def load_estimated():
    data = np.loadtxt(EST_FILE)
    return data[:, 0], data[:, 1:4], data[:, 4:8]


def load_ground_truth():
    with open(GT_FILE, newline="") as f:
        rows = list(csv.DictReader(f))

    t = np.array([int(r["timestamp"]) * 1e-9 for r in rows])
    p = np.array([
        [float(r["p_w_b_x"]), float(r["p_w_b_y"]), float(r["p_w_b_z"])]
        for r in rows
    ])
    q = np.array([
        [float(r["q_w_b_x"]), float(r["q_w_b_y"]),
         float(r["q_w_b_z"]), float(r["q_w_b_w"])]
        for r in rows
    ])

    return t, p, np.array([qnorm(x) for x in q])


def interpolate_trajectory(source_t, source_p, source_q, target_t):
    positions = []
    quaternions = []

    for t in target_t:
        j = np.searchsorted(source_t, t)

        if j == 0 or j >= len(source_t):
            continue

        t0, t1 = source_t[j-1], source_t[j]
        a = (t - t0) / (t1 - t0)

        positions.append((1-a)*source_p[j-1] + a*source_p[j])
        quaternions.append(slerp(source_q[j-1], source_q[j], a))

    return np.array(positions), np.array(quaternions)


def lidar_to_imu(positions, quaternions, T_imu_lidar):
    # Calibration maps LiDAR coordinates into IMU coordinates.
    # Invert it to obtain T_lidar_imu.
    R_imu_lidar = T_imu_lidar[:3, :3]
    t_imu_lidar = T_imu_lidar[:3, 3]

    q_imu_lidar = matrix_quaternion(R_imu_lidar)
    q_lidar_imu = qconj(q_imu_lidar)
    t_lidar_imu = -qrot(q_lidar_imu, t_imu_lidar)

    imu_p = []
    imu_q = []

    for p, q in zip(positions, quaternions):
        imu_p.append(p + qrot(q, t_lidar_imu))
        imu_q.append(qnorm(qmul(q, q_lidar_imu)))

    return np.array(imu_p), np.array(imu_q)


def align_positions(estimated, reference):
    # Rigid SE(3) alignment, without scale.
    x_mean = estimated.mean(axis=0)
    y_mean = reference.mean(axis=0)

    X = estimated - x_mean
    Y = reference - y_mean

    U, _, Vt = np.linalg.svd(X.T @ Y)
    R = Vt.T @ U.T

    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T

    translation = y_mean - R @ x_mean
    aligned = (R @ estimated.T).T + translation

    return R, translation, aligned


def rpe_one_second(times, est_p, est_q, gt_p, gt_q):
    translation_errors = []
    rotation_errors = []

    for i in range(len(times)):
        target = times[i] + 1.0
        j = np.searchsorted(times, target)

        candidates = [k for k in (j-1, j) if i < k < len(times)]
        if not candidates:
            continue

        j = min(candidates, key=lambda k: abs(times[k] - target))

        if abs(times[j] - target) > 0.06:
            continue

        # Relative translations expressed in each starting pose's frame.
        gt_rel_p = qrot(qconj(gt_q[i]), gt_p[j] - gt_p[i])
        est_rel_p = qrot(qconj(est_q[i]), est_p[j] - est_p[i])

        gt_rel_q = qmul(qconj(gt_q[i]), gt_q[j])
        est_rel_q = qmul(qconj(est_q[i]), est_q[j])

        error_p = qrot(qconj(gt_rel_q), est_rel_p - gt_rel_p)
        error_q = qmul(qconj(gt_rel_q), est_rel_q)
        error_q = qnorm(error_q)

        angle = 2 * np.arctan2(
            np.linalg.norm(error_q[:3]),
            abs(error_q[3])
        )

        translation_errors.append(np.linalg.norm(error_p))
        rotation_errors.append(np.degrees(angle))

    return np.array(translation_errors), np.array(rotation_errors)


def main():
    for path in (EST_FILE, GT_FILE, EXT_FILE):
        if not path.exists():
            raise FileNotFoundError(path)

    est_t, est_p, est_q = load_estimated()
    gt_t, gt_p, gt_q = load_ground_truth()
    T_imu_lidar = load_extrinsic()

    # Keep only ground-truth timestamps covered by the estimated trajectory.
    mask = (gt_t >= est_t[0]) & (gt_t <= est_t[-1])
    times = gt_t[mask]
    gt_p = gt_p[mask]
    gt_q = gt_q[mask]

    est_interp_p, est_interp_q = interpolate_trajectory(
        est_t, est_p, est_q, times
    )

    est_imu_p, est_imu_q = lidar_to_imu(
        est_interp_p, est_interp_q, T_imu_lidar
    )

    # Save the sensor-frame-corrected, not evaluation-aligned trajectory.
    OUT_FILE.parent.mkdir(parents=True, exist_ok=True)
    with open(OUT_FILE, "w") as f:
        for t, p, q in zip(times, est_imu_p, est_imu_q):
            f.write(
                f"{t:.9f} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} "
                f"{q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n"
            )

    # ATE before and after rigid alignment.
    raw_errors = np.linalg.norm(est_imu_p - gt_p, axis=1)
    R, translation, aligned_p = align_positions(est_imu_p, gt_p)

    align_q = matrix_quaternion(R)
    aligned_q = np.array([
        qnorm(qmul(align_q, q)) for q in est_imu_q
    ])

    aligned_errors = np.linalg.norm(aligned_p - gt_p, axis=1)

    rpe_t, rpe_r = rpe_one_second(
        times, aligned_p, aligned_q, gt_p, gt_q
    )

    results = {
        "Matched poses": len(times),
        "Time coverage (seconds)": times[-1] - times[0],
        "Unaligned ATE RMSE (m)": np.sqrt(np.mean(raw_errors**2)),
        "Aligned ATE RMSE (m)": np.sqrt(np.mean(aligned_errors**2)),
        "Aligned ATE mean (m)": np.mean(aligned_errors),
        "Aligned ATE median (m)": np.median(aligned_errors),
        "Aligned ATE max (m)": np.max(aligned_errors),
        "RPE translation RMSE at 1 second (m)": (
            np.sqrt(np.mean(rpe_t**2)) if len(rpe_t) else float("nan")
        ),
        "RPE rotation RMSE at 1 second (degrees)": (
            np.sqrt(np.mean(rpe_r**2)) if len(rpe_r) else float("nan")
        ),
        "RPE pairs": len(rpe_t)
    }

    with open(METRICS_FILE, "w") as f:
        for key, value in results.items():
            f.write(f"{key}: {value}\n")

    print("\n========== GENZ-ICP EVALUATION ==========")
    for key, value in results.items():
        print(f"{key}: {value}")

    print("\nSaved IMU trajectory:", OUT_FILE)
    print("Saved metrics:", METRICS_FILE)


if __name__ == "__main__":
    main()
