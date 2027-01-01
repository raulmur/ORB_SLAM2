"""Absolute trajectory error as in the TUM RGB-D benchmark (evaluate_ate.py): greedy association of the time stamps,
rigid alignment (Horn / Umeyama, no scale), RMSE of the translation.

Usage: trajectory_error.py <ground truth: TUM .txt or EuRoC data.csv> <CameraTrajectory.txt>
"""
import sys

import numpy as np

# Camera 0 in the IMU body frame, from mav0/cam0/sensor.yaml (the same in all EuRoC sequences).
EUROC_CAMERA_IN_BODY = np.array([-0.0216401454975, -0.064676986768, 0.00981073058949])


def rotate(quaternions, vector):
    """Rotate one vector by many quaternions (w, x, y, z)."""
    q = quaternions / np.linalg.norm(quaternions, axis=1)[:, None]
    w, xyz = q[:, :1], q[:, 1:]
    t = 2.0 * np.cross(xyz, vector)
    return vector + w * t + np.cross(xyz, t)


def read_truth(path, euroc_frame="camera"):
    """Return stamps [s] and positions. EuRoC ground truth (body) is moved to camera 0 unless euroc_frame is 'body'."""
    if path.endswith(".csv"):
        table = np.loadtxt(path, delimiter=",", usecols=range(8))
        positions = table[:, 1:4]
        if euroc_frame == "camera":
            positions = positions + rotate(table[:, 4:8], EUROC_CAMERA_IN_BODY)
        return table[:, 0] * 1e-9, positions
    table = np.loadtxt(path)
    return table[:, 0], table[:, 1:4]


def associate(first, second, max_difference=0.02):
    """Pairs of indices, closest stamps first, each stamp used once (associate.py of the benchmark)."""
    pairs = []
    for j, stamp in enumerate(second):
        low, high = np.searchsorted(first, [stamp - max_difference, stamp + max_difference])
        pairs += [(abs(first[i] - stamp), i, j) for i in range(low, high) if abs(first[i] - stamp) < max_difference]
    used_first, used_second, result = set(), set(), []
    for _, i, j in sorted(pairs):
        if i not in used_first and j not in used_second:
            used_first.add(i)
            used_second.add(j)
            result.append((i, j))
    return np.array(sorted(result), dtype=int).reshape(-1, 2)


def align(model, data, with_scale=False):
    """Errors [m] after the best transform of model onto data."""
    model_zero, data_zero = model - model.mean(0), data - data.mean(0)
    u, d, vt = np.linalg.svd(data_zero.T.dot(model_zero))
    s = np.diag([1.0, 1.0, np.sign(np.linalg.det(u) * np.linalg.det(vt))])
    rotation = u.dot(s).dot(vt)
    scale = (d * np.diag(s)).sum() / (model_zero ** 2).sum() if with_scale else 1.0
    return np.linalg.norm(scale * model_zero.dot(rotation.T) - data_zero, axis=1), scale


def evaluate(truth_path, estimate_path, euroc_frame="camera"):
    """Dictionary with the RMSE without scale (judged), with scale, and the number of pairs."""
    stamps, positions = read_truth(truth_path, euroc_frame)
    estimate = np.loadtxt(estimate_path, ndmin=2)
    pairs = associate(stamps, estimate[:, 0])
    model, data = estimate[pairs[:, 1], 1:4], positions[pairs[:, 0]]
    rigid, _ = align(model, data)
    similar, scale = align(model, data, with_scale=True)
    return {"rmse": float(np.sqrt((rigid ** 2).mean())), "rmse_scaled": float(np.sqrt((similar ** 2).mean())),
            "scale": float(scale), "max": float(rigid.max()), "pairs": len(pairs), "poses": len(estimate)}


if __name__ == "__main__":
    for frame in ("camera", "body") if sys.argv[1].endswith(".csv") else ("camera",):
        print(frame, evaluate(sys.argv[1], sys.argv[2], frame))
