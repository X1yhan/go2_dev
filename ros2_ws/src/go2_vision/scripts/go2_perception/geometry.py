"""Rigid transforms and RANSAC plane fitting in metres."""

import math

import numpy as np


def rot_sensor_optical():
    roll, pitch, yaw = -math.pi / 2.0, 0.0, -math.pi / 2.0
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def tf_matrix(transform):
    t = transform.transform.translation
    mat = np.eye(4)
    mat[:3, :3] = rotation_matrix(transform.transform.rotation)
    mat[:3, 3] = [t.x, t.y, t.z]
    return mat


def fit_plane(points, thresh=0.02, iters=300, seed=0):
    n = len(points)
    if n < 50:
        return None
    rng = np.random.default_rng(seed)
    best, best_count = None, 0
    for _ in range(iters):
        idx = rng.integers(0, n, 3)
        p1, p2, p3 = points[idx]
        normal = np.cross(p2 - p1, p3 - p1)
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        d = -float(normal @ p1)
        count = int(np.sum(np.abs(points @ normal + d) < thresh))
        if count > best_count:
            best_count, best = count, (normal, d)
    if best is None:
        return None
    normal, d = best
    inliers = points[np.abs(points @ normal + d) < thresh]
    if len(inliers) < 3:
        return None
    centroid = inliers.mean(axis=0)
    # Only the right singular vectors are needed. Avoid an N x N left matrix.
    _, _, vh = np.linalg.svd(inliers - centroid, full_matrices=False)
    normal = vh[2] / np.linalg.norm(vh[2])
    d = -float(normal @ centroid)
    if normal[2] < 0:
        normal, d = -normal, -d
    return normal, d, best_count
