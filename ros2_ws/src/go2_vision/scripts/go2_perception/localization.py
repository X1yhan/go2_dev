"""Estimate a ball centre in the base frame from a camera and optional depth cues."""

import math
from dataclasses import dataclass

import numpy as np

from .geometry import rot_sensor_optical

OPTICAL_ROTATION = rot_sensor_optical()


@dataclass(frozen=True)
class BallLocalizer:
    target_radius: float
    min_depth: float
    max_depth: float
    min_points: int
    prefer_ground: bool

    def estimate(self, det, info, t_base_cam, cloud_base, plane):
        """Return (position, confidence, method), trying fallback methods only as needed."""
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        intrinsics = fx, fy, cx, cy
        if det.x_min > 1 and det.x_max < info.width - 1 and det.y_max < info.height - 1:
            methods = (
                ("ground", self._ground_candidate, plane),
                ("points", self._points_candidate, cloud_base),
            )
            for name, candidate, source in (methods if self.prefer_ground else reversed(methods)):
                result = candidate(det, t_base_cam, source, *intrinsics)
                if result is not None:
                    return (*result, name)
        result = self._monocular_candidate(det, t_base_cam, info.width, info.height, *intrinsics)
        if result is not None:
            return (*result, "monocular")
        return None

    def _ground_candidate(self, det, t_base_cam, plane, fx, fy, cx, cy):
        if plane is None:
            return None
        normal, d = plane
        r_bc, t_bc = t_base_cam[:3, :3], t_base_cam[:3, 3]
        u = det.center_u
        v = det.y_max
        p_opt = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
        d_base = r_bc @ (OPTICAL_ROTATION @ p_opt)
        denom = float(normal @ d_base)
        if abs(denom) < 1e-6:
            return None
        s = -(float(normal @ t_bc) + d) / denom
        if s < self.min_depth or s > self.max_depth:
            return None
        contact = t_bc + s * d_base
        return contact + self.target_radius * normal, 0.9

    def _points_candidate(self, det, t_base_cam, cloud_base,
                          fx, fy, cx, cy):
        if cloud_base is None:
            return None
        r_bc, t_bc = t_base_cam[:3, :3], t_base_cam[:3, 3]
        pts_cam = (r_bc.T @ (cloud_base - t_bc).T).T
        pts_opt = (OPTICAL_ROTATION.T @ pts_cam.T).T
        vis = pts_opt[:, 2] > self.min_depth
        vis &= pts_opt[:, 2] < self.max_depth
        if not np.any(vis):
            return None
        p = pts_opt[vis]
        u = fx * p[:, 0] / p[:, 2] + cx
        v = fy * p[:, 1] / p[:, 2] + cy
        radius = 0.5 * min(det.x_max - det.x_min, det.y_max - det.y_min)
        inside = (u - det.center_u) ** 2 + (v - det.center_v) ** 2 < radius ** 2
        count = int(np.count_nonzero(inside))
        if count < self.min_points:
            return None
        selected = cloud_base[vis][inside]
        return np.median(selected, axis=0), min(1.0, count / 12.0)

    def _monocular_candidate(self, det, t_base_cam, w, h, fx, fy, cx, cy):
        width_px = det.x_max - det.x_min
        height_px = det.y_max - det.y_min
        if det.x_min > 1.0 and det.x_max < w - 1.0:
            r_px = 0.5 * width_px
            cu = 0.5 * (det.x_min + det.x_max)
        elif det.y_min > 1.0 and det.y_max < h - 1.0:
            r_px = 0.5 * height_px
            cu = det.center_u
        else:
            return None
        if r_px < 4.0:
            return None
        if det.y_min > 1.0:
            cv = det.y_min + r_px
        elif det.y_max < h - 1.0:
            cv = det.y_max - r_px
        else:
            return None
        if det.y_max >= h - 1.0 and det.y_min <= 1.0:
            return None
        alpha = math.atan(r_px / fx)
        z = self.target_radius / math.sin(alpha)
        if z < self.min_depth or z > self.max_depth:
            return None
        r_bc, t_bc = t_base_cam[:3, :3], t_base_cam[:3, 3]
        p_opt = np.array([(cu - cx) / fx, (cv - cy) / fy, 1.0])
        d_base = r_bc @ (OPTICAL_ROTATION @ p_opt)
        d_base = d_base / np.linalg.norm(d_base)
        return t_bc + z * d_base, 0.3
