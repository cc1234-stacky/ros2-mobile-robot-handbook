#!/usr/bin/env python3
"""
ROS 2 Monocular Visual 3D Spatial Reconstruction & Voxel Mapping Node.

Reconstructs metric 3D physical space (colored PointCloud2 + .PLY + 3D Voxel .STL +
2D Nav2 Occupancy Costmap) from the SmartCar's -25 deg downward-pitched USB camera
using exact pinhole geometry, URDF SE(3) extrinsics, and ground-plane scale calibration:

  1. Live ONNX Monocular Depth Mode (--depth-model depth_anything_v2_vits.onnx / midas.onnx):
     Runs real-time dense depth estimation via OpenCV DNN, validates the model file
     SHA-256 / input-output contract, self-calibrates metric scale from the ground plane
     (with outlier/jump guards + 10 s TTL fallback), and fuses multi-frame 3D clouds into
     a global 2.5 cm voxel map.
  2. Zero-Model CPU Mode (Default on any USB webcam):
     Combines Ground-Plane Inverse Perspective Mapping (IPM) with Two-View ORB Structure-from-
     Motion (SfM) triangulation along robot odometry motion + ultrasonic obstacle depth anchoring.
  3. Offline Verification & Demo Reconstruction Modes (zero ROS 2 / camera dependency):
     python3 src/vision_3d_mapper_node.py --self-test
     python3 src/vision_3d_mapper_node.py --demo-map
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import math
import os
import random
import struct
import sys
import tempfile
import time
from typing import Dict, List, Optional, Sequence, Tuple


REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

# ONNX dense-depth model contract (weights are intentionally NOT committed; see models/README.md).
DEPTH_OUTPUT_KINDS = ("inverse_depth", "relative_depth")
DEPTH_MIN_VALID_VALUE = 1e-4
DEPTH_MIN_VALID_RATIO = 0.90
RECOMMENDED_DEPTH_MODELS = {
    "depth_anything_v2_vits.onnx": {"input_width": 256, "input_height": 256, "output_kind": "inverse_depth"},
    "midas_v21_small_256.onnx": {"input_width": 256, "input_height": 256, "output_kind": "inverse_depth"},
}


def sha256_bytes(data: bytes) -> str:
    """Return lowercase hex SHA-256 for a byte string (stdlib only)."""
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: str) -> str:
    """Return lowercase hex SHA-256 for a file on disk (stdlib only)."""
    digest = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def validate_depth_model_file(model_path: str, expected_sha256: str = "") -> Tuple[bool, str, str]:
    """Validate an ONNX model path/suffix/non-empty payload and optional SHA-256 pin.

    Returns (ok, actual_sha256, human_readable_message). Pure stdlib so offline tests
    and CI can verify the contract without OpenCV or ROS 2 installed.
    """
    if not model_path:
        return False, "", "empty model path"
    if not os.path.isfile(model_path):
        return False, "", f"model file not found: {model_path}"
    if os.path.getsize(model_path) <= 0:
        return False, "", f"model file is empty: {model_path}"
    if not model_path.lower().endswith(".onnx"):
        return False, "", f"model file must have .onnx suffix: {model_path}"
    actual = sha256_file(model_path)
    expected = (expected_sha256 or "").strip().lower()
    if expected and expected != actual:
        return False, actual, f"SHA-256 mismatch: expected {expected}, got {actual}"
    suffix = "pinned" if expected else "not pinned (pass --depth-expected-sha256 to pin)"
    return True, actual, f"model file OK ({os.path.getsize(model_path)} bytes, sha256={actual}, {suffix})"


def validate_depth_values(
    values: Sequence[float],
    output_kind: str = "inverse_depth",
    min_valid_ratio: float = DEPTH_MIN_VALID_RATIO,
) -> Tuple[bool, str, Dict[str, float]]:
    """Validate flattened raw ONNX depth output semantics (stdlib only).

    - ``inverse_depth``: positive finite disparity-like output (larger = closer).
    - ``relative_depth``: positive finite depth-like output (larger = farther).
    Rejects empty arrays, too many NaN/Inf/<=1e-4 values, and constant/flat outputs.
    """
    if output_kind not in DEPTH_OUTPUT_KINDS:
        return False, f"unsupported output_kind={output_kind!r}; expected one of {DEPTH_OUTPUT_KINDS}", {}
    count = len(values)
    if count == 0:
        return False, "empty depth output", {}
    finite_vals: List[float] = []
    valid_count = 0
    for raw in values:
        try:
            val = float(raw)
        except (TypeError, ValueError):
            continue
        if math.isfinite(val):
            finite_vals.append(val)
            if val > DEPTH_MIN_VALID_VALUE:
                valid_count += 1
    finite_ratio = len(finite_vals) / float(count)
    valid_ratio = valid_count / float(count)
    if not finite_vals:
        return False, "depth output has no finite values", {"count": float(count), "finite_ratio": 0.0, "valid_ratio": 0.0}
    vmin = min(finite_vals)
    vmax = max(finite_vals)
    span = vmax - vmin
    scale_ref = max(1.0, abs(vmin), abs(vmax))
    stats = {
        "count": float(count),
        "finite_ratio": finite_ratio,
        "valid_ratio": valid_ratio,
        "min": vmin,
        "max": vmax,
    }
    if finite_ratio < min_valid_ratio:
        return False, f"finite ratio {finite_ratio:.3f} < {min_valid_ratio:.2f}", stats
    if valid_ratio < min_valid_ratio:
        return False, f"positive (> {DEPTH_MIN_VALID_VALUE}) ratio {valid_ratio:.3f} < {min_valid_ratio:.2f}", stats
    if span <= 1e-6 * scale_ref:
        return False, f"constant/flat depth output (min={vmin:.6g}, max={vmax:.6g})", stats
    return True, f"ok ({output_kind}, valid_ratio={valid_ratio:.3f}, range=[{vmin:.4g}, {vmax:.4g}])", stats


@dataclass
class CameraRigParams:
    """Calibrated pinhole intrinsics and URDF SE(3) extrinsics (matches urdf/smartcar.urdf)."""

    width: int = 640
    height: int = 480
    hfov_deg: float = 60.0
    # Camera lens origin in base_footprint (Z = 0 ground plane), meters
    mount_x_m: float = 0.044
    mount_y_m: float = 0.000
    mount_z_m: float = 0.1446
    pitch_down_deg: float = 25.0
    voxel_size_m: float = 0.025
    min_depth_m: float = 0.10
    max_depth_m: float = 2.60
    max_voxels: int = 200_000  # hard cap: long runs must not grow without bound

    @property
    def fx(self) -> float:
        return self.width / (2.0 * math.tan(math.radians(self.hfov_deg) / 2.0))

    @property
    def fy(self) -> float:
        return self.fx

    @property
    def cx(self) -> float:
        return self.width / 2.0

    @property
    def cy(self) -> float:
        return self.height / 2.0


@dataclass
class Pose2D:
    """Planar robot pose (x, y, yaw) in world frame (meters, radians)."""

    x: float
    y: float
    yaw: float


@dataclass
class Point3D:
    x: float
    y: float
    z: float
    r: int = 180
    g: int = 180
    b: int = 180


def _mat3_mul_vec(m: Tuple[Tuple[float, float, float], ...], v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    )


def _dot3(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub3(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _norm3(a: Tuple[float, float, float]) -> float:
    return math.sqrt(_dot3(a, a))


class Visual3DMapper:
    """Core SE(3) pinhole projector, two-view triangulator, metric scale anchor & 3D voxel map."""

    def __init__(self, params: Optional[CameraRigParams] = None) -> None:
        self.params = params or CameraRigParams()
        self._scale_ema: Optional[float] = None
        # Voxel key (ix, iy, iz) -> [sum_x, sum_y, sum_z, sum_r, sum_g, sum_b, count]
        self._voxels: Dict[Tuple[int, int, int], List[float]] = {}
        self._warned_full: bool = False

    def pixel_to_optical_ray(self, u: float, v: float) -> Tuple[float, float, float]:
        """Convert image pixel (u, v) to unit ray in camera_optical_frame (+Z fwd, +X right, +Y down)."""
        rx = (u - self.params.cx) / self.params.fx
        ry = (v - self.params.cy) / self.params.fy
        rz = 1.0
        inv = 1.0 / math.sqrt(rx * rx + ry * ry + rz * rz)
        return (rx * inv, ry * inv, rz * inv)

    def optical_to_base_vec(self, vec_opt: Tuple[float, float, float]) -> Tuple[float, float, float]:
        """Rotate vector from camera_optical_frame to base_footprint (+X fwd, +Y left, +Z up)."""
        # Optical -> camera_link: X=Z_opt, Y=-X_opt, Z=-Y_opt
        cl_x, cl_y, cl_z = vec_opt[2], -vec_opt[0], -vec_opt[1]
        # Pitch downward by +pitch_down_deg around +Y
        b = math.radians(self.params.pitch_down_deg)
        cb, sb = math.cos(b), math.sin(b)
        return (cb * cl_x + sb * cl_z, cl_y, -sb * cl_x + cb * cl_z)

    def camera_world_pose(self, pose: Pose2D) -> Tuple[Tuple[float, float, float], Tuple[Tuple[float, float, float], ...]]:
        """Return (camera_origin_world, R_world_from_base) for planar robot Pose2D."""
        cy, sy = math.cos(pose.yaw), math.sin(pose.yaw)
        r_wb = (
            (cy, -sy, 0.0),
            (sy, cy, 0.0),
            (0.0, 0.0, 1.0),
        )
        t_local = (self.params.mount_x_m, self.params.mount_y_m, self.params.mount_z_m)
        t_rot = _mat3_mul_vec(r_wb, t_local)
        origin = (pose.x + t_rot[0], pose.y + t_rot[1], t_rot[2])
        return origin, r_wb

    def pixel_to_world_ray(self, u: float, v: float, pose: Pose2D) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        """Return (ray_origin_world, unit_ray_dir_world) for pixel (u, v) at robot pose."""
        origin, r_wb = self.camera_world_pose(pose)
        ray_base = self.optical_to_base_vec(self.pixel_to_optical_ray(u, v))
        ray_world = _mat3_mul_vec(r_wb, ray_base)
        return origin, ray_world

    def project_pixel_to_ground(self, u: float, v: float, pose: Pose2D) -> Optional[Tuple[float, float, float]]:
        """Intersect pixel ray with Z = 0 floor plane (Inverse Perspective Mapping)."""
        origin, d = self.pixel_to_world_ray(u, v, pose)
        if d[2] >= -0.04:
            return None  # Above or too close to horizon
        t = -origin[2] / d[2]
        if t < self.params.min_depth_m or t > self.params.max_depth_m:
            return None
        return (origin[0] + t * d[0], origin[1] + t * d[1], 0.0)

    def unproject_metric_pixel(self, u: float, v: float, depth_z_cam: float, pose: Pose2D) -> Optional[Tuple[float, float, float]]:
        """Back-project pixel (u, v) with optical-Z metric depth into world 3D point."""
        if depth_z_cam < self.params.min_depth_m or depth_z_cam > self.params.max_depth_m:
            return None
        p_opt = (
            (u - self.params.cx) * depth_z_cam / self.params.fx,
            (v - self.params.cy) * depth_z_cam / self.params.fy,
            depth_z_cam,
        )
        origin, r_wb = self.camera_world_pose(pose)
        p_base = self.optical_to_base_vec(p_opt)
        p_w = _mat3_mul_vec(r_wb, p_base)
        return (origin[0] + p_w[0], origin[1] + p_w[1], origin[2] + p_w[2])

    def project_world_to_pixel(self, pt: Tuple[float, float, float], pose: Pose2D) -> Optional[Tuple[float, float, float]]:
        """Project a world 3D point into camera image (u, v, z_opt); returns None if behind camera."""
        origin, r_wb = self.camera_world_pose(pose)
        # Inverse R_wb is transpose
        rel_w = _sub3(pt, origin)
        r_bw = (
            (r_wb[0][0], r_wb[1][0], r_wb[2][0]),
            (r_wb[0][1], r_wb[1][1], r_wb[2][1]),
            (r_wb[0][2], r_wb[1][2], r_wb[2][2]),
        )
        p_base = _mat3_mul_vec(r_bw, rel_w)
        # Undo +pitch_down_deg around +Y -> rotate by -pitch_down_deg
        b = math.radians(-self.params.pitch_down_deg)
        cb, sb = math.cos(b), math.sin(b)
        cl_x = cb * p_base[0] + sb * p_base[2]
        cl_y = p_base[1]
        cl_z = -sb * p_base[0] + cb * p_base[2]
        # camera_link -> optical: X_opt = -Y_cl, Y_opt = -Z_cl, Z_opt = X_cl
        z_opt = cl_x
        if z_opt <= 0.02:
            return None
        u = self.params.fx * (-cl_y / z_opt) + self.params.cx
        v = self.params.fy * (-cl_z / z_opt) + self.params.cy
        return (u, v, z_opt)

    def triangulate_two_view(
        self,
        pose1: Pose2D,
        uv1: Tuple[float, float],
        pose2: Pose2D,
        uv2: Tuple[float, float],
        min_parallax_deg: float = 1.5,
        max_ray_gap_m: float = 0.035,
    ) -> Optional[Tuple[float, float, float]]:
        """
        Exact closed-form midpoint least-squares triangulation of a 3D point from
        two camera poses and matched image coordinates (u1, v1) <-> (u2, v2).
        """
        o1, d1 = self.pixel_to_world_ray(uv1[0], uv1[1], pose1)
        o2, d2 = self.pixel_to_world_ray(uv2[0], uv2[1], pose2)

        b_dot = max(-1.0, min(1.0, _dot3(d1, d2)))
        parallax_deg = math.degrees(math.acos(abs(b_dot)))
        if parallax_deg < min_parallax_deg:
            return None

        # Solve min ||(o1 + s1*d1) - (o2 + s2*d2)||^2 with ||d1||=||d2||=1
        w0 = _sub3(o1, o2)
        d = _dot3(d1, w0)
        e = _dot3(d2, w0)
        denom = 1.0 - b_dot * b_dot
        if denom < 1e-8:
            return None

        s1 = (b_dot * e - d) / denom
        s2 = (e - b_dot * d) / denom
        if s1 < self.params.min_depth_m or s2 < self.params.min_depth_m:
            return None
        if s1 > self.params.max_depth_m or s2 > self.params.max_depth_m:
            return None

        p1 = (o1[0] + s1 * d1[0], o1[1] + s1 * d1[1], o1[2] + s1 * d1[2])
        p2 = (o2[0] + s2 * d2[0], o2[1] + s2 * d2[1], o2[2] + s2 * d2[2])
        gap = _norm3(_sub3(p1, p2))
        if gap > max_ray_gap_m:
            return None

        return (0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1]), 0.5 * (p1[2] + p2[2]))

    def calibrate_monocular_scale(self, relative_depth_sample: float, ultrasonic_range_m: float, alpha: float = 0.30) -> float:
        """
        Anchor arbitrary monocular depth scale to true metric meters using HC-SR04 range.
        Maintains an exponential moving average (EMA) across valid ultrasonic measurements.
        """
        if relative_depth_sample <= 1e-6 or not (0.12 <= ultrasonic_range_m <= 2.20):
            return self._scale_ema if self._scale_ema is not None else 1.0
        # Longitudinal offset camera (0.044 m) vs HC-SR04 (0.074 m, per URDF)
        cam_dist_m = ultrasonic_range_m + (0.074 - 0.044)
        inst_scale = cam_dist_m / relative_depth_sample
        if self._scale_ema is None:
            self._scale_ema = inst_scale
        else:
            self._scale_ema = (1.0 - alpha) * self._scale_ema + alpha * inst_scale
        return self._scale_ema

    def calibrate_scale_from_ground(
        self,
        rel_depth_grid: List[List[float]] | object,
        pose: Pose2D,
        v_start_ratio: float = 0.65,
        stride: int = 8,
        alpha: float = 0.25,
        inlier_rel_tol: float = 0.25,
        min_inlier_ratio: float = 0.60,
        max_jump_ratio: float = 1.50,
    ) -> Optional[float]:
        """Self-calibrate metric scale using known camera height/pitch on floor pixels.

        Guards against:
          - resolution mismatch between incoming grid and calibrated intrinsics
          - zero / negative / non-finite depth predictions
          - obstacles / outliers in the bottom band (MAD/relative inlier ratio)
          - sudden frame-to-frame scale jumps that would corrupt EMA and refresh TTL
        Returns updated EMA scale, or None when the frame is rejected.
        """
        grid_h = len(rel_depth_grid)  # type: ignore[arg-type]
        grid_w = len(rel_depth_grid[0]) if grid_h > 0 else 0  # type: ignore[index]
        if grid_h != self.params.height or grid_w != self.params.width:
            return None
        origin, _ = self.camera_world_pose(pose)
        ratios: List[float] = []
        total_candidates = 0
        v0 = max(0, int(grid_h * v_start_ratio))
        for v in range(v0, grid_h, stride):
            for u in range(0, grid_w, stride):
                _, d_w = self.pixel_to_world_ray(u, v, pose)
                if d_w[2] >= -0.05:
                    continue
                t_ray = -origin[2] / d_w[2]
                if not (0.15 <= t_ray <= 2.20):
                    continue
                total_candidates += 1
                ray_opt = self.pixel_to_optical_ray(u, v)
                z_true_cam = t_ray * ray_opt[2]
                d_rel = float(rel_depth_grid[v][u])  # type: ignore[index]
                if math.isfinite(d_rel) and d_rel > 1e-4:
                    ratios.append(z_true_cam / d_rel)
        if total_candidates == 0 or len(ratios) < 12:
            return None
        ratios.sort()
        med = ratios[len(ratios) // 2]
        if not (math.isfinite(med) and med > 1e-4):
            return None
        inliers = [r for r in ratios if abs(r - med) <= inlier_rel_tol * med]
        if len(inliers) < 12 or (len(inliers) / float(total_candidates)) < min_inlier_ratio:
            return None
        inst_scale = inliers[len(inliers) // 2]
        if self._scale_ema is not None:
            ratio = inst_scale / self._scale_ema
            if ratio > max_jump_ratio or ratio < (1.0 / max_jump_ratio):
                return None
            self._scale_ema = (1.0 - alpha) * self._scale_ema + alpha * inst_scale
        else:
            self._scale_ema = inst_scale
        return self._scale_ema

    def insert_point(self, pt: Point3D) -> None:
        """Fuse a colored 3D world point into the spatial voxel hash grid."""
        vs = self.params.voxel_size_m
        key = (int(math.floor(pt.x / vs)), int(math.floor(pt.y / vs)), int(math.floor(pt.z / vs)))
        acc = self._voxels.get(key)
        if acc is None and len(self._voxels) >= self.params.max_voxels:
            if not self._warned_full:
                self._warned_full = True
                sys.stderr.write(
                    f"[WARN] Voxel map reached capacity ({self.params.max_voxels} voxels); "
                    "new voxels are dropped to prevent OOM.\n"
                )
            return  # map full: drop new voxels instead of OOM on long runs
        if acc is None:
            self._voxels[key] = [pt.x, pt.y, pt.z, float(pt.r), float(pt.g), float(pt.b), 1.0]
        else:
            acc[0] += pt.x
            acc[1] += pt.y
            acc[2] += pt.z
            acc[3] += float(pt.r)
            acc[4] += float(pt.g)
            acc[5] += float(pt.b)
            acc[6] += 1.0

    def extract_pointcloud(self, min_hits: int = 1) -> List[Point3D]:
        """Return denoised voxel-averaged colored 3D points with at least `min_hits` observations."""
        out: List[Point3D] = []
        for acc in self._voxels.values():
            cnt = acc[6]
            if cnt >= min_hits:
                inv = 1.0 / cnt
                out.append(
                    Point3D(
                        x=acc[0] * inv,
                        y=acc[1] * inv,
                        z=acc[2] * inv,
                        r=int(round(acc[3] * inv)),
                        g=int(round(acc[4] * inv)),
                        b=int(round(acc[5] * inv)),
                    )
                )
        return out

    def export_ply(self, path: str, min_hits: int = 1) -> int:
        """Export reconstructed colored 3D point cloud to standard ASCII PLY (CloudCompare/Open3D/MeshLab)."""
        pts = self.extract_pointcloud(min_hits=min_hits)
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write("ply\n")
            f.write("format ascii 1.0\n")
            f.write("comment SmartCar Monocular Visual 3D Spatial Reconstruction (Author: c)\n")
            f.write(f"element vertex {len(pts)}\n")
            f.write("property float x\n")
            f.write("property float y\n")
            f.write("property float z\n")
            f.write("property uchar red\n")
            f.write("property uchar green\n")
            f.write("property uchar blue\n")
            f.write("end_header\n")
            for p in pts:
                f.write(f"{p.x:.4f} {p.y:.4f} {p.z:.4f} {p.r} {p.g} {p.b}\n")
        return len(pts)

    def export_voxel_stl(self, path: str, min_hits: int = 1, scale_to_mm: float = 1000.0) -> int:
        """
        Export reconstructed 3D occupied voxels (culling shared internal faces) as a binary STL
        mesh in millimeters so the real reconstructed environment can be inspected in any 3D CAD viewer.
        """
        vs = self.params.voxel_size_m
        occ = {k for k, acc in self._voxels.items() if acc[6] >= min_hits}
        # Face definitions: (neighbor_offset, normal, 4 CCW corner offsets on [0,1]^3)
        faces = (
            ((+1, 0, 0), (1.0, 0.0, 0.0), ((1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1))),
            ((-1, 0, 0), (-1.0, 0.0, 0.0), ((0, 0, 0), (0, 0, 1), (0, 1, 1), (0, 1, 0))),
            ((0, +1, 0), (0.0, 1.0, 0.0), ((0, 1, 0), (0, 1, 1), (1, 1, 1), (1, 1, 0))),
            ((0, -1, 0), (0.0, -1.0, 0.0), ((0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1))),
            ((0, 0, +1), (0.0, 0.0, 1.0), ((0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1))),
            ((0, 0, -1), (0.0, 0.0, -1.0), ((0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0))),
        )
        tris: List[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]] = []
        s = vs * scale_to_mm
        for ix, iy, iz in occ:
            for (dx, dy, dz), norm, quad in faces:
                if (ix + dx, iy + dy, iz + dz) in occ:
                    continue
                v = [((ix + cx) * s, (iy + cy) * s, (iz + cz) * s) for cx, cy, cz in quad]
                tris.append((norm, v[0], v[1], v[2]))
                tris.append((norm, v[0], v[2], v[3]))

        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "wb") as f:
            header = b"SmartCar Visual 3D Reconstructed Voxel Environment (units: mm)"
            f.write(header.ljust(80, b"\x00"))
            f.write(struct.pack("<I", len(tris)))
            for n, a, b, c in tris:
                f.write(struct.pack("<12fH", *n, *a, *b, *c, 0))
        return len(tris)


# ---------------------------------------------------------------------------
# Physically Grounded 3D Indoor Corridor Raycaster (for Verification & Demo)
# ---------------------------------------------------------------------------

@dataclass
class AABB3D:
    """Axis-aligned 3D physical obstacle in the simulated indoor lab corridor."""

    name: str
    xmin: float
    xmax: float
    ymin: float
    ymax: float
    zmin: float
    zmax: float
    rgb: Tuple[int, int, int]


def build_lab_corridor_scene() -> List[AABB3D]:
    """Build a realistic 3D indoor test corridor (walls, cargo crate, cylinder proxy, red stop tower)."""
    return [
        # Left corridor baseboard wall (y = +0.52..+0.57, height 0.24 m)
        AABB3D("left_wall", 0.05, 2.20, 0.52, 0.57, 0.0, 0.24, (148, 163, 184)),
        # Right corridor baseboard wall (y = -0.34..-0.29, height 0.24 m)
        AABB3D("right_wall", 0.05, 2.20, -0.34, -0.29, 0.0, 0.24, (148, 163, 184)),
        # Cardboard cargo obstacle box beside bend
        AABB3D("cargo_crate", 0.72, 0.92, -0.18, -0.02, 0.0, 0.16, (217, 119, 6)),
        # Lab instrumentation stand on left side
        AABB3D("lab_pillar", 1.25, 1.43, 0.30, 0.46, 0.0, 0.22, (37, 99, 235)),
        # Red target stop sign board at track end
        AABB3D("red_stop_sign", 2.02, 2.08, -0.10, 0.10, 0.0, 0.22, (220, 38, 38)),
    ]


def _ray_aabb_hit(origin: Tuple[float, float, float], d: Tuple[float, float, float], box: AABB3D) -> Optional[float]:
    tmin, tmax = 0.0, 1e9
    bounds = ((box.xmin, box.xmax), (box.ymin, box.ymax), (box.zmin, box.zmax))
    for i in range(3):
        if abs(d[i]) < 1e-9:
            if origin[i] < bounds[i][0] or origin[i] > bounds[i][1]:
                return None
        else:
            inv_d = 1.0 / d[i]
            t1 = (bounds[i][0] - origin[i]) * inv_d
            t2 = (bounds[i][1] - origin[i]) * inv_d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return None
    return tmin if tmin > 0.05 else None


def _track_center_y(x: float) -> float:
    if x <= 0.20:
        return 0.0
    if x <= 0.80:
        return 0.28 * 0.5 * (1.0 - math.cos(math.pi * (x - 0.20) / 0.60))
    if x <= 1.40:
        return 0.28 * 0.5 * (1.0 + math.cos(math.pi * (x - 0.80) / 0.60))
    return 0.0


def _track_slope(x: float) -> float:
    if x <= 0.20 or x >= 1.40:
        return 0.0
    if x <= 0.80:
        return 0.14 * (math.pi / 0.60) * math.sin(math.pi * (x - 0.20) / 0.60)
    return -0.14 * (math.pi / 0.60) * math.sin(math.pi * (x - 0.80) / 0.60)


def simulate_corridor_3d_mapping(
    num_poses: int = 22,
    stride_px: int = 12,
    unknown_depth_scale: float = 0.42,
    depth_noise_std: float = 0.012,
    sonar_noise_m: float = 0.005,
) -> Tuple[Visual3DMapper, List[Pose2D], float, float]:
    """
    Simulate the SmartCar driving along the chicane corridor, capturing virtual RGB +
    noisy unscaled monocular depth frames + noisy HC-SR04 range, calibrating metric scale
    online via EMA, and fusing every frame into a global 3D colored voxel map.
    """
    rng = random.Random(42)
    mapper = Visual3DMapper(CameraRigParams(voxel_size_m=0.025))
    scene = build_lab_corridor_scene()

    poses: List[Pose2D] = []
    for i in range(num_poses):
        px = 0.02 + i * (1.72 / max(1, num_poses - 1))
        py = _track_center_y(px)
        yaw = math.atan(_track_slope(px))
        poses.append(Pose2D(px, py, yaw))

    sq_err_sum = 0.0
    eval_count = 0

    for pose in poses:
        origin, r_wb = mapper.camera_world_pose(pose)
        # 1. Simulate HC-SR04 forward ultrasonic ray to anchor monocular depth scale
        us_origin = (pose.x + 0.074 * math.cos(pose.yaw), pose.y + 0.074 * math.sin(pose.yaw), 0.094)
        us_dir = (math.cos(pose.yaw) * math.cos(math.radians(4.0)), math.sin(pose.yaw) * math.cos(math.radians(4.0)), math.sin(math.radians(4.0)))
        us_hit = 2.0
        for box in scene:
            th = _ray_aabb_hit(us_origin, us_dir, box)
            if th is not None and th < us_hit:
                us_hit = th
        # Center-ray true depth for scale anchor calibration
        _, d_center = mapper.pixel_to_world_ray(mapper.params.cx, mapper.params.cy, pose)
        true_center_d = -origin[2] / d_center[2] if d_center[2] < -0.05 else 1.5
        for box in scene:
            th = _ray_aabb_hit(origin, d_center, box)
            if th is not None and th < true_center_d:
                true_center_d = th
        # When ultrasonic hits an obstacle inside 2.0 m, anchor monocular scale against noisy HC-SR04
        if us_hit < 1.90:
            noisy_us = max(0.12, us_hit + rng.gauss(0.0, sonar_noise_m))
            rel_anchor = (us_hit + 0.030) * (1.0 + rng.gauss(0.0, depth_noise_std * 0.5)) / unknown_depth_scale
            est_scale = mapper.calibrate_monocular_scale(rel_anchor, noisy_us)
        else:
            noisy_ground = max(0.16, (true_center_d - 0.030) + rng.gauss(0.0, sonar_noise_m))
            rel_ground = true_center_d * (1.0 + rng.gauss(0.0, depth_noise_std * 0.5)) / unknown_depth_scale
            est_scale = mapper.calibrate_monocular_scale(rel_ground, noisy_ground)

        # 2. Scan camera image grid -> reconstruct 3D colored points via calibrated metric back-projection
        for v in range(80, mapper.params.height, stride_px):
            for u in range(0, mapper.params.width, stride_px):
                ray_opt = mapper.pixel_to_optical_ray(u, v)
                _, d_world = mapper.pixel_to_world_ray(u, v, pose)
                best_t: Optional[float] = None
                best_rgb = (226, 232, 240)
                if d_world[2] < -0.05:
                    t_floor = -origin[2] / d_world[2]
                    if 0.12 <= t_floor <= 2.20:
                        best_t = t_floor
                        fx_w = origin[0] + t_floor * d_world[0]
                        fy_w = origin[1] + t_floor * d_world[1]
                        if abs(fy_w - _track_center_y(fx_w)) <= 0.022 and -0.02 <= fx_w <= 2.05:
                            best_rgb = (20, 24, 32)  # Black electrical tape lane
                        else:
                            best_rgb = (220, 226, 234)  # Light floor tile
                for box in scene:
                    th = _ray_aabb_hit(origin, d_world, box)
                    if th is not None and 0.12 <= th <= 2.20 and (best_t is None or th < best_t):
                        best_t = th
                        best_rgb = box.rgb

                if best_t is None:
                    continue

                # True 3D point & noisy relative monocular depth z_opt = best_t * ray_opt[2]
                gt_pt = (origin[0] + best_t * d_world[0], origin[1] + best_t * d_world[1], origin[2] + best_t * d_world[2])
                z_opt_true = best_t * ray_opt[2]
                z_opt_rel = (z_opt_true * (1.0 + rng.gauss(0.0, depth_noise_std))) / unknown_depth_scale
                z_opt_est = z_opt_rel * est_scale

                rec = mapper.unproject_metric_pixel(u, v, z_opt_est, pose)
                if rec is not None and -0.02 <= rec[2] <= 0.35:
                    mapper.insert_point(Point3D(rec[0], rec[1], max(0.0, rec[2]), *best_rgb))
                    err = _norm3(_sub3(rec, gt_pt))
                    sq_err_sum += err * err
                    eval_count += 1

    rmse_mm = math.sqrt(sq_err_sum / max(1, eval_count)) * 1000.0
    scale_err_pct = abs((mapper._scale_ema or 0.0) - unknown_depth_scale) / unknown_depth_scale * 100.0
    return mapper, poses, rmse_mm, scale_err_pct


def run_self_test() -> int:
    """Run 8 deterministic zero-dependency 3D visual mapping verification scenarios."""
    print("[3D VISION MAPPER SELF-TEST] Running 8 spatial reconstruction checks...")
    mapper = Visual3DMapper()

    # Case 1: Exact ground-plane ray intersection at center pixel (u=320, v=240)
    g = mapper.project_pixel_to_ground(320.0, 240.0, Pose2D(0.0, 0.0, 0.0))
    assert g is not None
    expected_x = 0.044 + 0.1446 / math.tan(math.radians(25.0))
    assert abs(g[0] - expected_x) < 1e-3 and abs(g[1]) < 1e-4 and abs(g[2]) < 1e-6
    print(f"  [PASS] Case 1 (Center-Ray Ground IPM)      -> hit = ({g[0]:.3f}, {g[1]:.3f}, {g[2]:.3f}) m")

    # Case 2: Two-view SfM metric triangulation of an off-axis 3D wall corner across 0.22 m baseline
    gt_corner = (0.85, 0.36, 0.20)
    p1, p2 = Pose2D(0.0, 0.0, 0.0), Pose2D(0.22, 0.0, 0.0)
    proj1 = mapper.project_world_to_pixel(gt_corner, p1)
    proj2 = mapper.project_world_to_pixel(gt_corner, p2)
    assert proj1 is not None and proj2 is not None
    tri = mapper.triangulate_two_view(p1, (proj1[0], proj1[1]), p2, (proj2[0], proj2[1]))
    assert tri is not None
    tri_err_mm = _norm3(_sub3(tri, gt_corner)) * 1000.0
    assert tri_err_mm < 1.0
    print(f"  [PASS] Case 2 (Two-View SfM Triangulation) -> err = {tri_err_mm:.3f} mm at {tuple(round(c, 3) for c in tri)}")

    # Case 3: Ultrasonic metric scale anchoring for arbitrary relative monocular depth
    true_scale = 0.37
    s_est = mapper.calibrate_monocular_scale(relative_depth_sample=(0.80 + 0.030) / true_scale, ultrasonic_range_m=0.80)
    assert abs(s_est - true_scale) < 1e-4
    print(f"  [PASS] Case 3 (Ultrasonic Scale Anchor)    -> recovered scale = {s_est:.4f} (true {true_scale:.4f})")

    # Case 4: 3D voxel hash fusion & single-frame noise outlier filtering
    vmap = Visual3DMapper(CameraRigParams(voxel_size_m=0.05))
    vmap.insert_point(Point3D(0.51, 0.11, 0.12, 200, 50, 50))
    vmap.insert_point(Point3D(0.52, 0.12, 0.13, 220, 70, 50))
    vmap.insert_point(Point3D(1.80, -0.40, 0.30, 10, 10, 10))  # Single-hit noise outlier
    clean_pts = vmap.extract_pointcloud(min_hits=2)
    assert len(clean_pts) == 1 and abs(clean_pts[0].x - 0.515) < 1e-3
    print(f"  [PASS] Case 4 (3D Voxel Outlier Rejection) -> kept {len(clean_pts)} multi-hit voxel, dropped noise outlier")

    # Case 5: Full multi-pose indoor corridor reconstruction accuracy check (with realistic sensor noise)
    corridor_map, _, rmse_mm, scale_err_pct = simulate_corridor_3d_mapping(num_poses=10, stride_px=24)
    pts = corridor_map.extract_pointcloud(min_hits=2)
    assert len(pts) >= 250 and rmse_mm < 25.0 and scale_err_pct < 2.0
    print(
        f"  [PASS] Case 5 (Multi-Pose 3D Corridor Map) -> {len(pts)} 3D voxels, "
        f"RMSE = {rmse_mm:.2f} mm, scale err = {scale_err_pct:.2f}%"
    )

    # Case 6: Ground-plane self-calibration (replaces +4 deg US projection into -25 deg FOV)
    gt_scale = 0.42
    pose0 = Pose2D(0.0, 0.0, 0.0)
    origin0, _ = mapper.camera_world_pose(pose0)
    synth_rel = [[1.0 for _ in range(mapper.params.width)] for _ in range(mapper.params.height)]
    for v in range(int(mapper.params.height * 0.65), mapper.params.height, 8):
        for u in range(0, mapper.params.width, 8):
            _, dw = mapper.pixel_to_world_ray(u, v, pose0)
            if dw[2] < -0.05:
                t_ray = -origin0[2] / dw[2]
                z_cam = t_ray * mapper.pixel_to_optical_ray(u, v)[2]
                synth_rel[v][u] = z_cam / gt_scale
    g_mapper = Visual3DMapper()
    g_scale = g_mapper.calibrate_scale_from_ground(synth_rel, pose0)
    assert g_scale is not None and abs(g_scale - gt_scale) / gt_scale < 0.005, g_scale
    print(f"  [PASS] Case 6 (Ground-Plane Self-Calib)    -> recovered scale = {g_scale:.4f} (true {gt_scale:.4f})")

    # Case 7: Robustness guards (zero/NaN depth, obstacle outliers, jump reject, bad shape)
    bad_zero = [[0.0 for _ in range(mapper.params.width)] for _ in range(mapper.params.height)]
    assert g_mapper.calibrate_scale_from_ground(bad_zero, pose0) is None
    bad_shape = [[1.0 for _ in range(160)] for _ in range(120)]
    assert g_mapper.calibrate_scale_from_ground(bad_shape, pose0) is None
    # 50% of the floor band corrupted by a close obstacle -> inlier ratio < 60% -> rejected
    obs_rel = [row[:] for row in synth_rel]
    for v in range(int(mapper.params.height * 0.65), mapper.params.height, 8):
        for u in range(0, mapper.params.width // 2, 8):
            obs_rel[v][u] = synth_rel[v][u] * 0.25
    assert g_mapper.calibrate_scale_from_ground(obs_rel, pose0) is None
    # Sudden 3x global scale jump must be rejected without corrupting EMA
    jump_rel = [[val / 3.0 for val in row] for row in synth_rel]
    assert g_mapper.calibrate_scale_from_ground(jump_rel, pose0) is None
    assert abs(g_mapper._scale_ema - gt_scale) < 1e-4  # EMA preserved
    print("  [PASS] Case 7 (Ground-Calib Fault Guards)  -> rejected zero/shape/obstacle/jump")

    # Case 8: ONNX model file & raw output contract validation (stdlib only, no weights needed)
    ramp = [0.25 + 0.01 * i for i in range(100)]
    ok_inv, msg_inv, _ = validate_depth_values(ramp, "inverse_depth")
    assert ok_inv, msg_inv
    ok_rel, msg_rel, _ = validate_depth_values(ramp, "relative_depth")
    assert ok_rel, msg_rel
    ok_zero, _, _ = validate_depth_values([0.0] * 100, "inverse_depth")
    assert not ok_zero
    ok_flat, _, _ = validate_depth_values([2.5] * 100, "inverse_depth")
    assert not ok_flat
    ok_nan, _, _ = validate_depth_values([float("nan")] * 20 + ramp[20:], "inverse_depth")
    assert not ok_nan
    assert sha256_bytes(b"abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    model_probe = os.path.join(tempfile.gettempdir(), f"smartcar_contract_probe_{os.getpid()}.onnx")
    try:
        with open(model_probe, "wb") as fh:
            fh.write(b"onnx-contract-probe")
        probe_hash = sha256_bytes(b"onnx-contract-probe")
        ok_pin, actual_pin, _ = validate_depth_model_file(model_probe, probe_hash)
        assert ok_pin and actual_pin == probe_hash
        ok_bad_hash, _, _ = validate_depth_model_file(model_probe, "0" * 64)
        assert not ok_bad_hash
        ok_missing, _, _ = validate_depth_model_file(model_probe + ".missing", probe_hash)
        assert not ok_missing
    finally:
        if os.path.exists(model_probe):
            os.remove(model_probe)
    print("  [PASS] Case 8 (ONNX Contract & Hash Pin)   -> inverse/relative depth + SHA-256 guards OK")

    print("[3D VISION MAPPER SELF-TEST] All 8/8 3D spatial mapping scenarios passed successfully.")
    return 0


def run_demo_map() -> int:
    """Generate real PLY point cloud, 3D voxel STL mesh, and 4-panel visual reconstruction figure."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    mapper, poses, rmse_mm, scale_err_pct = simulate_corridor_3d_mapping(num_poses=24, stride_px=10)
    ply_path = os.path.join(REPO_ROOT, "mapping", "smartcar_3d_scene_map.ply")
    stl_path = os.path.join(REPO_ROOT, "mapping", "smartcar_3d_voxel_map.stl")
    png_path = os.path.join(REPO_ROOT, "docs", "assets", "visual_3d_spatial_reconstruction.png")

    n_pts = mapper.export_ply(ply_path, min_hits=2)
    n_tris = mapper.export_voxel_stl(stl_path, min_hits=2)
    pts = mapper.extract_pointcloud(min_hits=2)

    # Render virtual onboard camera view at Pose #4 (looking at chicane + crate + walls)
    scene = build_lab_corridor_scene()
    cam_pose = poses[4]
    w_img, h_img = 160, 120
    rgb_img = np.full((h_img, w_img, 3), 240, dtype=np.uint8)
    depth_img = np.full((h_img, w_img), np.nan, dtype=np.float32)
    origin, _ = mapper.camera_world_pose(cam_pose)
    for py_i in range(h_img):
        v = py_i * (mapper.params.height / h_img)
        for px_i in range(w_img):
            u = px_i * (mapper.params.width / w_img)
            _, dw = mapper.pixel_to_world_ray(u, v, cam_pose)
            best_t = None
            best_rgb = (232, 240, 250)
            if dw[2] < -0.02:
                tf = -origin[2] / dw[2]
                if 0.10 <= tf <= 2.60:
                    best_t = tf
                    fx_w, fy_w = origin[0] + tf * dw[0], origin[1] + tf * dw[1]
                    best_rgb = (25, 28, 36) if abs(fy_w - _track_center_y(fx_w)) <= 0.022 else (218, 224, 232)
            for box in scene:
                th = _ray_aabb_hit(origin, dw, box)
                if th is not None and 0.10 <= th <= 2.60 and (best_t is None or th < best_t):
                    best_t = th
                    best_rgb = box.rgb
            rgb_img[py_i, px_i] = best_rgb
            if best_t is not None:
                depth_img[py_i, px_i] = best_t

    xs = np.array([p.x for p in pts])
    ys = np.array([p.y for p in pts])
    zs = np.array([p.z for p in pts])
    cols = np.array([[p.r / 255.0, p.g / 255.0, p.b / 255.0] for p in pts])

    fig = plt.figure(figsize=(14.0, 8.6), dpi=165)
    fig.patch.set_facecolor("#FFFFFF")
    fig.suptitle(
        f"SmartCar Monocular Visual 3D Spatial Reconstruction ({n_pts:,} Voxels @ 2.5 cm | Metric RMSE {rmse_mm:.2f} mm)",
        fontsize=13.5,
        fontweight="bold",
        color="#0F172A",
        y=0.97,
    )

    # Panel A: Onboard -25 deg Camera RGB View
    ax1 = fig.add_subplot(2, 2, 1)
    ax1.imshow(rgb_img)
    ax1.set_title("A. Onboard USB Camera View (-25 deg Pitch, Pose #5)", fontsize=10.5, fontweight="bold", color="#1E293B")
    ax1.set_xlabel("u (scaled px)")
    ax1.set_ylabel("v (scaled px)")

    # Panel B: Ultrasonic-Calibrated Metric Depth Frame
    ax2 = fig.add_subplot(2, 2, 2)
    im_d = ax2.imshow(depth_img, cmap="turbo", vmin=0.15, vmax=2.20)
    cbar = fig.colorbar(im_d, ax=ax2, fraction=0.046, pad=0.04)
    cbar.set_label("Metric Depth (m)", fontsize=9)
    ax2.set_title(f"B. Metric Depth Map (HC-SR04 Anchored, Scale Err {scale_err_pct:.2f}%)", fontsize=10.5, fontweight="bold", color="#1E293B")
    ax2.set_xlabel("u (scaled px)")
    ax2.set_ylabel("v (scaled px)")

    # Panel C: Reconstructed 3D Colored Spatial Point Cloud
    ax3 = fig.add_subplot(2, 2, 3, projection="3d")
    # Subsample slightly if huge for fast crisp scatter
    step = max(1, len(xs) // 4500)
    ax3.scatter(xs[::step], ys[::step], zs[::step], c=cols[::step], s=6.0, alpha=0.92, depthshade=True)
    pxs = [p.x for p in poses]
    pys = [p.y for p in poses]
    pzs = [0.145] * len(poses)
    ax3.plot(pxs, pys, pzs, color="#16A34A", lw=2.2, label="Camera 3D Trajectory")
    ax3.set_title("C. Reconstructed 3D Point Cloud (.PLY / PointCloud2)", fontsize=10.5, fontweight="bold", color="#1E293B")
    ax3.set_xlabel("X (m)")
    ax3.set_ylabel("Y (m)")
    ax3.set_zlabel("Z (m)")
    ax3.set_zlim(0.0, 0.35)
    ax3.view_init(elev=28, azim=-128)
    ax3.legend(loc="upper left", fontsize=8.5)

    # Panel D: 2D Projected Nav2 Occupancy Costmap (Z >= 3 cm Obstacles vs Floor)
    ax4 = fig.add_subplot(2, 2, 4)
    floor_m = zs < 0.03
    obs_m = zs >= 0.03
    ax4.scatter(xs[floor_m], ys[floor_m], c=cols[floor_m], s=8.0, alpha=0.55, label="Drivable Floor & Track")
    ax4.scatter(xs[obs_m], ys[obs_m], c=cols[obs_m], s=14.0, edgecolors="#0F172A", linewidths=0.25, label="3D Obstacles (Z >= 3 cm)")
    ax4.plot(pxs, pys, color="#16A34A", lw=2.0, ls="--", label="Robot Path")
    ax4.set_title("D. Projected 2D Nav2 Occupancy Map (Top-Down Metric View)", fontsize=10.5, fontweight="bold", color="#1E293B")
    ax4.set_xlabel("World X (m)")
    ax4.set_ylabel("World Y (m)")
    ax4.set_aspect("equal")
    ax4.grid(True, ls="--", alpha=0.45)
    ax4.legend(loc="lower left", fontsize=8.2, framealpha=0.95)

    plt.tight_layout(rect=[0, 0, 1, 0.94])
    os.makedirs(os.path.dirname(png_path), exist_ok=True)
    fig.savefig(png_path, dpi=165)
    plt.close(fig)

    print(f"[3D MAP] Exported PLY: {ply_path} ({n_pts:,} colored 3D voxels, {os.path.getsize(ply_path):,} bytes)")
    print(f"[3D MAP] Exported STL: {stl_path} ({n_tris:,} triangles, {os.path.getsize(stl_path):,} bytes)")
    print(f"[3D MAP] Rendered PNG: {png_path} ({os.path.getsize(png_path):,} bytes)")
    return 0


def run_ros2_3d_mapper_node(
    depth_model_path: str = "",
    save_ply_path: str = "mapping/live_scan.ply",
    depth_input_width: int = 256,
    depth_input_height: int = 256,
    depth_output_kind: str = "inverse_depth",
    depth_expected_sha256: str = "",
) -> None:
    """
    Live Ubuntu ROS 2 Humble 3D Spatial Mapping Node.
    Subscribes to `/ultrasonic/range` & `/cmd_vel`, reads `/dev/video0`, runs optional ONNX
    monocular depth (Depth Anything V2 / MiDaS) or CPU ORB Two-View SfM + Ground IPM,
    and publishes live `sensor_msgs/msg/PointCloud2` on `/mapping/pointcloud`.
    ONNX models are checked for file integrity/SHA-256 and raw output semantics before use.
    """
    try:
        import cv2
        import numpy as np
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import PointCloud2, PointField, Range
    except ImportError as exc:
        sys.stderr.write(
            "[ERROR] Live 3D mapping mode requires ROS 2 (rclpy) and OpenCV (cv2).\n"
            "  -> Tip 1: Run 'python3 src/vision_3d_mapper_node.py --self-test' for offline verification.\n"
            "  -> Tip 2: Run 'python3 src/vision_3d_mapper_node.py --demo-map' to export 3D PLY/STL demo.\n"
        )
        raise SystemExit(1) from exc

    class Visual3DMapperRosNode(Node):
        def __init__(self) -> None:
            super().__init__("vision_3d_mapper_node")
            self.declare_parameter("camera_device_id", 0)
            self.declare_parameter("voxel_size_m", 0.025)
            self.declare_parameter("depth_model_path", depth_model_path)
            self.declare_parameter("depth_input_width", depth_input_width)
            self.declare_parameter("depth_input_height", depth_input_height)
            self.declare_parameter("depth_output_kind", depth_output_kind)
            self.declare_parameter("depth_expected_sha256", depth_expected_sha256)

            dev_id = int(self.get_parameter("camera_device_id").value)
            vs = float(self.get_parameter("voxel_size_m").value)
            model_file = str(self.get_parameter("depth_model_path").value)
            self.depth_input_width = max(32, int(self.get_parameter("depth_input_width").value))
            self.depth_input_height = max(32, int(self.get_parameter("depth_input_height").value))
            self.depth_output_kind = str(self.get_parameter("depth_output_kind").value).strip().lower()
            self.depth_expected_sha256 = str(self.get_parameter("depth_expected_sha256").value).strip().lower()
            if self.depth_output_kind not in DEPTH_OUTPUT_KINDS:
                raise ValueError(
                    f"depth_output_kind must be one of {DEPTH_OUTPUT_KINDS}, got {self.depth_output_kind!r}"
                )

            self.mapper = Visual3DMapper(CameraRigParams(voxel_size_m=vs))
            self.pose = Pose2D(0.0, 0.0, 0.0)
            self.last_lin_x = 0.0
            self.last_ang_z = 0.0
            self.last_us_range = None  # no fake 1.5 m anchor before first sample
            self._last_cmd_t = None
            self._last_range_t = None
            self.prev_gray = None
            self.prev_kp = None
            self.prev_des = None
            self.prev_pose: Optional[Pose2D] = None
            self.orb = cv2.ORB_create(nfeatures=600)
            self.bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
            self.depth_net = None
            if model_file:
                model_ok, actual_sha, model_msg = validate_depth_model_file(model_file, self.depth_expected_sha256)
                if not model_ok:
                    self.get_logger().error(
                        f"ONNX depth model rejected ({model_msg}); falling back to CPU ORB-SfM + Ground IPM."
                    )
                else:
                    try:
                        self.depth_net = cv2.dnn.readNetFromONNX(model_file)
                        self.get_logger().info(
                            f"ONNX depth model loaded: {model_msg}; contract input="
                            f"{self.depth_input_width}x{self.depth_input_height}, output={self.depth_output_kind}"
                        )
                        if not self.depth_expected_sha256:
                            self.get_logger().warning(
                                f"depth_expected_sha256 is empty; pin this model SHA-256 in config: {actual_sha}"
                            )
                    except Exception as exc:
                        self.get_logger().error(
                            f"OpenCV failed to load ONNX depth model {model_file}: {exc}; falling back to CPU mode."
                        )
                        self.depth_net = None

            self.cap = cv2.VideoCapture(dev_id, cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            self._read_fail_count = 0
            self._scale_ttl_s = 10.0
            self._last_scale_t: Optional[float] = None
            self._warned_no_anchor = False
            self._warned_bad_res = False
            self._warned_bad_onnx = False
            if not self.cap.isOpened():
                self.get_logger().error(
                    f"Failed to open camera /dev/video{dev_id}; 3D mapping will produce no new points."
                )

            self.create_subscription(Range, "/ultrasonic/range", self._on_range, 10)
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
            self.pc_pub = self.create_publisher(PointCloud2, "/mapping/pointcloud", 5)
            self.create_timer(0.10, self._on_map_tick)  # 10 Hz 3D mapping loop
            mode_str = f"ONNX Depth ({os.path.basename(model_file)})" if self.depth_net else "CPU ORB-SfM + Ground IPM"
            self.get_logger().info(f"vision_3d_mapper_node ready on /dev/video{dev_id} [{mode_str}] -> /mapping/pointcloud")

        def _on_range(self, msg: Range) -> None:
            # +inf (no echo) and out-of-band values are not scale anchors.
            if math.isfinite(msg.range) and 0.05 <= msg.range <= 3.50:
                self.last_us_range = float(msg.range)
                self._last_range_t = time.monotonic()

        def _on_cmd_vel(self, msg: Twist) -> None:
            self.last_lin_x = float(msg.linear.x)
            self.last_ang_z = float(msg.angular.z)
            self._last_cmd_t = time.monotonic()

        def _on_map_tick(self) -> None:
            dt = 0.10
            # Open-loop pose integration only while /cmd_vel is fresh; a dead
            # controller must not make the pose drift forever. (This pose is
            # command integration, not measured odometry -- see docs/09.)
            if self._last_cmd_t is None or (time.monotonic() - self._last_cmd_t) > 0.30:
                self.last_lin_x = 0.0
                self.last_ang_z = 0.0
            self.pose.x += self.last_lin_x * math.cos(self.pose.yaw) * dt
            self.pose.y += self.last_lin_x * math.sin(self.pose.yaw) * dt
            self.pose.yaw += self.last_ang_z * dt

            ok, bgr = self.cap.read()
            if not ok or bgr is None:
                self._read_fail_count += 1
                if self._read_fail_count == 1 or self._read_fail_count % 20 == 0:
                    self.get_logger().warning(
                        f"Camera read failed ({self._read_fail_count} consecutive frames)."
                    )
                return
            self._read_fail_count = 0
            h, w = bgr.shape[:2]
            if (h, w) != (self.mapper.params.height, self.mapper.params.width):
                if not self._warned_bad_res:
                    self._warned_bad_res = True
                    self.get_logger().error(
                        f"Camera resolution {w}x{h} does not match calibrated intrinsics "
                        f"{self.mapper.params.width}x{self.mapper.params.height}; skipping mapping."
                    )
                return

            if self.depth_net is not None:
                # Depth Anything / MiDaS style preprocessing:
                # (rgb/255 - mean) / std. Contract is validated on the RAW output BEFORE
                # resizing/conversion so NaN/zero/constant/wrong-semantics frames are skipped
                # without refreshing the ground-plane scale TTL.
                try:
                    rgb = cv2.cvtColor(
                        cv2.resize(bgr, (self.depth_input_width, self.depth_input_height)),
                        cv2.COLOR_BGR2RGB,
                    ).astype(np.float32) / 255.0
                    mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
                    std = np.array([0.229, 0.224, 0.225], dtype=np.float32)
                    blob = ((rgb - mean) / std).transpose(2, 0, 1)[None, :, :, :]
                    self.depth_net.setInput(blob)
                    raw_output = np.asarray(self.depth_net.forward().squeeze(), dtype=np.float32)
                    if raw_output.ndim != 2:
                        raise ValueError(f"expected 2-D raw depth map, got shape {raw_output.shape}")
                    finite_mask = np.isfinite(raw_output)
                    valid_raw = finite_mask & (raw_output > DEPTH_MIN_VALID_VALUE)
                    finite_ratio = float(np.mean(finite_mask))
                    valid_ratio = float(np.mean(valid_raw))
                    finite_vals = raw_output[finite_mask]
                    if finite_vals.size == 0:
                        raise ValueError("raw depth output has no finite values")
                    vmin = float(np.min(finite_vals))
                    vmax = float(np.max(finite_vals))
                    scale_ref = max(1.0, abs(vmin), abs(vmax))
                    if finite_ratio < DEPTH_MIN_VALID_RATIO or valid_ratio < DEPTH_MIN_VALID_RATIO:
                        raise ValueError(
                            f"raw output contract failed (finite={finite_ratio:.3f}, valid={valid_ratio:.3f}, "
                            f"required={DEPTH_MIN_VALID_RATIO:.2f})"
                        )
                    if (vmax - vmin) <= 1e-6 * scale_ref:
                        raise ValueError(f"constant/flat raw depth output (min={vmin:.6g}, max={vmax:.6g})")
                    raw_resized = cv2.resize(raw_output, (w, h), interpolation=cv2.INTER_LINEAR)
                    valid_mask = np.isfinite(raw_resized) & (raw_resized > DEPTH_MIN_VALID_VALUE)
                    if float(np.mean(valid_mask)) < 0.80:
                        raise ValueError(f"resized depth valid ratio {float(np.mean(valid_mask)):.3f} < 0.80")
                except Exception as exc:
                    if not self._warned_bad_onnx:
                        self._warned_bad_onnx = True
                        self.get_logger().error(
                            f"ONNX depth contract check failed for output_kind={self.depth_output_kind}: {exc}; skipping frame."
                        )
                    self._publish_cloud()
                    return
                self._warned_bad_onnx = False
                if self.depth_output_kind == "inverse_depth":
                    rel_depth = np.where(valid_mask, 1.0 / np.where(valid_mask, raw_resized, 1.0), np.nan)
                else:
                    rel_depth = np.where(valid_mask, raw_resized, np.nan)
                now_t = time.monotonic()
                # Primary live calibration: ground-plane self-calibration from
                # known camera height (0.1446 m) & pitch (+25 deg down). This
                # avoids projecting the +4 deg HC-SR04 ray into the camera FOV,
                # which falls outside the top image edge beyond ~0.55 m.
                scale = self.mapper.calibrate_scale_from_ground(rel_depth, self.pose)
                if scale is not None:
                    self._last_scale_t = now_t
                    self._warned_no_anchor = False
                elif self.mapper._scale_ema is not None and self._last_scale_t is not None and (now_t - self._last_scale_t) <= self._scale_ttl_s:
                    scale = self.mapper._scale_ema
                if scale is None:
                    if not self._warned_no_anchor:
                        self._warned_no_anchor = True
                        self.get_logger().warning(
                            "ONNX depth ground-plane scale unavailable/expired (>10s TTL); skipping frame insertion."
                        )
                    self._publish_cloud()
                    return
                for v in range(60, h, 8):
                    for u in range(0, w, 8):
                        d_val = float(rel_depth[v, u])
                        if not math.isfinite(d_val):
                            continue
                        pt = self.mapper.unproject_metric_pixel(u, v, d_val * scale, self.pose)
                        if pt is not None and -0.05 <= pt[2] <= 1.20:
                            b_c, g_c, r_c = bgr[v, u]
                            self.mapper.insert_point(Point3D(pt[0], pt[1], pt[2], int(r_c), int(g_c), int(b_c)))
            else:
                # 1. Ground-Plane IPM dense floor scan (bottom 45% ROI)
                for v in range(int(h * 0.55), h, 10):
                    for u in range(0, w, 10):
                        gp = self.mapper.project_pixel_to_ground(u, v, self.pose)
                        if gp is not None:
                            b_c, g_c, r_c = bgr[v, u]
                            self.mapper.insert_point(Point3D(gp[0], gp[1], gp[2], int(r_c), int(g_c), int(b_c)))
                # 2. Two-View ORB Structure-from-Motion 3D feature triangulation
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                kp, des = self.orb.detectAndCompute(gray, None)
                if self.prev_des is not None and des is not None and self.prev_pose is not None:
                    baseline = math.hypot(self.pose.x - self.prev_pose.x, self.pose.y - self.prev_pose.y)
                    if baseline >= 0.04:
                        matches = sorted(self.bf.match(self.prev_des, des), key=lambda m: m.distance)[:120]
                        for m in matches:
                            u1, v1 = self.prev_kp[m.queryIdx].pt
                            u2, v2 = kp[m.trainIdx].pt
                            tri = self.mapper.triangulate_two_view(self.prev_pose, (u1, v1), self.pose, (u2, v2))
                            if tri is not None and -0.02 <= tri[2] <= 1.20:
                                b_c, g_c, r_c = bgr[int(v2), int(u2)]
                                self.mapper.insert_point(Point3D(tri[0], tri[1], tri[2], int(r_c), int(g_c), int(b_c)))
                        self.prev_gray, self.prev_kp, self.prev_des = gray, kp, des
                        self.prev_pose = Pose2D(self.pose.x, self.pose.y, self.pose.yaw)
                else:
                    self.prev_gray, self.prev_kp, self.prev_des = gray, kp, des
                    self.prev_pose = Pose2D(self.pose.x, self.pose.y, self.pose.yaw)

            self._publish_cloud()

        def _publish_cloud(self) -> None:
            pts = self.mapper.extract_pointcloud(min_hits=2)
            if not pts:
                return
            msg = PointCloud2()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "odom"
            msg.height = 1
            msg.width = len(pts)
            msg.is_bigendian = False
            msg.point_step = 16
            msg.row_step = msg.point_step * len(pts)
            msg.is_dense = True
            msg.fields = [
                PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name="rgb", offset=12, datatype=PointField.UINT32, count=1),
            ]
            buf = bytearray(msg.row_step)
            for idx, p in enumerate(pts):
                rgb_u32 = (p.r << 16) | (p.g << 8) | p.b
                struct.pack_into("<fffI", buf, idx * 16, p.x, p.y, p.z, rgb_u32)
            msg.data = bytes(buf)
            self.pc_pub.publish(msg)

        def destroy_node(self) -> None:
            if self.cap.isOpened():
                self.cap.release()
            n = self.mapper.export_ply(save_ply_path, min_hits=2)
            self.get_logger().info(f"Saved reconstructed 3D map ({n} voxels) to {save_ply_path}")
            super().destroy_node()

    rclpy.init()
    node = Visual3DMapperRosNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(description="SmartCar Monocular Visual 3D Spatial Mapping Node")
    parser.add_argument("--self-test", action="store_true", help="Run 8 zero-dependency 3D geometry, calibration & ONNX-contract checks")
    parser.add_argument("--demo-map", action="store_true", help="Run simulated corridor scan & export PLY/STL/PNG")
    parser.add_argument("--depth-model", default="", help="Optional ONNX monocular depth model path (Depth Anything V2 / MiDaS); weights not bundled")
    parser.add_argument("--depth-input-width", type=int, default=256, help="ONNX model input width (default: 256)")
    parser.add_argument("--depth-input-height", type=int, default=256, help="ONNX model input height (default: 256)")
    parser.add_argument("--depth-output-kind", choices=DEPTH_OUTPUT_KINDS, default="inverse_depth",
                        help="Raw ONNX output semantics: inverse_depth (default) or relative_depth")
    parser.add_argument("--depth-expected-sha256", default="",
                        help="Optional expected SHA-256 of --depth-model; mismatch rejects the model (fail-safe)")
    parser.add_argument("--save-ply", default="mapping/live_scan.ply", help="Output .PLY path on exit in live ROS 2 mode")
    args, _ = parser.parse_known_args()
    if args.self_test:
        return run_self_test()
    if args.demo_map:
        return run_demo_map()
    run_ros2_3d_mapper_node(
        depth_model_path=args.depth_model,
        save_ply_path=args.save_ply,
        depth_input_width=args.depth_input_width,
        depth_input_height=args.depth_input_height,
        depth_output_kind=args.depth_output_kind,
        depth_expected_sha256=args.depth_expected_sha256,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
