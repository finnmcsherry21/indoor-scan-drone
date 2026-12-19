#!/usr/bin/env python3
"""
IndoorScan-25 (Rev 3) — Laptop 3D Wall & Architectural Mesh Reconstruction Pipeline

Reads a scan folder from the drone's microSD (JPEG frames + poses_mavlink.csv),
runs COLMAP SfM/MVS, recovers true metric scale from MTF-01 nadir LiDAR range_m
(and ArduPilot EKF3 LOCAL_POSITION_NED), segments Floor / Ceiling / Vertical Walls
via Open3D RANSAC, and exports .ply / .obj / .glb meshes + wall_plan_summary.json.

Usage:
  python reconstruct_walls.py --scan_dir ./scan_0001 --out_dir ./out_room
"""

import argparse
import csv
import json
import math
import shutil
import subprocess
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
import open3d as o3d


def run_cmd(cmd: List[str]) -> None:
    print("[CMD]", " ".join(cmd))
    subprocess.run(cmd, check=True)


def load_pose_csv(scan_dir: Path) -> Dict[str, Tuple[float, float, float]]:
    """Return map: frame_name -> (tilt_corrected_height_m, roll_deg, pitch_deg).
    Supports Rev 3 poses_mavlink.csv (range_m / z_ned_m) and legacy poses_tof.csv (tof_mm)."""
    csv_path = scan_dir / "poses_mavlink.csv"
    if not csv_path.exists():
        csv_path = scan_dir / "poses_tof.csv"
    out: Dict[str, Tuple[float, float, float]] = {}
    if not csv_path.exists():
        return out
    with csv_path.open("r", newline="") as f:
        for row in csv.DictReader(f):
            roll = float(row.get("roll_deg", 0.0))
            pitch = float(row.get("pitch_deg", 0.0))
            tilt_cos = math.cos(math.radians(roll)) * math.cos(math.radians(pitch))
            if tilt_cos < 0.7:
                continue
            if "range_m" in row and float(row["range_m"]) > 0.05:
                z_m = float(row["range_m"]) * tilt_cos
            elif "z_ned_m" in row and abs(float(row["z_ned_m"])) > 0.05:
                z_m = abs(float(row["z_ned_m"]))
            elif "tof_mm" in row and 30.0 < float(row["tof_mm"]) < 3900.0:
                z_m = (float(row["tof_mm"]) / 1000.0) * tilt_cos
            else:
                continue
            out[row["frame"]] = (z_m, roll, pitch)
    return out


def run_colmap_pipeline(scan_dir: Path, work_dir: Path, use_gpu: bool = True) -> Tuple[Path, Path]:
    if shutil.which("colmap") is None:
        raise RuntimeError(
            "COLMAP binary not found on PATH. Install COLMAP (https://colmap.github.io/install.html) "
            "or pass --skip_colmap --fused_ply <path>."
        )
    db_path = work_dir / "database.db"
    sparse_dir = work_dir / "sparse"
    sparse_txt = work_dir / "sparse_txt"
    dense_dir = work_dir / "dense"
    for d in (sparse_dir, sparse_txt, dense_dir):
        d.mkdir(parents=True, exist_ok=True)
    gpu_flag = "1" if use_gpu else "0"

    run_cmd(["colmap", "feature_extractor", "--database_path", str(db_path), "--image_path", str(scan_dir),
             "--ImageReader.single_camera", "1", "--ImageReader.camera_model", "OPENCV", "--SiftExtraction.use_gpu", gpu_flag])
    run_cmd(["colmap", "sequential_matcher", "--database_path", str(db_path),
             "--SequentialMatching.overlap", "15", "--SequentialMatching.loop_detection", "1", "--SiftMatching.use_gpu", gpu_flag])
    run_cmd(["colmap", "mapper", "--database_path", str(db_path), "--image_path", str(scan_dir), "--output_path", str(sparse_dir)])

    model0 = sparse_dir / "0"
    if not model0.exists():
        raise RuntimeError("COLMAP mapper produced no reconstruction (check image overlap & lighting).")

    run_cmd(["colmap", "model_converter", "--input_path", str(model0), "--output_path", str(sparse_txt), "--output_type", "TXT"])
    run_cmd(["colmap", "image_undistorter", "--image_path", str(scan_dir), "--input_path", str(model0),
             "--output_path", str(dense_dir), "--output_type", "COLMAP", "--max_image_size", "1600"])
    run_cmd(["colmap", "patch_match_stereo", "--workspace_path", str(dense_dir), "--workspace_format", "COLMAP",
             "--PatchMatchStereo.geom_consistency", "true"])
    fused_ply = dense_dir / "fused.ply"
    run_cmd(["colmap", "stereo_fusion", "--workspace_path", str(dense_dir), "--workspace_format", "COLMAP",
             "--input_type", "geometric", "--output_path", str(fused_ply)])
    return sparse_txt, fused_ply


def parse_colmap_camera_centers(images_txt: Path) -> Dict[str, np.ndarray]:
    centers: Dict[str, np.ndarray] = {}
    if not images_txt.exists():
        return centers
    lines = [l.strip() for l in images_txt.read_text().splitlines() if l.strip() and not l.startswith("#")]
    for i in range(0, len(lines), 2):
        parts = lines[i].split()
        if len(parts) < 10:
            continue
        qw, qx, qy, qz = map(float, parts[1:5])
        tx, ty, tz = map(float, parts[5:8])
        R = np.array([
            [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
            [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
            [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy)],
        ])
        centers[parts[9]] = -R.T @ np.array([tx, ty, tz])
    return centers


def estimate_metric_scale(centers: Dict[str, np.ndarray], pose_data: Dict[str, Tuple[float, float, float]],
                          floor_normal: np.ndarray, floor_d: float) -> float:
    ratios = []
    n_norm = np.linalg.norm(floor_normal)
    for fname, (z_m, _, _) in pose_data.items():
        if fname not in centers:
            continue
        dist_colmap = abs(float(np.dot(floor_normal, centers[fname]) + floor_d)) / n_norm
        if dist_colmap > 1e-3:
            ratios.append(z_m / dist_colmap)
    if len(ratios) < 3:
        print("[WARN] Fewer than 3 matched LiDAR poses; defaulting metric scale = 1.0")
        return 1.0
    scale = float(np.median(ratios))
    print(f"[SCALE] Metric scale from {len(ratios)} MTF-01 LiDAR-matched frames: {scale:.4f} m/unit")
    return scale


def extract_walls_and_mesh(pcd: o3d.geometry.PointCloud, out_dir: Path, centers: Dict[str, np.ndarray],
                           pose_data: Dict[str, Tuple[float, float, float]], voxel_m: float = 0.02,
                           plane_dist_m: float = 0.03, min_plane_pts: int = 800, max_planes: int = 12) -> None:
    pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
    pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))

    plane_model, _ = pcd.segment_plane(distance_threshold=0.05, ransac_n=3, num_iterations=1500)
    n = np.array(plane_model[:3], dtype=float)
    n /= np.linalg.norm(n)
    z_axis = np.array([0.0, 0.0, 1.0])
    v = np.cross(n, z_axis)
    s = np.linalg.norm(v)
    if s > 1e-6:
        k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R_align = np.eye(3) + k + k @ k * ((1.0 - float(np.dot(n, z_axis))) / (s * s))
        pcd.rotate(R_align, center=(0, 0, 0))
        centers = {k_: R_align @ c_ for k_, c_ in centers.items()}

    f_model, _ = pcd.segment_plane(distance_threshold=0.05, ransac_n=3, num_iterations=1000)
    scale = estimate_metric_scale(centers, pose_data, np.array(f_model[:3]), float(f_model[3]))
    pcd.scale(scale, center=(0, 0, 0))
    pcd = pcd.voxel_down_sample(voxel_size=voxel_m)
    pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_m * 4, max_nn=30))
    o3d.io.write_point_cloud(str(out_dir / "room_metric_pointcloud.ply"), pcd)

    remaining = o3d.geometry.PointCloud(pcd)
    wall_clouds, wall_summary = [], []
    for idx in range(max_planes):
        if len(remaining.points) < min_plane_pts:
            break
        model, inliers = remaining.segment_plane(distance_threshold=plane_dist_m, ransac_n=3, num_iterations=1500)
        if len(inliers) < min_plane_pts:
            break
        plane_pc = remaining.select_by_index(inliers)
        remaining = remaining.select_by_index(inliers, invert=True)
        normal = np.array(model[:3], dtype=float)
        normal /= np.linalg.norm(normal)
        bbox = plane_pc.get_axis_aligned_bounding_box()
        if abs(normal[2]) < 0.25:
            kind = "wall"; plane_pc.paint_uniform_color([0.15, 0.55, 0.90])
        elif abs(normal[2]) > 0.85:
            kind = "floor_or_ceiling"; plane_pc.paint_uniform_color([0.65, 0.70, 0.75])
        else:
            kind = "sloped_surface"; plane_pc.paint_uniform_color([0.90, 0.55, 0.20])
        wall_clouds.append(plane_pc)
        wall_summary.append({
            "plane_id": idx + 1, "type": kind, "num_points": int(len(plane_pc.points)),
            "normal": [round(float(x), 4) for x in normal],
            "bbox_min_m": [round(float(x), 3) for x in bbox.min_bound],
            "bbox_max_m": [round(float(x), 3) for x in bbox.max_bound],
            "extent_m": [round(float(x), 3) for x in bbox.get_extent()],
        })

    if not wall_clouds:
        raise RuntimeError("No architectural planes met min_plane_pts threshold.")
    combined = wall_clouds[0]
    for wc in wall_clouds[1:]:
        combined += wc
    o3d.io.write_point_cloud(str(out_dir / "walls_extracted.ply"), combined)

    combined.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_m * 5, max_nn=30))
    mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(combined, depth=8)
    mesh.remove_vertices_by_mask(np.asarray(densities) < np.quantile(np.asarray(densities), 0.08))
    mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh(str(out_dir / "walls_mesh.obj"), mesh)
    o3d.io.write_triangle_mesh(str(out_dir / "walls_mesh.glb"), mesh)
    (out_dir / "wall_plan_summary.json").write_text(json.dumps({
        "metric_scale_m_per_unit": round(scale, 5), "voxel_size_m": voxel_m, "planes": wall_summary
    }, indent=2))
    print(f"[DONE] Extracted {len(wall_summary)} architectural planes -> {out_dir}")


def main() -> None:
    ap = argparse.ArgumentParser(description="IndoorScan-25 Rev 3 COLMAP + MTF-01 Metric Wall/Mesh Pipeline")
    ap.add_argument("--scan_dir", type=Path, required=True)
    ap.add_argument("--out_dir", type=Path, required=True)
    ap.add_argument("--no_gpu", action="store_true")
    ap.add_argument("--skip_colmap", action="store_true")
    ap.add_argument("--fused_ply", type=Path, default=None)
    ap.add_argument("--voxel_m", type=float, default=0.02)
    args = ap.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    pose_data = load_pose_csv(args.scan_dir)
    print(f"[INFO] Loaded {len(pose_data)} valid LiDAR/pose rows")
    if args.skip_colmap:
        if args.fused_ply is None or not args.fused_ply.exists():
            raise ValueError("--fused_ply must point to an existing .ply file when --skip_colmap is set")
        fused_ply, centers = args.fused_ply, {}
    else:
        sparse_txt, fused_ply = run_colmap_pipeline(args.scan_dir, args.out_dir / "colmap_work", use_gpu=not args.no_gpu)
        centers = parse_colmap_camera_centers(sparse_txt / "images.txt")
    extract_walls_and_mesh(o3d.io.read_point_cloud(str(fused_ply)), args.out_dir, centers, pose_data, voxel_m=args.voxel_m)


if __name__ == "__main__":
    main()
