#!/usr/bin/env python3
"""
IndoorScan-25 — Laptop 3D Wall & Architectural Mesh Reconstruction Pipeline

Takes a scan folder from the drone's microSD card (JPEG frames + poses_tof.csv),
runs COLMAP SfM/MVS, recovers true metric scale from nadir VL53L1X ToF readings,
segments Floor / Ceiling / Vertical Walls via Open3D RANSAC, and exports:
  - room_metric_pointcloud.ply
  - walls_extracted.ply
  - walls_mesh.obj / walls_mesh.glb
  - wall_plan_summary.json

Usage:
  python reconstruct_walls.py --scan_dir ./scan_0001 --out_dir ./out_room
  python reconstruct_walls.py --scan_dir ./scan_0001 --out_dir ./out_room --skip_colmap --fused_ply ./existing.ply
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


def load_tof_csv(csv_path: Path) -> Dict[str, Tuple[float, float, float]]:
    """Return map: frame_name -> (corrected_height_m, roll_deg, pitch_deg)."""
    out: Dict[str, Tuple[float, float, float]] = {}
    if not csv_path.exists():
        return out
    with csv_path.open("r", newline="") as f:
        for row in csv.DictReader(f):
            tof_mm = float(row.get("tof_mm", -1))
            if tof_mm <= 30.0 or tof_mm >= 3900.0:
                continue
            roll = float(row.get("roll_deg", 0.0))
            pitch = float(row.get("pitch_deg", 0.0))
            # Tilt-compensate nadir laser distance to true vertical height above floor
            tilt_cos = math.cos(math.radians(roll)) * math.cos(math.radians(pitch))
            if tilt_cos < 0.7:
                continue
            z_m = (tof_mm / 1000.0) * tilt_cos
            out[row["frame"]] = (z_m, roll, pitch)
    return out


def run_colmap_pipeline(scan_dir: Path, work_dir: Path, use_gpu: bool = True) -> Tuple[Path, Path]:
    """Run COLMAP sequential SfM + dense PatchMatch MVS, returning (sparse_txt_dir, fused_ply)."""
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

    run_cmd([
        "colmap", "feature_extractor",
        "--database_path", str(db_path),
        "--image_path", str(scan_dir),
        "--ImageReader.single_camera", "1",
        "--ImageReader.camera_model", "OPENCV",
        "--SiftExtraction.use_gpu", gpu_flag,
    ])
    run_cmd([
        "colmap", "sequential_matcher",
        "--database_path", str(db_path),
        "--SequentialMatching.overlap", "15",
        "--SequentialMatching.loop_detection", "1",
        "--SiftMatching.use_gpu", gpu_flag,
    ])
    run_cmd([
        "colmap", "mapper",
        "--database_path", str(db_path),
        "--image_path", str(scan_dir),
        "--output_path", str(sparse_dir),
    ])

    model0 = sparse_dir / "0"
    if not model0.exists():
        raise RuntimeError("COLMAP mapper produced no reconstruction (check image overlap & lighting).")

    run_cmd([
        "colmap", "model_converter",
        "--input_path", str(model0),
        "--output_path", str(sparse_txt),
        "--output_type", "TXT",
    ])
    run_cmd([
        "colmap", "image_undistorter",
        "--image_path", str(scan_dir),
        "--input_path", str(model0),
        "--output_path", str(dense_dir),
        "--output_type", "COLMAP",
        "--max_image_size", "1600",
    ])
    run_cmd([
        "colmap", "patch_match_stereo",
        "--workspace_path", str(dense_dir),
        "--workspace_format", "COLMAP",
        "--PatchMatchStereo.geom_consistency", "true",
    ])
    fused_ply = dense_dir / "fused.ply"
    run_cmd([
        "colmap", "stereo_fusion",
        "--workspace_path", str(dense_dir),
        "--workspace_format", "COLMAP",
        "--input_type", "geometric",
        "--output_path", str(fused_ply),
    ])
    return sparse_txt, fused_ply


def parse_colmap_camera_centers(images_txt: Path) -> Dict[str, np.ndarray]:
    """Parse COLMAP images.txt to camera centers C = -R^T * t."""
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
        name = parts[9]
        # Quaternion -> rotation matrix
        R = np.array([
            [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
            [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
            [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy)],
        ])
        t = np.array([tx, ty, tz])
        centers[name] = -R.T @ t
    return centers


def estimate_metric_scale(
    centers: Dict[str, np.ndarray],
    tof_data: Dict[str, Tuple[float, float, float]],
    floor_normal: np.ndarray,
    floor_d: float,
) -> float:
    """
    Match camera heights above the COLMAP floor plane against nadir VL53L1X ToF heights.
    Returns median metric scale factor (meters per COLMAP unit).
    """
    ratios = []
    n_norm = np.linalg.norm(floor_normal)
    for fname, (z_tof_m, _, _) in tof_data.items():
        if fname not in centers:
            continue
        c = centers[fname]
        dist_colmap = abs(float(np.dot(floor_normal, c) + floor_d)) / n_norm
        if dist_colmap > 1e-3:
            ratios.append(z_tof_m / dist_colmap)
    if len(ratios) < 3:
        print("[WARN] Fewer than 3 matched ToF poses; defaulting metric scale = 1.0")
        return 1.0
    scale = float(np.median(ratios))
    print(f"[SCALE] Estimated metric scale from {len(ratios)} ToF-matched frames: {scale:.4f} m/unit")
    return scale


def extract_walls_and_mesh(
    pcd: o3d.geometry.PointCloud,
    out_dir: Path,
    centers: Dict[str, np.ndarray],
    tof_data: Dict[str, Tuple[float, float, float]],
    voxel_m: float = 0.02,
    plane_dist_m: float = 0.03,
    min_plane_pts: int = 800,
    max_planes: int = 12,
) -> None:
    """Align gravity, scale to meters via ToF, extract Floor/Ceiling/Walls via RANSAC, export meshes."""
    pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
    pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))

    # 1. Detect dominant horizontal floor plane first to orient +Z up & recover metric scale
    rem = o3d.geometry.PointCloud(pcd)
    plane_model, inliers = rem.segment_plane(distance_threshold=0.05, ransac_n=3, num_iterations=1500)
    a, b, c, d = plane_model
    n = np.array([a, b, c], dtype=float)
    n /= np.linalg.norm(n)

    # Rotate point cloud so dominant plane normal aligns with +Z
    z_axis = np.array([0.0, 0.0, 1.0])
    v = np.cross(n, z_axis)
    s = np.linalg.norm(v)
    if s > 1e-6:
        k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R_align = np.eye(3) + k + k @ k * ((1.0 - float(np.dot(n, z_axis))) / (s * s))
        pcd.rotate(R_align, center=(0, 0, 0))
        centers = {k_: R_align @ c_ for k_, c_ in centers.items()}

    # Re-fit floor plane in aligned frame & apply metric scale from VL53L1X ToF
    f_model, _ = pcd.segment_plane(distance_threshold=0.05, ransac_n=3, num_iterations=1000)
    scale = estimate_metric_scale(centers, tof_data, np.array(f_model[:3]), float(f_model[3]))
    pcd.scale(scale, center=(0, 0, 0))

    # Downsample to clean metric voxel grid
    pcd = pcd.voxel_down_sample(voxel_size=voxel_m)
    pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_m * 4, max_nn=30))
    o3d.io.write_point_cloud(str(out_dir / "room_metric_pointcloud.ply"), pcd)

    # 2. Iterative RANSAC plane extraction -> Floor, Ceiling, Vertical Walls
    remaining = o3d.geometry.PointCloud(pcd)
    wall_clouds = []
    wall_summary = []

    for idx in range(max_planes):
        if len(remaining.points) < min_plane_pts:
            break
        model, inliers = remaining.segment_plane(
            distance_threshold=plane_dist_m, ransac_n=3, num_iterations=1500
        )
        if len(inliers) < min_plane_pts:
            break

        plane_pc = remaining.select_by_index(inliers)
        remaining = remaining.select_by_index(inliers, invert=True)

        normal = np.array(model[:3], dtype=float)
        normal /= np.linalg.norm(normal)
        pts = np.asarray(plane_pc.points)
        bbox = plane_pc.get_axis_aligned_bounding_box()
        ext = bbox.get_extent()

        # Classify plane by verticality (|nz| < 0.25 => vertical wall; |nz| > 0.85 => floor/ceiling)
        if abs(normal[2]) < 0.25:
            kind = "wall"
            plane_pc.paint_uniform_color([0.15, 0.55, 0.90])
        elif abs(normal[2]) > 0.85:
            kind = "floor_or_ceiling"
            plane_pc.paint_uniform_color([0.65, 0.70, 0.75])
        else:
            kind = "sloped_surface"
            plane_pc.paint_uniform_color([0.90, 0.55, 0.20])

        wall_clouds.append(plane_pc)
        wall_summary.append({
            "plane_id": idx + 1,
            "type": kind,
            "num_points": int(len(pts)),
            "normal": [round(float(x), 4) for x in normal],
            "bbox_min_m": [round(float(x), 3) for x in bbox.min_bound],
            "bbox_max_m": [round(float(x), 3) for x in bbox.max_bound],
            "extent_m": [round(float(x), 3) for x in ext],
        })

    if not wall_clouds:
        raise RuntimeError("No architectural planes met min_plane_pts threshold.")

    combined = wall_clouds[0]
    for wc in wall_clouds[1:]:
        combined += wc
    o3d.io.write_point_cloud(str(out_dir / "walls_extracted.ply"), combined)

    # 3. Surface mesh reconstruction (Screened Poisson + low-density trim)
    combined.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_m * 5, max_nn=30))
    mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(combined, depth=8)
    densities = np.asarray(densities)
    mesh.remove_vertices_by_mask(densities < np.quantile(densities, 0.08))
    mesh.compute_vertex_normals()

    o3d.io.write_triangle_mesh(str(out_dir / "walls_mesh.obj"), mesh)
    o3d.io.write_triangle_mesh(str(out_dir / "walls_mesh.glb"), mesh)

    summary_path = out_dir / "wall_plan_summary.json"
    summary_path.write_text(json.dumps({
        "metric_scale_m_per_unit": round(scale, 5),
        "voxel_size_m": voxel_m,
        "planes": wall_summary,
    }, indent=2))
    print(f"[DONE] Extracted {len(wall_summary)} architectural planes -> {out_dir}")


def main() -> None:
    ap = argparse.ArgumentParser(description="IndoorScan-25 COLMAP + ToF Metric Wall/Mesh Pipeline")
    ap.add_argument("--scan_dir", type=Path, required=True, help="Folder containing frame_*.jpg and poses_tof.csv")
    ap.add_argument("--out_dir", type=Path, required=True, help="Output directory for meshes & summary")
    ap.add_argument("--no_gpu", action="store_true", help="Disable CUDA in COLMAP")
    ap.add_argument("--skip_colmap", action="store_true", help="Skip COLMAP and load --fused_ply directly")
    ap.add_argument("--fused_ply", type=Path, default=None, help="Existing dense PLY when --skip_colmap is set")
    ap.add_argument("--voxel_m", type=float, default=0.02, help="Metric voxel downsample size (m)")
    args = ap.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    tof_data = load_tof_csv(args.scan_dir / "poses_tof.csv")
    print(f"[INFO] Loaded {len(tof_data)} valid ToF altitude rows from poses_tof.csv")

    if args.skip_colmap:
        if args.fused_ply is None or not args.fused_ply.exists():
            raise ValueError("--fused_ply must point to an existing .ply file when using --skip_colmap")
        fused_ply = args.fused_ply
        centers: Dict[str, np.ndarray] = {}
    else:
        sparse_txt, fused_ply = run_colmap_pipeline(args.scan_dir, args.out_dir / "colmap_work", use_gpu=not args.no_gpu)
        centers = parse_colmap_camera_centers(sparse_txt / "images.txt")

    pcd = o3d.io.read_point_cloud(str(fused_ply))
    extract_walls_and_mesh(pcd, args.out_dir, centers, tof_data, voxel_m=args.voxel_m)


if __name__ == "__main__":
    main()
