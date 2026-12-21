#!/usr/bin/env python3
"""
Studio-Lit Vector/Mesh Renderer for IndoorScan-25 Rev 4
Renders directly from the verified Rev 4 STLs (tmp_render_stl & tmp_stl):
  1. docs/assembly_iso.png       (3/4 studio hero view + bottom bionic view)
  2. CAD/Assembly_Exploded.png   (exploded technical view calling out snap-fits vs 20 bolts)
  3. docs/assembly_steps.png     (6-step snap-fit build flow + single-plate P2S 256x256 layout)
"""

from pathlib import Path
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Rectangle

REPO_ROOT = Path("/workspace/indoor-scan-drone")
RENDER_STL = REPO_ROOT / "tmp_render_stl"
STL_TMP = REPO_ROOT / "tmp_stl"
DOCS_DIR = REPO_ROOT / "docs"
CAD_DIR = REPO_ROOT / "CAD"

COLORS = {
    "P_Frame_Main":      np.array([0.22, 0.26, 0.33]),  # Matte carbon-slate PLA
    "P_Top_Canopy":      np.array([0.07, 0.68, 0.90]),  # Sleek aero cyan PLA
    "P_Camera_Clip":     np.array([0.96, 0.56, 0.14]),  # Accent orange PLA
    "P_Battery_Tray":    np.array([0.28, 0.32, 0.39]),  # Dark titanium-slate PLA
    "E_AIO_FC":          np.array([0.12, 0.45, 0.24]),  # PCB green
    "E_MicoAir_MTF01":   np.array([0.16, 0.18, 0.22]),  # Sensor matte black
    "E_XIAO_ESP32S3":    np.array([0.15, 0.20, 0.28]),  # Dark PCB
    "E_OV2640":          np.array([0.10, 0.10, 0.12]),  # Camera black
    "E_HappyModel_EP2":  np.array([0.82, 0.22, 0.22]),  # Red ceramic/PCB
    "E_LiPo_3S":         np.array([0.86, 0.72, 0.14]),  # Tattu yellow/gold wrap
    "E_Motors":          np.array([0.68, 0.72, 0.78]),  # Brushed aluminum
    "E_Props":           np.array([0.12, 0.14, 0.18]),  # Smoke polycarbonate
    "H_Bolts":           np.array([0.82, 0.85, 0.90]),  # Stainless steel
    "H_Washers":         np.array([0.75, 0.78, 0.84]),
    "H_Inserts":         np.array([0.88, 0.68, 0.22]),  # Brass
}


def load_meshes():
    meshes = {}
    for name in COLORS:
        p = RENDER_STL / f"{name}.stl"
        if p.exists():
            m = trimesh.load_mesh(p)
            meshes[name] = m
    return meshes


def project_and_shade(ax, items, elev=28.0, azim=-40.0, bg="#0F141B", zoom=1.05):
    """Painter's-algorithm shaded 3D mesh renderer with crisp studio key + rim lighting."""
    el = np.radians(elev)
    az = np.radians(azim)

    # Camera basis vectors
    cam_dir = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    up_world = np.array([0.0, 0.0, 1.0]) if abs(elev) < 88.0 else np.array([0.0, 1.0, 0.0])
    right = np.cross(up_world, cam_dir)
    right /= np.linalg.norm(right)
    up = np.cross(cam_dir, right)
    up /= np.linalg.norm(up)

    # Key light (upper-left-front) + cool fill light
    l_key = np.array([0.45, -0.35, 0.82])
    l_key /= np.linalg.norm(l_key)
    l_fill = np.array([-0.6, 0.5, 0.35])
    l_fill /= np.linalg.norm(l_fill)

    all_polys = []
    all_depths = []
    all_colors = []

    for name, mesh, offset, alpha in items:
        V = mesh.vertices + np.asarray(offset, dtype=np.float64)
        F = mesh.faces
        N = mesh.face_normals

        # Backface culling for crisp speed & clean silhouettes
        facing = N @ cam_dir
        vis = facing > -0.08
        if not np.any(vis):
            continue
        F_v = F[vis]
        N_v = N[vis]

        tris = V[F_v]  # (M, 3, 3)
        px = tris @ right
        py = tris @ up
        pz = tris @ cam_dir

        polys_2d = np.stack([px, py], axis=-1)
        depths = pz.mean(axis=1)

        # Studio Blinn-Phong shading
        base = COLORS.get(name, np.array([0.6, 0.6, 0.6]))
        diff_key = np.clip(N_v @ l_key, 0.0, 1.0)
        diff_fill = np.clip(N_v @ l_fill, 0.0, 1.0)
        h_vec = l_key + cam_dir
        h_vec /= np.linalg.norm(h_vec)
        spec = np.clip(N_v @ h_vec, 0.0, 1.0) ** 18

        lum = 0.24 + 0.62 * diff_key + 0.22 * diff_fill
        rgb = np.clip(base[None, :] * lum[:, None] + 0.22 * spec[:, None], 0.0, 1.0)
        rgba = np.concatenate([rgb, np.full((len(rgb), 1), alpha)], axis=1)

        all_polys.append(polys_2d)
        all_depths.append(depths)
        all_colors.append(rgba)

    if not all_polys:
        return
    polys = np.concatenate(all_polys, axis=0)
    depths = np.concatenate(all_depths, axis=0)
    colors = np.concatenate(all_colors, axis=0)

    order = np.argsort(depths)
    polys = polys[order]
    colors = colors[order]

    pc = PolyCollection(polys, facecolors=colors, edgecolors="none", antialiased=False)
    ax.add_collection(pc)

    xmin, xmax = polys[:, :, 0].min(), polys[:, :, 0].max()
    ymin, ymax = polys[:, :, 1].min(), polys[:, :, 1].max()
    cx, cy = 0.5 * (xmin + xmax), 0.5 * (ymin + ymax)
    span = max(xmax - xmin, ymax - ymin) * 0.5 * zoom
    ax.set_xlim(cx - span, cx + span)
    ax.set_ylim(cy - span, cy + span)
    ax.set_aspect("equal")
    ax.set_facecolor(bg)
    ax.axis("off")


def render_hero_iso(meshes):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15.0, 7.6), dpi=180, facecolor="#0F141B",
                                   gridspec_kw={"width_ratios": [1.35, 1.0]})
    fig.suptitle(
        "IndoorScan-25 Rev 4 — Generative Organic Hover-Assisted Drone (SIMP Bionic Airframe + Toolless Snap-Fits)",
        color="#F3F6FA", fontsize=13.5, fontweight="bold", y=0.96
    )

    items_all = [(k, m, [0, 0, 0], 0.88 if k == "E_Props" else 1.0) for k, m in meshes.items()]
    project_and_shade(ax1, items_all, elev=27.0, azim=-48.0, zoom=1.10)
    ax1.set_title("3/4 Aero Hero View (Sculpted Ducts + Teardrop Canopy + 10° Nose Cam)",
                  color="#DCE5F0", fontsize=10.5, fontweight="bold", pad=6)

    # Top-down / isometric bionic frame view without canopy so Finn sees the SIMP arches & pockets!
    items_frame = [(k, m, [0, 0, 0], 1.0) for k, m in meshes.items() if k in ("P_Frame_Main", "E_AIO_FC", "E_MicoAir_MTF01", "E_HappyModel_EP2", "E_Motors", "H_Inserts")]
    project_and_shade(ax2, items_frame, elev=62.0, azim=-90.0, zoom=1.08)
    ax2.set_title("SIMP Bionic Airframe Core (Curved Side/Rear Arches + Armored MTF-01 Bay)",
                  color="#DCE5F0", fontsize=10.5, fontweight="bold", pad=6)

    fig.text(0.5, 0.025,
             "Bambu P2S Single-Plate PLA (~77.4 g, 0 Supports)  |  14/14 Solid Checks: 0.000 mm³  |  20 Bolts / 4 Inserts / 4 Washers (-41% Bolts, -78% Inserts vs Rev 3)",
             ha="center", color="#00E5FF", fontsize=9.8, fontweight="bold")

    plt.tight_layout(rect=[0, 0.05, 1, 0.93])
    out = DOCS_DIR / "assembly_iso.png"
    fig.savefig(out, dpi=180, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"Saved {out}")


def render_exploded(meshes):
    fig, ax = plt.subplots(figsize=(13.5, 10.5), dpi=180, facecolor="#0F141B")
    fig.suptitle(
        "IndoorScan-25 Rev 4 — Exploded Assembly (5 Toolless Snap-Fit Joints + Only 20 Bolts / 4 Inserts)",
        color="#F3F6FA", fontsize=13.5, fontweight="bold", y=0.965
    )

    offsets = {
        "P_Top_Canopy":     [0, 0,  68],
        "P_Camera_Clip":    [0, 14, 72],
        "E_OV2640":         [0, 18, 60],
        "E_XIAO_ESP32S3":   [0, 0,  46],
        "E_Props":          [0, 0,  34],
        "E_AIO_FC":         [0, 0,  22],
        "H_Washers":        [0, 0,  28],
        "H_Bolts":          [0, 0,   0],
        "H_Inserts":        [0, 0,  10],
        "E_MicoAir_MTF01":  [0, 0,  26],
        "E_HappyModel_EP2": [0, 0,  18],
        "E_Motors":         [0, 0,  12],
        "P_Frame_Main":     [0, 0,   0],
        "P_Battery_Tray":   [0, 0, -34],
        "E_LiPo_3S":        [0, 0, -56],
    }
    items = [(k, meshes[k], offsets[k], 0.85 if k == "E_Props" else 1.0) for k in offsets if k in meshes]
    project_and_shade(ax, items, elev=22.0, azim=-38.0, zoom=1.18)

    # Clean non-overlapping engineering callouts (Cyan = Snap-Fit, Gold = Bolted)
    callouts = [
        (0.03, 0.86, "SNAP-FIT #1: P_Top_Canopy\n4x toolless latches + 45° rear arch\n(squeeze & lift for USB-C/SD)", "#00E5FF"),
        (0.71, 0.86, "SNAP-FIT #2: OV2640 + P_Camera_Clip\n10° downward nose hood + XY-flex clip\n(0 bolts, 0 inserts)", "#00E5FF"),
        (0.03, 0.65, "SNAP-FIT #3: MicoAir MTF-01 Bay\nArmored nose cradle, 2 locating pins,\n2 compliant clips + nadir FoV window", "#00E5FF"),
        (0.71, 0.63, "BOLTED #1: SpeedyBee F405 AIO\n4x M2x8 SHCS + 4x M2 washers\n4x M2x4x3.2 brass inserts (Ø3.20 mm)", "#FFB703"),
        (0.03, 0.42, "SNAP-FIT #4: HappyModel EP2 RX\nBuilt-in rear slide-in retention slot\n(0 bolts, ceramic antenna upright)", "#00E5FF"),
        (0.71, 0.39, "BOLTED #2: 4x T-Motor M1103 8000KV\n16x M2x4 SHCS (4-hole Ø9.0 mm)\nØ4.80 mm circlip clearance bore", "#FFB703"),
        (0.03, 0.14, "SNAP-FIT #5: P_Battery_Tray + Skids\n4x positive-locking snap tabs + 15 mm\nVelcro strap backup (0 M3 bolts/inserts!)", "#00E5FF"),
        (0.71, 0.14, "HARDWARE SUMMARY (Rev 3 -> Rev 4)\nBolts:   34 -> 20 (-41%)\nInserts: 18 ->  4 (-78%)\nWashers: 14 ->  4 (-71%)", "#8AC926"),
    ]
    for x, y, txt, col in callouts:
        ax.text(x, y, txt, transform=ax.transAxes, color="#F3F6FA", fontsize=8.4, family="monospace",
                bbox=dict(facecolor="#151C26", alpha=0.92, edgecolor=col, lw=1.3, pad=5))

    plt.tight_layout(rect=[0, 0.01, 1, 0.94])
    out = CAD_DIR / "Assembly_Exploded.png"
    fig.savefig(out, dpi=180, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"Saved {out}")


def render_steps_and_plate(meshes):
    fig, axes = plt.subplots(2, 3, figsize=(15.0, 9.6), dpi=180, facecolor="#0F141B")
    fig.suptitle(
        "IndoorScan-25 Rev 4 — 6-Step Toolless Snap-Fit Assembly & Single-Plate Bambu P2S Layout",
        color="#F3F6FA", fontsize=13.5, fontweight="bold", y=0.965
    )

    # Panel 1: Single-Plate Bambu P2S 256x256 mm Bed Layout
    ax0 = axes[0, 0]
    ax0.set_facecolor("#151C26")
    ax0.set_title("Step 1: Print All 4 Parts on ONE P2S Plate", color="#00E5FF", fontsize=10, fontweight="bold")
    ax0.add_patch(Rectangle((0, 0), 256, 256, fill=True, facecolor="#1B2430", edgecolor="#00E5FF", lw=1.8))
    plate_cfg = [
        ("P_Frame_Main",   (98.0, 128.0), "#78909C"),
        ("P_Top_Canopy",   (216.0, 88.0), "#00E5FF"),
        ("P_Battery_Tray", (218.0, 188.0), "#90A4AE"),
        ("P_Camera_Clip",  (216.0, 32.0), "#FF9800"),
    ]
    for pname, (tx, ty), col in plate_cfg:
        m = trimesh.load_mesh(STL_TMP / f"{pname}.stl")
        b = m.bounds
        cx, cy = 0.5*(b[0][0]+b[1][0]), 0.5*(b[0][1]+b[1][1])
        v = m.vertices.copy()
        v[:, 0] += tx - cx
        v[:, 1] += ty - cy
        # Plot downsampled 2D footprint points cleanly
        pts = v[::max(1, len(v)//3000), :2]
        ax0.scatter(pts[:, 0], pts[:, 1], s=0.6, c=col, alpha=0.75)
        ax0.text(tx, ty, pname.replace("P_", ""), color="#FFFFFF", fontsize=7.5, ha="center", va="center",
                 fontweight="bold", bbox=dict(facecolor="#0F141B", alpha=0.72, edgecolor="none", pad=1.5))
    ax0.set_xlim(-8, 264)
    ax0.set_ylim(-8, 264)
    ax0.set_aspect("equal")
    ax0.set_xlabel("Bambu P2S Bed X (0–256 mm) | Supports: OFF", color="#9AA7B8", fontsize=8)
    ax0.tick_params(colors="#9AA7B8", labelsize=7.5)

    # Panels 2..6: Progressive 3D assembly views
    steps = [
        (axes[0, 1], "Step 2: Press 4x M2 Inserts & Bolt FC",
         ["P_Frame_Main", "H_Inserts", "E_AIO_FC", "H_Washers"], 34, -45),
        (axes[0, 2], "Step 3: Bolt 4x M1103 Motors (16x M2x4)",
         ["P_Frame_Main", "E_AIO_FC", "E_Motors", "H_Bolts"], 32, -45),
        (axes[1, 0], "Step 4: Snap-In MTF-01 & Slide-In EP2",
         ["P_Frame_Main", "E_AIO_FC", "E_Motors", "E_MicoAir_MTF01", "E_HappyModel_EP2"], 38, -50),
        (axes[1, 1], "Step 5: Snap-On Battery Tray + 3S Strap",
         ["P_Frame_Main", "P_Battery_Tray", "E_LiPo_3S", "E_AIO_FC", "E_Motors"], 18, -38),
        (axes[1, 2], "Step 6: Snap Camera Clip, Canopy & Props",
         list(COLORS.keys()), 26, -45),
    ]
    for ax, title, keys, el, az in steps:
        items = [(k, meshes[k], [0, 0, 0], 0.85 if k == "E_Props" else 1.0) for k in keys if k in meshes]
        project_and_shade(ax, items, elev=el, azim=az, zoom=1.10)
        ax.set_title(title, color="#E6EDF5", fontsize=10, fontweight="bold", pad=5)

    plt.tight_layout(rect=[0, 0.01, 1, 0.935])
    out = DOCS_DIR / "assembly_steps.png"
    fig.savefig(out, dpi=180, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"Saved {out}")


def main():
    meshes = load_meshes()
    render_hero_iso(meshes)
    render_exploded(meshes)
    render_steps_and_plate(meshes)


if __name__ == "__main__":
    main()
