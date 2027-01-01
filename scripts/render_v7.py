#!/usr/bin/env python3
"""Render crisp solid studio Assembly_V7.png and Assembly_Exploded_V7.png (all faces intact, shaded)."""
from pathlib import Path
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from build123d import import_step, export_stl

REPO = Path("/workspace/indoor-scan-drone")
PARTS = REPO / "CAD" / "Parts"
TMP = REPO / "tmp_stl_v7"
CAD = REPO / "CAD"

def load_clean(name):
    out = TMP / f"{name}_render.stl"
    if not out.exists():
        p = import_step(str(PARTS / f"{name}.step"))
        export_stl(p, str(out), tolerance=0.35, angular_tolerance=0.45)
    return trimesh.load(str(out))

m_frame = load_clean("P_Frame_Main_V7")
m_can = load_clean("P_Top_Canopy_V7")
m_can.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
b = m_can.bounds
m_can.apply_translation([-0.5*(b[0][0]+b[1][0]), -0.5*(b[0][1]+b[1][1]), 23.1 - b[0][2]])

m_tray = load_clean("P_Battery_Tray_V7")
bt = m_tray.bounds
m_tray.apply_translation([-0.5*(bt[0][0]+bt[1][0]), -6.0 - 0.5*(bt[0][1]+bt[1][1]), -26.8 - bt[0][2]])

def make_cyl(cx, cy, z0, r, h):
    c = trimesh.creation.cylinder(radius=r, height=h, sections=24)
    c.apply_translation([cx, cy, z0 + h/2])
    return c

def make_box(cx, cy, z0, sx, sy, sz):
    bx = trimesh.creation.box(extents=[sx, sy, sz])
    bx.apply_translation([cx, cy, z0 + sz/2])
    return bx

def render_view(out_path, exploded=False):
    fig = plt.figure(figsize=(11, 8.5), dpi=170, facecolor="#f8fafc")
    ax = fig.add_subplot(111, projection="3d", facecolor="#f8fafc")
    dz_can = 45.0 if exploded else 0.0
    dz_mot = 28.0 if exploded else 0.0
    dz_prop = 52.0 if exploded else 0.0
    dz_fc = 22.0 if exploded else 0.0
    dz_tray = -38.0 if exploded else 0.0
    dz_batt = -18.0 if exploded else 0.0

    def add_mesh(m, base_rgb, dz=0.0, alpha=1.0):
        tris = m.vertices[m.faces].copy()
        if dz != 0.0:
            tris[:, :, 2] += dz
        # Simple Lambert shading from light dir (-0.4, -0.5, 0.77)
        v1 = tris[:, 1] - tris[:, 0]
        v2 = tris[:, 2] - tris[:, 0]
        n = np.cross(v1, v2)
        n_norm = np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        n /= n_norm
        ldir = np.array([-0.42, -0.48, 0.77])
        inten = 0.42 + 0.58 * np.clip(np.abs(n @ ldir), 0.0, 1.0)
        cols = np.clip(np.array(base_rgb)[None, :] * inten[:, None], 0.0, 1.0)
        rgba = np.column_stack([cols, np.full(len(cols), alpha)])
        poly = Poly3DCollection(tris, facecolors=rgba, edgecolors="none")
        ax.add_collection3d(poly)

    add_mesh(m_tray, (0.30, 0.35, 0.42), dz_tray)
    add_mesh(make_box(0, -6, -24.4 + dz_batt, 30, 58, 22), (0.92, 0.74, 0.12))
    add_mesh(m_frame, (0.20, 0.25, 0.32), 0.0)
    add_mesh(make_box(0, 0, 8.0 + dz_fc, 33, 33, 6), (0.12, 0.52, 0.30))
    add_mesh(make_box(0, 48, 2.0 + (18.0 if exploded else 0.0), 17, 29, 14), (0.10, 0.44, 0.24))

    for mx, my in [(54,54),(-54,54),(-54,-54),(54,-54)]:
        for k in range(4):
            a = k * np.pi / 2
            add_mesh(make_cyl(mx + 4.5*np.cos(a), my + 4.5*np.sin(a), 2.0 + (12.0 if exploded else 0.0), 2.5, 3.0), (0.95, 0.95, 0.93))
        add_mesh(make_cyl(mx, my, 5.0 + dz_mot, 8.95, 13.0), (0.62, 0.66, 0.72))
        add_mesh(make_box(mx, my, 19.0 + dz_prop, 76.2, 8.0, 1.2), (0.12, 0.14, 0.18))

    add_mesh(m_can, (0.90, 0.35, 0.16), dz_can)

    ax.set_xlim(-108, 108); ax.set_ylim(-108, 108)
    ax.set_zlim(-72 if exploded else -38, 102 if exploded else 62)
    ax.view_init(elev=30 if not exploded else 25, azim=-40)
    ax.set_box_aspect([1, 1, 0.85 if exploded else 0.50])
    ax.axis("off")

    title = "IndoorScan-30 V7 — Exploded Assembly (3.0 in, Nylon Thermal Isolation)" if exploded else "IndoorScan-30 V7 — 3.0 in Hover-Assisted Scanning Drone"
    ax.set_title(title, fontsize=13, fontweight="bold", pad=8, color="#0f172a")

    if exploded:
        notes = [
            "1. P_Top_Canopy_V7 (orange PLA, prints roof-down, 0 supports)",
            "2. 4x Gemfan Hurricane 3018-2 (76.2 mm bi-blade, 2.5 mm tip gap)",
            "3. 4x T-Motor F1404 3800KV + 3.0 mm Nylon 6/6 thermal spacers (white)",
            "4. SpeedyBee F405 40A AIO + MicoAir MTF-01 Optical Flow/LiDAR (green)",
            "5. P_Frame_Main_V7 (charcoal PLA, 23 mm ducts, 6.6 mm nose tie-arch)",
            "6. Tattu R-Line V5 3S 850 mAh LiPo (yellow) + P_Battery_Tray_V7",
        ]
        fig.text(0.03, 0.03, "\n".join(notes), fontsize=8.5, color="#1e293b",
                 bbox=dict(boxstyle="round,pad=0.5", facecolor="white", edgecolor="#cbd5e1"))
    else:
        spec = "AUW: 257.9 g  |  Hover: 7.6 min (80% DoD)  |  T/W: 3.96x  |  PLA Mount: 32.5 C (<50 C)  |  1 P2S Plate (0 supports)"
        fig.text(0.5, 0.03, spec, ha="center", fontsize=9.5, fontweight="bold", color="#1e293b",
                 bbox=dict(boxstyle="round,pad=0.4", facecolor="white", edgecolor="#cbd5e1"))

    plt.tight_layout()
    plt.savefig(out_path)
    plt.close()

render_view(CAD / "Assembly_V7.png", exploded=False)
render_view(CAD / "Assembly_Exploded_V7.png", exploded=True)
print("Solid shaded renders complete!")
