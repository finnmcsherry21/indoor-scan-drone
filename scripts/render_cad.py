#!/usr/bin/env python3
"""Render pixel-accurate depth-sorted 3D isometric, exploded, and 4-step assembly schematics from actual CAD STLs."""
import math
from pathlib import Path
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

REPO = Path("/workspace/indoor-scan-drone")
STL_DIR = REPO / "tmp_render_stl"
DOCS = REPO / "docs"
CAD = REPO / "CAD"
DOCS.mkdir(exist_ok=True)

MOTOR_XY = 45.25
FC_R = 18.03
CANOPY_XY = 15.5
BATT_X, BATT_Y = 13.0, 24.0
TOF_Y = 37.0
TOF_DX = 10.16

C_FRAME  = (0.26, 0.31, 0.38)
C_CANOPY = (0.14, 0.54, 0.90)
C_CAM    = (0.96, 0.46, 0.12)
C_BATT_T = (0.36, 0.40, 0.46)
C_PCB    = (0.10, 0.54, 0.26)
C_TOF    = (0.22, 0.28, 0.72)
C_MOTOR  = (0.72, 0.75, 0.79)
C_PROP   = (0.16, 0.17, 0.20)
C_LIPO   = (0.15, 0.15, 0.19)
C_STEEL  = (0.32, 0.35, 0.39)
C_BRASS  = (0.92, 0.70, 0.18)

_CACHE = {}
def load_mesh(name: str, translate=(0, 0, 0), rot_x=0.0, rot_z=0.0) -> trimesh.Trimesh:
    if name not in _CACHE:
        _CACHE[name] = trimesh.load_mesh(str(STL_DIR / f"{name}.stl"))
    m = _CACHE[name].copy()
    if rot_x != 0.0:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_x), [1, 0, 0]))
    if rot_z != 0.0:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_z), [0, 0, 1]))
    if translate != (0, 0, 0):
        m.apply_translation(translate)
    return m

def render_scene(ax, mesh_list, elev=26, azim=-48):
    """Combine all meshes and painter-sort every triangle by camera depth for true 3D occlusion."""
    all_verts = []
    all_rgba = []

    l1 = np.array([0.45, -0.55, 0.70]); l1 /= np.linalg.norm(l1)
    l2 = np.array([-0.55, 0.40, 0.50]); l2 /= np.linalg.norm(l2)

    for mesh, color, alpha in mesh_list:
        verts = mesh.vertices[mesh.faces]
        normals = mesh.face_normals
        i1 = np.clip(normals @ l1, 0.0, 1.0)
        i2 = np.clip(normals @ l2, 0.0, 1.0)
        shade = np.clip(0.36 + 0.52 * i1 + 0.22 * i2, 0.20, 1.05)
        base = np.array(color[:3])
        rgb = np.clip(base[None, :] * shade[:, None], 0.0, 1.0)
        rgba = np.column_stack([rgb, np.full(len(rgb), alpha)])
        all_verts.append(verts)
        all_rgba.append(rgba)

    V = np.concatenate(all_verts, axis=0)
    RGBA = np.concatenate(all_rgba, axis=0)

    # Camera view direction vector in matplotlib 3D
    el = math.radians(elev)
    az = math.radians(azim)
    cam_dir = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    centroids = V.mean(axis=1)
    depths = centroids @ cam_dir
    order = np.argsort(depths)  # back-to-front

    poly = Poly3DCollection(
        V[order],
        facecolors=RGBA[order],
        edgecolors=(0.05, 0.07, 0.10, 0.05),
        linewidths=0.12,
    )
    poly.set_sort_zpos(0)
    ax.add_collection3d(poly)
    ax.view_init(elev=elev, azim=azim)

def set_equal_limits(ax, lim_xy=90, zmin=-26, zmax=54):
    ax.set_xlim(-lim_xy, lim_xy)
    ax.set_ylim(-lim_xy, lim_xy)
    ax.set_zlim(zmin, zmax)
    ax.set_box_aspect([2 * lim_xy, 2 * lim_xy, zmax - zmin])
    ax.set_axis_off()

def assembled_meshes():
    ms = [
        (load_mesh("P_Frame_Main"), C_FRAME, 1.0),
        (load_mesh("P_Top_Canopy"), C_CANOPY, 1.0),
        (load_mesh("P_Camera_Mount"), C_CAM, 1.0),
        (load_mesh("P_Battery_Tray"), C_BATT_T, 1.0),
        (load_mesh("E_AIO_FC_BetaFPV_F4_20A", (0, 0, 8.0)), C_PCB, 1.0),
        (load_mesh("E_XIAO_ESP32S3_Sense", (0, -1.0, 21.5)), C_PCB, 1.0),
        (load_mesh("E_OV2640_Camera", (0, 25.8, 41.2), rot_x=-10), C_LIPO, 1.0),
        (load_mesh("E_VL53L1X_ToF", (0, TOF_Y, -1.6)), C_TOF, 1.0),
        (load_mesh("E_LiPo_2S_650mAh", (0, 0, -10.8)), C_LIPO, 1.0),
    ]
    for mx, my in [(MOTOR_XY, MOTOR_XY), (-MOTOR_XY, MOTOR_XY), (-MOTOR_XY, -MOTOR_XY), (MOTOR_XY, -MOTOR_XY)]:
        ms.append((load_mesh("E_Motor_1103_8000KV", (mx, my, 2.2)), C_MOTOR, 1.0))
        ms.append((load_mesh("E_Prop_2512_3Blade", (mx, my, 12.7)), C_PROP, 0.92))
    for cx, cy in [(CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)]:
        ms.append((load_mesh("H_M2x8_SHCS", (cx, cy, 21.2)), C_STEEL, 1.0))
    for kx in (-8.0, 8.0):
        ms.append((load_mesh("H_M2x6_SHCS", (kx, 21.5, 36.7)), C_STEEL, 1.0))
    return ms

def render_iso():
    fig = plt.figure(figsize=(11.5, 8.2), dpi=180, facecolor="#F7F9FC")
    ax = fig.add_subplot(111, projection="3d", facecolor="#F7F9FC")
    render_scene(ax, assembled_meshes(), elev=26, azim=-38)
    set_equal_limits(ax, lim_xy=84, zmin=-26, zmax=52)

    fig.text(0.03, 0.94, "IndoorScan-25 — 2.5\" Ducted Indoor 3D-Scanning Quadcopter", fontsize=16, fontweight="bold", color="#101828")
    fig.text(0.03, 0.90, "128 mm Wheelbase  |  All-PLA Print (Bambu P2S, 0.4 mm)  |  BetaFPV F4 20A ELRS AIO + XIAO ESP32S3 Sense + VL53L1X ToF  |  ~132 g AUW",
             fontsize=9.3, color="#475467")

    legend_items = [
        (C_FRAME,  "P_Frame_Main (PLA)", 0.03),
        (C_CANOPY, "P_Top_Canopy (PLA)", 0.195),
        (C_CAM,    "P_Camera_Mount (10°)", 0.365),
        (C_BATT_T, "P_Battery_Tray", 0.545),
        (C_PCB,    "AIO FC & XIAO", 0.695),
        (C_TOF,    "VL53L1X ToF", 0.835),
    ]
    for col, lbl, x0 in legend_items:
        fig.patches.append(plt.Rectangle((x0, 0.035), 0.015, 0.022, facecolor=col, edgecolor="#334155", linewidth=0.6, transform=fig.transFigure))
        fig.text(x0 + 0.020, 0.040, lbl, fontsize=8.4, color="#1E293B")

    plt.subplots_adjust(left=0.0, right=1.0, top=0.90, bottom=0.07)
    out = DOCS / "assembly_iso.png"
    fig.savefig(out, dpi=180)
    plt.close(fig)
    print("Saved", out)

def render_exploded():
    fig = plt.figure(figsize=(14, 9.5), dpi=180, facecolor="#FFFFFF")
    ax = fig.add_axes([0.0, 0.03, 0.66, 0.89], projection="3d", facecolor="#FFFFFF")

    Z_CAM_MNT = 82.0
    Z_CANOPY  = 48.0
    Z_XIAO    = 36.0
    Z_FC      = 18.0
    Z_FRAME   = 0.0
    Z_PROPS   = 36.0
    Z_MOTORS  = 18.0
    Z_TOF     = -24.0
    Z_BATT_T  = -42.0
    Z_LIPO    = -68.0

    ms = [
        (load_mesh("P_Camera_Mount", (0, 0, Z_CAM_MNT)), C_CAM, 1.0),
        (load_mesh("E_OV2640_Camera", (0, 25.8, 41.2 + Z_CAM_MNT), rot_x=-10), C_LIPO, 1.0),
        (load_mesh("P_Top_Canopy", (0, 0, Z_CANOPY)), C_CANOPY, 1.0),
        (load_mesh("E_XIAO_ESP32S3_Sense", (0, -1.0, 21.5 + Z_XIAO)), C_PCB, 1.0),
        (load_mesh("E_AIO_FC_BetaFPV_F4_20A", (0, 0, 8.0 + Z_FC)), C_PCB, 1.0),
        (load_mesh("P_Frame_Main", (0, 0, Z_FRAME)), C_FRAME, 1.0),
        (load_mesh("E_VL53L1X_ToF", (0, TOF_Y, -1.6 + Z_TOF)), C_TOF, 1.0),
        (load_mesh("P_Battery_Tray", (0, 0, Z_BATT_T)), C_BATT_T, 1.0),
        (load_mesh("E_LiPo_2S_650mAh", (0, 0, -10.8 + Z_LIPO)), C_LIPO, 1.0),
    ]
    for kx in (-8.0, 8.0):
        ms.append((load_mesh("H_M2x6_SHCS", (kx, 21.5, 36.7 + Z_CAM_MNT + 9)), C_STEEL, 1.0))
        ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (kx, 21.5, 30.0 + Z_CANOPY + 8)), C_BRASS, 1.0))
    for cx, cy in [(CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)]:
        ms.append((load_mesh("H_M2x8_SHCS", (cx, cy, 21.2 + Z_CANOPY + 12)), C_STEEL, 1.0))
        ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (cx, cy, 14.0 + Z_FRAME + 7)), C_BRASS, 1.0))
    for fx, fy in [(FC_R, 0), (-FC_R, 0), (0, FC_R), (0, -FC_R)]:
        ms.append((load_mesh("H_M2x8_SHCS", (fx, fy, 9.9 + Z_FC + 9)), C_STEEL, 1.0))
        ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (fx, fy, 4.0 + Z_FRAME + 7)), C_BRASS, 1.0))
    for mx, my in [(MOTOR_XY, MOTOR_XY), (-MOTOR_XY, MOTOR_XY), (-MOTOR_XY, -MOTOR_XY), (MOTOR_XY, -MOTOR_XY)]:
        ms.append((load_mesh("E_Prop_2512_3Blade", (mx, my, 12.7 + Z_PROPS)), C_PROP, 0.92))
        ms.append((load_mesh("E_Motor_1103_8000KV", (mx, my, 2.2 + Z_MOTORS)), C_MOTOR, 1.0))
        ms.append((load_mesh("H_M2x4_SHCS", (mx, my, -10.0), rot_x=180), C_STEEL, 1.0))
    for tx in (-TOF_DX, TOF_DX):
        ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (tx, TOF_Y, -8.0)), C_BRASS, 1.0))
        ms.append((load_mesh("H_M2x6_SHCS", (tx, TOF_Y, -1.9 + Z_TOF - 10), rot_x=180), C_STEEL, 1.0))
    for bx, by in [(BATT_X, BATT_Y), (-BATT_X, BATT_Y), (-BATT_X, -BATT_Y), (BATT_X, -BATT_Y)]:
        ms.append((load_mesh("H_M3x4x4.2_HeatInsert", (bx, by, -11.0)), C_BRASS, 1.0))
        ms.append((load_mesh("H_M3x8_SHCS", (bx, by, -3.5 + Z_BATT_T - 12), rot_x=180), C_STEEL, 1.0))

    render_scene(ax, ms, elev=18, azim=-40)
    ax.plot([0, 0], [0, 0], [-85, 134], linestyle="--", color="#94A3B8", linewidth=0.9, zorder=1)

    # All 10 callouts cleanly placed outside the silhouette
    callouts = [
        ("1",  (12, 24, 122),  (58, 24, 125)),
        ("2",  (18, 12, 76),   (66, 12, 82)),
        ("3",  (10, 0, 61),    (66, 0, 66)),
        ("4",  (55, 45, 50),   (88, 45, 56)),
        ("5",  (-52, 45, 25),  (-88, 45, 30)),
        ("6",  (-16, -10, 28), (-78, -10, 40)),
        ("7",  (-76, -45, 9),  (-95, -45, 10)),
        ("8",  (14, 37, -26),  (66, 37, -26)),
        ("9",  (18, -22, -52), (66, -22, -52)),
        ("10", (12, -25, -78), (64, -25, -78)),
    ]
    for num, p0, p1 in callouts:
        ax.plot([p0[0], p1[0]], [p0[1], p1[1]], [p0[2], p1[2]], color="#0F172A", linewidth=1.0, zorder=20)
        ax.text(
            p1[0], p1[1], p1[2], num,
            fontsize=8.8, fontweight="bold", color="#FFFFFF", ha="center", va="center",
            bbox=dict(boxstyle="circle,pad=0.25", facecolor="#0F172A", edgecolor="#FFFFFF", linewidth=0.9),
            zorder=25
        )

    set_equal_limits(ax, lim_xy=96, zmin=-90, zmax=136)

    fig.text(0.025, 0.955, "IndoorScan-25 — Exploded Assembly & Hardware Callout", fontsize=15.5, fontweight="bold", color="#0F172A")
    fig.text(0.025, 0.925, "All metric (MMGS)  |  Nominal hardware holes  |  Heat-set inserts: M2 Ø3.20 mm, M3 Ø4.20 mm  |  100% of fasteners from Finn's inventory",
             fontsize=9, color="#475467")

    rx = 0.67
    fig.patches.append(plt.Rectangle((rx - 0.015, 0.05), 0.33, 0.85, facecolor="#F8FAFC", edgecolor="#CBD5E1", linewidth=1.0, transform=fig.transFigure))
    fig.text(rx, 0.865, "PARTS & FASTENER CALLOUTS", fontsize=10.5, fontweight="bold", color="#0F172A")

    items = [
        ("1",  "P_Camera_Mount + OV2640", "2× M2×6 SHCS + 2× M2 washers\ninto 2× M2×4×3.2 inserts (Canopy)"),
        ("2",  "P_Top_Canopy (PLA)", "4× M2×8 SHCS into 4× M2×4×3.2\ninserts on Main Frame pillars"),
        ("3",  "E_XIAO_ESP32S3_Sense", "Snaps in canopy rails; rear USB-C\naccess + 4-wire UART/5V to FC"),
        ("4",  "4× Gemfan 2512 2.5\" Props", "1.5 mm press-fit (2 CW + 2 CCW)"),
        ("5",  "4× 1103 8000KV Motors", "12× M2×4 SHCS (3/motor) from\nbottom of 2.2 mm motor pads"),
        ("6",  "BetaFPV F4 20A ELRS AIO", "4× M2×8 SHCS + 4× M2 washers\ninto 4× M2×4×3.2 inserts (25.5×25.5)"),
        ("7",  "P_Frame_Main (PLA)", "128 mm wheelbase, Ø67.5 mm ducts\n(2.0 mm radial tip clearance)"),
        ("8",  "Adafruit VL53L1X ToF", "2× M2×6 SHCS + 2× M2 washers\ninto 2× M2×4×3.2 inserts (nadir)"),
        ("9",  "P_Battery_Tray / Skids", "4× M3×8 SHCS + 4× M3 washers\ninto 4× M3×4×4.2 inserts (belly)"),
        ("10", "2S 650mAh LiHV (XT30)", "Secured via 15 mm Velcro strap"),
    ]
    y = 0.825
    for num, title, desc in items:
        fig.text(rx, y, f"[{num}] {title}", fontsize=8.6, fontweight="bold", color="#0F172A")
        fig.text(rx + 0.012, y - 0.032, desc, fontsize=7.6, color="#334155", linespacing=1.25)
        y -= 0.068

    fig.patches.append(plt.Rectangle((rx - 0.005, 0.065), 0.31, 0.085, facecolor="#EFF6FF", edgecolor="#93C5FD", linewidth=0.9, transform=fig.transFigure))
    fig.text(rx + 0.005, 0.128, "FASTENER & INSERT TOTALS (ALL IN INVENTORY)", fontsize=8.0, fontweight="bold", color="#1D4ED8")
    fig.text(rx + 0.005, 0.078, "Bolts: 12× M2×4, 4× M2×6, 8× M2×8, 4× M3×8 SHCS\nWashers: 8× M2 flat, 4× M3 flat\nHeat Inserts: 12× M2×4×3.2 (Ø3.20), 4× M3×4×4.2 (Ø4.20)",
             fontsize=7.4, color="#1E3A8A", linespacing=1.35)

    out = CAD / "Assembly_Exploded.png"
    fig.savefig(out, dpi=180)
    plt.close(fig)
    print("Saved", out)

def render_steps():
    fig = plt.figure(figsize=(13, 9), dpi=170, facecolor="#FFFFFF")
    fig.text(0.025, 0.955, "IndoorScan-25 — 4-Step Visual Assembly Sequence", fontsize=15.5, fontweight="bold", color="#0F172A")
    fig.text(0.025, 0.925, "Print all 4 PLA parts flat (0.4 mm nozzle, 4 walls, 25% gyroid, 0 supports)  |  Press inserts at ~225 °C with INCLY M2/M3 tips",
             fontsize=9, color="#475467")

    titles = [
        ("STEP 1: Press 16× Brass Heat-Set Inserts", "12× M2×4×3.2 (4 FC, 4 canopy, 2 ToF, 2 cam) + 4× M3×4×4.2 (belly)"),
        ("STEP 2: Motors, AIO FC & Nadir ToF Sensor", "12× M2×4 (motors), 4× M2×8 + washers (FC), 2× M2×6 + washers (ToF)"),
        ("STEP 3: Battery Tray, XIAO & Top Canopy", "4× M3×8 + washers (tray), seat XIAO in rails, 4× M2×8 (canopy)"),
        ("STEP 4: Camera Mount, Props & 2S Battery", "2× M2×6 + washers (camera), press 2.5\" props (CW/CCW), strap LiHV"),
    ]

    for idx in range(4):
        ax = fig.add_subplot(2, 2, idx + 1, projection="3d", facecolor="#F8FAFC")
        ms = [(load_mesh("P_Frame_Main"), C_FRAME, 1.0)]

        if idx == 0:
            for fx, fy in [(FC_R, 0), (-FC_R, 0), (0, FC_R), (0, -FC_R)]:
                ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (fx, fy, 8.5)), C_BRASS, 1.0))
            for cx, cy in [(CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)]:
                ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (cx, cy, 18.5)), C_BRASS, 1.0))
            for tx in (-TOF_DX, TOF_DX):
                ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (tx, TOF_Y, -4.5)), C_BRASS, 1.0))
            for bx, by in [(BATT_X, BATT_Y), (-BATT_X, BATT_Y), (-BATT_X, -BATT_Y), (BATT_X, -BATT_Y)]:
                ms.append((load_mesh("H_M3x4x4.2_HeatInsert", (bx, by, -4.5)), C_BRASS, 1.0))

        if idx >= 1:
            ms.append((load_mesh("E_AIO_FC_BetaFPV_F4_20A", (0, 0, 8.0)), C_PCB, 1.0))
            ms.append((load_mesh("E_VL53L1X_ToF", (0, TOF_Y, -1.6)), C_TOF, 1.0))
            for mx, my in [(MOTOR_XY, MOTOR_XY), (-MOTOR_XY, MOTOR_XY), (-MOTOR_XY, -MOTOR_XY), (MOTOR_XY, -MOTOR_XY)]:
                ms.append((load_mesh("E_Motor_1103_8000KV", (mx, my, 2.2)), C_MOTOR, 1.0))

        if idx >= 2:
            ms.append((load_mesh("P_Battery_Tray"), C_BATT_T, 1.0))
            ms.append((load_mesh("E_XIAO_ESP32S3_Sense", (0, -1.0, 21.5)), C_PCB, 1.0))
            ms.append((load_mesh("P_Top_Canopy"), C_CANOPY, 0.90 if idx == 2 else 1.0))

        if idx >= 3:
            ms.append((load_mesh("P_Camera_Mount"), C_CAM, 1.0))
            ms.append((load_mesh("E_OV2640_Camera", (0, 25.8, 41.2), rot_x=-10), C_LIPO, 1.0))
            ms.append((load_mesh("E_LiPo_2S_650mAh", (0, 0, -10.8)), C_LIPO, 1.0))
            for mx, my in [(MOTOR_XY, MOTOR_XY), (-MOTOR_XY, MOTOR_XY), (-MOTOR_XY, -MOTOR_XY), (MOTOR_XY, -MOTOR_XY)]:
                ms.append((load_mesh("E_Prop_2512_3Blade", (mx, my, 12.7)), C_PROP, 0.92))

        render_scene(ax, ms, elev=28 if idx != 0 else 36, azim=-40)
        set_equal_limits(ax, lim_xy=88, zmin=-26, zmax=54)
        ax.set_title(f"{titles[idx][0]}\n{titles[idx][1]}", fontsize=9.2, fontweight="bold", color="#0F172A", pad=2)

    plt.subplots_adjust(left=0.02, right=0.98, top=0.88, bottom=0.02, wspace=0.06, hspace=0.14)
    out = DOCS / "assembly_steps.png"
    fig.savefig(out, dpi=170)
    plt.close(fig)
    print("Saved", out)

if __name__ == "__main__":
    render_iso()
    render_exploded()
    render_steps()
