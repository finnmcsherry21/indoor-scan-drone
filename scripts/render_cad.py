#!/usr/bin/env python3
"""Render depth-sorted 3D isometric, exploded, and 4-step assembly schematics for Rev 3 (Hover-Assisted ArduPilot)."""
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
FC_R = 25.5 / math.sqrt(2.0)
CANOPY_XY = 17.2
BATT_CY = -7.0
BATT_X = 12.5
BATT_YF, BATT_YA = BATT_CY + 21.0, BATT_CY - 21.0
MTF_Y, MTF_DX, MTF_DY = 44.0, 6.0, 12.15
Z_TOP = 38.0
LIPO_Z = -14.8

C_FRAME  = (0.26, 0.31, 0.38)
C_CANOPY = (0.14, 0.54, 0.90)
C_CAM    = (0.96, 0.46, 0.12)
C_BATT_T = (0.36, 0.40, 0.46)
C_PCB    = (0.10, 0.54, 0.26)
C_MTF    = (0.45, 0.22, 0.78)
C_RX     = (0.82, 0.20, 0.25)
C_MOTOR  = (0.72, 0.75, 0.79)
C_PROP   = (0.16, 0.17, 0.20)
C_LIPO   = (0.15, 0.15, 0.19)
C_STEEL  = (0.32, 0.35, 0.39)
C_BRASS  = (0.92, 0.70, 0.18)

_CACHE = {}
def load_mesh(name: str, translate=(0, 0, 0), rot_x=0.0) -> trimesh.Trimesh:
    if name not in _CACHE:
        _CACHE[name] = trimesh.load_mesh(str(STL_DIR / f"{name}.stl"))
    m = _CACHE[name].copy()
    if rot_x != 0.0:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_x), [1, 0, 0]))
    if translate != (0, 0, 0):
        m.apply_translation(translate)
    return m

def render_scene(ax, mesh_list, elev=26, azim=-38):
    all_verts, all_rgba = [], []
    l1 = np.array([0.45, -0.55, 0.70]); l1 /= np.linalg.norm(l1)
    l2 = np.array([-0.55, 0.40, 0.50]); l2 /= np.linalg.norm(l2)
    for mesh, color, alpha in mesh_list:
        verts = mesh.vertices[mesh.faces]
        normals = mesh.face_normals
        shade = np.clip(0.36 + 0.52 * np.clip(normals @ l1, 0, 1) + 0.22 * np.clip(normals @ l2, 0, 1), 0.20, 1.05)
        rgb = np.clip(np.array(color[:3])[None, :] * shade[:, None], 0.0, 1.0)
        all_verts.append(verts)
        all_rgba.append(np.column_stack([rgb, np.full(len(rgb), alpha)]))
    V = np.concatenate(all_verts, axis=0)
    RGBA = np.concatenate(all_rgba, axis=0)
    el, az = math.radians(elev), math.radians(azim)
    cam_dir = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    order = np.argsort(V.mean(axis=1) @ cam_dir)
    poly = Poly3DCollection(V[order], facecolors=RGBA[order], edgecolors=(0.05, 0.07, 0.10, 0.05), linewidths=0.12)
    poly.set_sort_zpos(0)
    ax.add_collection3d(poly)
    ax.view_init(elev=elev, azim=azim)

def set_equal_limits(ax, lim_xy=90, zmin=-34, zmax=56):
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
        (load_mesh("E_AIO_FC_SpeedyBee_F405_40A", (0, 0, 8.0)), C_PCB, 1.0),
        (load_mesh("E_XIAO_ESP32S3_Sense", (0, 0.0, 23.5)), C_PCB, 1.0),
        (load_mesh("E_HappyModel_EP2_ELRS", (0, -13.5, 19.0)), C_RX, 1.0),
        (load_mesh("E_OV2640_Camera", (0, 27.8, Z_TOP + 7.2), rot_x=-10), C_LIPO, 1.0),
        (load_mesh("E_MicoAir_MTF01_FlowLiDAR", (0, MTF_Y, -1.6)), C_MTF, 1.0),
        (load_mesh("E_LiPo_3S_550mAh", (0, BATT_CY, LIPO_Z)), C_LIPO, 1.0),
    ]
    for mx, my in [(MOTOR_XY, MOTOR_XY), (-MOTOR_XY, MOTOR_XY), (-MOTOR_XY, -MOTOR_XY), (MOTOR_XY, -MOTOR_XY)]:
        ms.append((load_mesh("E_Motor_1103_8000KV", (mx, my, 2.2)), C_MOTOR, 1.0))
        ms.append((load_mesh("E_Prop_2512_3Blade", (mx, my, 12.2)), C_PROP, 0.92))
    for cx, cy in [(CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)]:
        ms.append((load_mesh("H_M2x8_SHCS", (cx, cy, 21.2)), C_STEEL, 1.0))
    for kx in (-8.0, 8.0):
        ms.append((load_mesh("H_M2x6_SHCS", (kx, 23.5, Z_TOP + 2.7)), C_STEEL, 1.0))
    return ms

def render_iso():
    fig = plt.figure(figsize=(11.5, 8.2), dpi=180, facecolor="#F7F9FC")
    ax = fig.add_subplot(111, projection="3d", facecolor="#F7F9FC")
    render_scene(ax, assembled_meshes(), elev=26, azim=-38)
    set_equal_limits(ax, lim_xy=86, zmin=-32, zmax=54)

    fig.text(0.03, 0.94, "IndoorScan-25 (Rev 3) — Hover-Assisted ArduPilot 3D-Scanning Drone", fontsize=15.5, fontweight="bold", color="#101828")
    fig.text(0.03, 0.90, "128 mm Wheelbase  |  All-PLA (0 Supports, P2S)  |  SpeedyBee F405 AIO (ArduPilot) + MicoAir MTF-01 Flow/LiDAR + XIAO ESP32S3  |  ~158 g AUW (3S)",
             fontsize=8.8, color="#475467")

    legend_items = [
        (C_FRAME,  "P_Frame_Main (PLA)", 0.03),
        (C_CANOPY, "P_Top_Canopy (PLA)", 0.195),
        (C_CAM,    "P_Camera_Mount (10°)", 0.365),
        (C_BATT_T, "P_Battery_Tray (3S)", 0.545),
        (C_PCB,    "SpeedyBee FC & XIAO", 0.705),
        (C_MTF,    "MTF-01 Flow/LiDAR", 0.855),
    ]
    for col, lbl, x0 in legend_items:
        fig.patches.append(plt.Rectangle((x0, 0.035), 0.014, 0.022, facecolor=col, edgecolor="#334155", linewidth=0.6, transform=fig.transFigure))
        fig.text(x0 + 0.018, 0.040, lbl, fontsize=8.0, color="#1E293B")

    plt.subplots_adjust(left=0.0, right=1.0, top=0.90, bottom=0.07)
    fig.savefig(DOCS / "assembly_iso.png", dpi=180)
    plt.close(fig)

def render_exploded():
    fig = plt.figure(figsize=(14, 9.5), dpi=180, facecolor="#FFFFFF")
    ax = fig.add_axes([0.0, 0.03, 0.66, 0.89], projection="3d", facecolor="#FFFFFF")

    Z_CAM_MNT = 86.0
    Z_CANOPY  = 50.0
    Z_XIAO    = 38.0
    Z_FC      = 18.0
    Z_PROPS   = 36.0
    Z_MOTORS  = 18.0
    Z_MTF     = -26.0
    Z_BATT_T  = -44.0
    Z_LIPO    = -74.0

    ms = [
        (load_mesh("P_Camera_Mount", (0, 0, Z_CAM_MNT)), C_CAM, 1.0),
        (load_mesh("E_OV2640_Camera", (0, 27.8, Z_TOP + 7.2 + Z_CAM_MNT), rot_x=-10), C_LIPO, 1.0),
        (load_mesh("P_Top_Canopy", (0, 0, Z_CANOPY)), C_CANOPY, 1.0),
        (load_mesh("E_XIAO_ESP32S3_Sense", (0, 0.0, 23.5 + Z_XIAO)), C_PCB, 1.0),
        (load_mesh("E_HappyModel_EP2_ELRS", (0, -13.5, 19.0 + Z_XIAO)), C_RX, 1.0),
        (load_mesh("E_AIO_FC_SpeedyBee_F405_40A", (0, 0, 8.0 + Z_FC)), C_PCB, 1.0),
        (load_mesh("P_Frame_Main"), C_FRAME, 1.0),
        (load_mesh("E_MicoAir_MTF01_FlowLiDAR", (0, MTF_Y, -1.6 + Z_MTF)), C_MTF, 1.0),
        (load_mesh("P_Battery_Tray", (0, 0, Z_BATT_T)), C_BATT_T, 1.0),
        (load_mesh("E_LiPo_3S_550mAh", (0, BATT_CY, LIPO_Z + Z_LIPO)), C_LIPO, 1.0),
    ]
    for kx in (-8.0, 8.0):
        ms.append((load_mesh("H_M2x6_SHCS", (kx, 23.5, Z_TOP + 2.7 + Z_CAM_MNT + 9)), C_STEEL, 1.0))
        ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (kx, 23.5, Z_TOP - 4.0 + Z_CANOPY + 8)), C_BRASS, 1.0))
    for cx, cy in [(CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)]:
        ms.append((load_mesh("H_M2x8_SHCS", (cx, cy, 21.2 + Z_CANOPY + 12)), C_STEEL, 1.0))
        ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (cx, cy, 14.0 + 7)), C_BRASS, 1.0))
    for fx, fy in [(FC_R, 0), (-FC_R, 0), (0, FC_R), (0, -FC_R)]:
        ms.append((load_mesh("H_M2x8_SHCS", (fx, fy, 9.9 + Z_FC + 9)), C_STEEL, 1.0))
        ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (fx, fy, 4.0 + 7)), C_BRASS, 1.0))
    for mx, my in [(MOTOR_XY, MOTOR_XY), (-MOTOR_XY, MOTOR_XY), (-MOTOR_XY, -MOTOR_XY), (MOTOR_XY, -MOTOR_XY)]:
        ms.append((load_mesh("E_Prop_2512_3Blade", (mx, my, 12.2 + Z_PROPS)), C_PROP, 0.92))
        ms.append((load_mesh("E_Motor_1103_8000KV", (mx, my, 2.2 + Z_MOTORS)), C_MOTOR, 1.0))
        ms.append((load_mesh("H_M2x4_SHCS", (mx, my, -10.0), rot_x=180), C_STEEL, 1.0))
    for mx_off in (-MTF_DX, MTF_DX):
        for my_off in (-MTF_DY, MTF_DY):
            ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (mx_off, MTF_Y + my_off, -8.0)), C_BRASS, 1.0))
            ms.append((load_mesh("H_M2x6_SHCS", (mx_off, MTF_Y + my_off, -1.9 + Z_MTF - 14), rot_x=180), C_STEEL, 1.0))
    for bx, by in [(BATT_X, BATT_YF), (-BATT_X, BATT_YF), (-BATT_X, BATT_YA), (BATT_X, BATT_YA)]:
        ms.append((load_mesh("H_M3x4x4.2_HeatInsert", (bx, by, -11.0)), C_BRASS, 1.0))
        ms.append((load_mesh("H_M3x8_SHCS", (bx, by, -3.5 + Z_BATT_T - 12), rot_x=180), C_STEEL, 1.0))

    render_scene(ax, ms, elev=18, azim=-40)
    ax.plot([0, 0], [0, 0], [-95, 140], linestyle="--", color="#94A3B8", linewidth=0.9, zorder=1)

    callouts = [
        ("1",  (12, 24, 130),  (58, 24, 132)),
        ("2",  (20, 12, 82),   (68, 12, 88)),
        ("3",  (10, 0, 64),    (68, 0, 68)),
        ("4",  (55, 45, 50),   (88, 45, 56)),
        ("5",  (-52, 45, 25),  (-88, 45, 30)),
        ("6",  (-16, -10, 28), (-78, -10, 42)),
        ("7",  (-76, -45, 9),  (-95, -45, 10)),
        ("8",  (10, 44, -32),  (68, 44, -32)),
        ("9",  (18, -22, -56), (68, -22, -56)),
        ("10", (12, -25, -88), (64, -25, -88)),
    ]
    for num, p0, p1 in callouts:
        ax.plot([p0[0], p1[0]], [p0[1], p1[1]], [p0[2], p1[2]], color="#0F172A", linewidth=1.0, zorder=20)
        ax.text(p1[0], p1[1], p1[2], num, fontsize=8.8, fontweight="bold", color="#FFFFFF", ha="center", va="center",
                bbox=dict(boxstyle="circle,pad=0.25", facecolor="#0F172A", edgecolor="#FFFFFF", linewidth=0.9), zorder=25)

    set_equal_limits(ax, lim_xy=96, zmin=-100, zmax=142)

    fig.text(0.025, 0.955, "IndoorScan-25 (Rev 3) — Exploded Assembly & Hardware Callout", fontsize=15.5, fontweight="bold", color="#0F172A")
    fig.text(0.025, 0.925, "Hover-Assisted ArduPilot  |  Nominal CAD holes (M2 Ø3.20, M3 Ø4.20)  |  100% of fasteners & inserts in Finn's inventory",
             fontsize=9, color="#475467")

    rx = 0.67
    fig.patches.append(plt.Rectangle((rx - 0.015, 0.05), 0.33, 0.85, facecolor="#F8FAFC", edgecolor="#CBD5E1", linewidth=1.0, transform=fig.transFigure))
    fig.text(rx, 0.865, "PARTS & FASTENER CALLOUTS", fontsize=10.5, fontweight="bold", color="#0F172A")

    items = [
        ("1",  "P_Camera_Mount + OV2640", "2× M2×6 SHCS + 2× M2 washers\ninto 2× M2×4×3.2 inserts (Canopy)"),
        ("2",  "P_Top_Canopy (PLA, 20 mm)", "4× M2×8 SHCS into 4× M2×4×3.2\ninserts on Main Frame pillars"),
        ("3",  "XIAO ESP32S3 + EP2 ELRS", "XIAO (UART5 MAVLink) in rails;\nEP2 RX (UART6 CRSF) in rear bay"),
        ("4",  "4× Gemfan 2512 2.5\" Props", "1.5 mm press-fit (ArduPilot X)"),
        ("5",  "4× T-Motor M1103 8000KV", "16× M2×4 SHCS (4/motor, Ø9mm)\nfrom bottom of 2.2 mm motor pads"),
        ("6",  "SpeedyBee F405 AIO 40A", "4× M2×8 SHCS + 4× M2 washers\ninto 4× M2×4×3.2 inserts (25.5×25.5)"),
        ("7",  "P_Frame_Main (PLA)", "128 mm wheelbase, Ø67.5 mm ducts\n(2.0 mm tip clearance, 0 supports)"),
        ("8",  "MicoAir MTF-01 Flow/LiDAR", "4× M2×6 SHCS + 4× M2 washers\ninto 4× M2×4×3.2 inserts (conn +Y)"),
        ("9",  "P_Battery_Tray / Skids", "4× M3×8 SHCS + 4× M3 washers\ninto 4× M3×4×4.2 inserts (-7mm CG)"),
        ("10", "Tattu 3S 550mAh LiHV", "67.6×15.8×21.3 mm (XT30 + strap)"),
    ]
    y = 0.825
    for num, title, desc in items:
        fig.text(rx, y, f"[{num}] {title}", fontsize=8.5, fontweight="bold", color="#0F172A")
        fig.text(rx + 0.012, y - 0.032, desc, fontsize=7.5, color="#334155", linespacing=1.25)
        y -= 0.068

    fig.patches.append(plt.Rectangle((rx - 0.005, 0.065), 0.31, 0.085, facecolor="#EFF6FF", edgecolor="#93C5FD", linewidth=0.9, transform=fig.transFigure))
    fig.text(rx + 0.005, 0.128, "FASTENER & INSERT TOTALS (ALL IN INVENTORY)", fontsize=7.8, fontweight="bold", color="#1D4ED8")
    fig.text(rx + 0.005, 0.078, "Bolts: 16× M2×4, 6× M2×6, 8× M2×8, 4× M3×8 SHCS\nWashers: 10× M2 flat, 4× M3 flat\nHeat Inserts: 14× M2×4×3.2 (Ø3.20), 4× M3×4×4.2 (Ø4.20)",
             fontsize=7.3, color="#1E3A8A", linespacing=1.35)

    fig.savefig(CAD / "Assembly_Exploded.png", dpi=180)
    plt.close(fig)

def render_steps():
    fig = plt.figure(figsize=(13, 9), dpi=170, facecolor="#FFFFFF")
    fig.text(0.025, 0.955, "IndoorScan-25 (Rev 3) — 4-Step Visual Assembly Sequence", fontsize=15.5, fontweight="bold", color="#0F172A")
    fig.text(0.025, 0.925, "Print all 4 PLA parts flat (0.4 mm nozzle, 4 walls, 25% gyroid, 0 supports)  |  Press 18 inserts at 225 °C with INCLY tips",
             fontsize=9, color="#475467")

    titles = [
        ("STEP 1: Press 18× Brass Heat-Set Inserts", "14× M2×4×3.2 (4 FC, 4 canopy, 4 MTF-01, 2 cam) + 4× M3×4×4.2 (belly)"),
        ("STEP 2: Motors, SpeedyBee AIO & MTF-01", "16× M2×4 (motors), 4× M2×8+W (FC), 4× M2×6+W (MTF-01 conn +Y)"),
        ("STEP 3: Battery Tray, XIAO, EP2 & Canopy", "4× M3×8+W (tray), seat XIAO+EP2, 4× M2×8 (canopy)"),
        ("STEP 4: Camera Mount, Props & 3S Battery", "2× M2×6+W (camera), ArduPilot X props, strap 3S 550mAh LiHV"),
    ]

    for idx in range(4):
        ax = fig.add_subplot(2, 2, idx + 1, projection="3d", facecolor="#F8FAFC")
        ms = [(load_mesh("P_Frame_Main"), C_FRAME, 1.0)]
        if idx == 0:
            for fx, fy in [(FC_R, 0), (-FC_R, 0), (0, FC_R), (0, -FC_R)]:
                ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (fx, fy, 8.5)), C_BRASS, 1.0))
            for cx, cy in [(CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)]:
                ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (cx, cy, 18.5)), C_BRASS, 1.0))
            for mx_off in (-MTF_DX, MTF_DX):
                for my_off in (-MTF_DY, MTF_DY):
                    ms.append((load_mesh("H_M2x4x3.2_HeatInsert", (mx_off, MTF_Y + my_off, -4.5)), C_BRASS, 1.0))
            for bx, by in [(BATT_X, BATT_YF), (-BATT_X, BATT_YF), (-BATT_X, BATT_YA), (BATT_X, BATT_YA)]:
                ms.append((load_mesh("H_M3x4x4.2_HeatInsert", (bx, by, -4.5)), C_BRASS, 1.0))
        if idx >= 1:
            ms.append((load_mesh("E_AIO_FC_SpeedyBee_F405_40A", (0, 0, 8.0)), C_PCB, 1.0))
            ms.append((load_mesh("E_MicoAir_MTF01_FlowLiDAR", (0, MTF_Y, -1.6)), C_MTF, 1.0))
            for mx, my in [(MOTOR_XY, MOTOR_XY), (-MOTOR_XY, MOTOR_XY), (-MOTOR_XY, -MOTOR_XY), (MOTOR_XY, -MOTOR_XY)]:
                ms.append((load_mesh("E_Motor_1103_8000KV", (mx, my, 2.2)), C_MOTOR, 1.0))
        if idx >= 2:
            ms.append((load_mesh("P_Battery_Tray"), C_BATT_T, 1.0))
            ms.append((load_mesh("E_XIAO_ESP32S3_Sense", (0, 0.0, 23.5)), C_PCB, 1.0))
            ms.append((load_mesh("E_HappyModel_EP2_ELRS", (0, -13.5, 19.0)), C_RX, 1.0))
            ms.append((load_mesh("P_Top_Canopy"), C_CANOPY, 0.90 if idx == 2 else 1.0))
        if idx >= 3:
            ms.append((load_mesh("P_Camera_Mount"), C_CAM, 1.0))
            ms.append((load_mesh("E_OV2640_Camera", (0, 27.8, Z_TOP + 7.2), rot_x=-10), C_LIPO, 1.0))
            ms.append((load_mesh("E_LiPo_3S_550mAh", (0, BATT_CY, LIPO_Z)), C_LIPO, 1.0))
            for mx, my in [(MOTOR_XY, MOTOR_XY), (-MOTOR_XY, MOTOR_XY), (-MOTOR_XY, -MOTOR_XY), (MOTOR_XY, -MOTOR_XY)]:
                ms.append((load_mesh("E_Prop_2512_3Blade", (mx, my, 12.2)), C_PROP, 0.92))

        render_scene(ax, ms, elev=28 if idx != 0 else 36, azim=-40)
        set_equal_limits(ax, lim_xy=90, zmin=-34, zmax=56)
        ax.set_title(f"{titles[idx][0]}\n{titles[idx][1]}", fontsize=9.1, fontweight="bold", color="#0F172A", pad=2)

    plt.subplots_adjust(left=0.02, right=0.98, top=0.88, bottom=0.02, wspace=0.06, hspace=0.14)
    fig.savefig(DOCS / "assembly_steps.png", dpi=170)
    plt.close(fig)

if __name__ == "__main__":
    render_iso()
    render_exploded()
    render_steps()
    print("Rendered Rev 3 iso, exploded, and steps PNGs!")
