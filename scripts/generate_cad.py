#!/usr/bin/env python3
"""
Parametric Metric (MMGS) CAD Generator for IndoorScan-25 (Rev 3 — Hover-Assisted ArduPilot)
2.5" Ducted Indoor 3D-Scanning Quadcopter (PLA, Bambu P2S, 0.4mm nozzle, 0 supports)

Verified against primary official docs:
- SpeedyBee F405 AIO 40A (ArduPilot target SpeedyBeeF405AIO): 33.0x33.0x8.0 mm (36.5x36.5 clearance), 25.5x25.5 mm diamond M2 mount (R=18.031 mm), onboard USB-C, 3-6S, 5V 2A BEC.
- MicoAir MTF-01 Optical Flow + 8m LiDAR: 29.3x17.0x14.5 mm, 4x Ø2.5 mm holes at 24.3x12.0 mm, connector forward (+Y) for ArduPilot, unobstructed 42 deg nadir FoV.
- HappyModel EP2 TCXO ELRS 2.4GHz RX: 10.0x10.0x6.0 mm ceramic tower antenna, UART6 (SERIAL6).
- T-Motor M1103 8000KV (2-3S): 4-hole Ø9.0 mm (90 deg) M2 mount, Ø14.4x14.0 mm, 1.5 mm shaft, Ø4.8 mm circlip bore.
- Gemfan Hurricane 2512 2.5" tri-blade (Ø63.5 mm, 1.5 mm press-fit).
- Seeed XIAO ESP32S3 Sense: 21.0x17.5x9.0 mm stacked, rear USB-C + microSD + U.FL access, MAVLink v2 on UART5.
- Tattu R-Line 550mAh 3S 95C 11.4V LiHV (XT30): 67.6x15.8x21.3 mm (43 g) -> tray 18.5x23.5 mm inner pocket (+2.2 mm strap clearance), offset -7.0 mm Y to balance CG at (0,0).
"""

import math
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

from build123d import (
    Align,
    Box,
    Color,
    Compound,
    Cylinder,
    Location,
    Part,
    Rotation,
    RectangleRounded,
    SlotOverall,
    extrude,
    export_step,
    export_stl,
)

REPO_ROOT = Path("/workspace/indoor-scan-drone")
CAD_DIR = REPO_ROOT / "CAD"
PARTS_DIR = CAD_DIR / "Parts"
STL_TMP = REPO_ROOT / "tmp_stl"
RENDER_STL = REPO_ROOT / "tmp_render_stl"
for d in (PARTS_DIR, STL_TMP, RENDER_STL):
    d.mkdir(parents=True, exist_ok=True)

# ---------------------------------------------------------------------------
# Master Parametric Dimensions (mm) — Rev 3 Verified Official Specs
# ---------------------------------------------------------------------------
MOTOR_XY = 45.25           # Diagonal wheelbase = 127.99 mm (~128 mm)
PROP_DIA = 63.50           # 2.5" Gemfan 2512
TIP_CLEARANCE = 2.00       # Radial prop-tip clearance
DUCT_ID = PROP_DIA + 2.0 * TIP_CLEARANCE  # 67.50 mm
DUCT_WALL = 2.25           # 5 perimeters @ 0.45 mm
DUCT_OD = DUCT_ID + 2.0 * DUCT_WALL       # 72.00 mm
DUCT_H = 18.00             # Shroud height

DECK_THK = 3.20
MOTOR_PAD_THK = 2.20

# Verified mounting coordinates
FC_MOUNT_R = 25.5 / math.sqrt(2.0)  # 18.031 mm (exact 25.5 x 25.5 mm SpeedyBee F405 AIO diamond)
FC_BOSS_H = 8.00
CANOPY_XY = 17.20          # 4x Canopy pillars at (+/-17.2, +/-17.2) -> generous clearance around 36.5x36.5 SpeedyBee AIO
CANOPY_H = 20.00           # Z = 18.0..38.0 mm (room for SpeedyBee 8mm heatsink + XIAO Sense 9mm + EP2 RX!)
BATT_CENTER_Y = -7.00      # -7.0 mm rear CG balance offset for 43g 3S pack vs front MTF-01 + camera!
BATT_X = 12.50
BATT_Y_FWD = BATT_CENTER_Y + 21.00  # +14.00 mm
BATT_Y_AFT = BATT_CENTER_Y - 21.00  # -28.00 mm
BATT_TRAY_ZMIN = -28.90    # Z=-3.0 down to -28.90 (2.4 mm bottom ribs -> 23.5 mm inner height for 21.3 mm 3S pack + strap, clears 14.5 mm MTF-01!)

# MicoAir MTF-01 Optical Flow + 8m LiDAR (29.3 Y x 17.0 X x 14.5 Z, connector forward +Y)
MTF_Y = 44.00              # Y = 29.35..58.65 (cleanly clear of battery front at +26.8 & ducts!)
MTF_DX = 6.00              # 12.0 mm width hole spacing
MTF_DY = 12.15             # 24.3 mm length hole spacing

# Nominal hardware diameters (NO FDM shrinkage baked in)
M2_CLEAR_D = 2.00
M3_CLEAR_D = 3.00
M2_INSERT_D = 3.20
M2_INSERT_DEPTH = 5.00
M3_INSERT_D = 4.20
M3_INSERT_DEPTH = 5.00


def build_frame_main() -> Part:
    """Main ducted quadcopter frame (PLA, flat on Z=0, 0 supports)."""
    motor_coords = [
        ( MOTOR_XY,  MOTOR_XY),
        (-MOTOR_XY,  MOTOR_XY),
        (-MOTOR_XY, -MOTOR_XY),
        ( MOTOR_XY, -MOTOR_XY),
    ]

    # Central rounded deck
    frame = extrude(RectangleRounded(60.0, 62.0, radius=9.0), amount=DECK_THK)

    # Front nose bay for MicoAir MTF-01 Optical Flow + 8m LiDAR (X: -10..+10, Y: +26..+60)
    frame = frame + extrude(Location((0.0, 43.0)) * RectangleRounded(20.0, 34.0, radius=3.5), amount=6.0)

    for mx, my in motor_coords:
        duct_outer = Location((mx, my, 0)) * Cylinder(DUCT_OD / 2.0, DUCT_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
        duct_inner = Location((mx, my, -0.5)) * Cylinder(DUCT_ID / 2.0, DUCT_H + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        frame = frame + (duct_outer - duct_inner)

        # Motor hub pad (Ø18.4 mm, 2.2 mm thick)
        frame = frame + Location((mx, my, 0)) * Cylinder(9.2, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # 4 symmetric radial spokes at 45/135/225/315 deg
        for k in range(4):
            ang = 45.0 + k * 90.0
            spoke = (
                Location((mx, my, 0))
                * Rotation(0, 0, ang)
                * Location((DUCT_ID / 4.0, 0, 0))
                * Box(DUCT_ID / 2.0 + 1.0, 3.6, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
            )
            frame = frame + spoke

        # Stiffened diagonal arm beam (12 x 6 mm)
        arm_ang = math.degrees(math.atan2(my, mx))
        arm_len = math.hypot(mx, my) - DUCT_OD / 2.0 + 6.0
        arm = Rotation(0, 0, arm_ang) * Location((arm_len / 2.0, 0, 0)) * Box(arm_len, 12.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        frame = frame + arm

    # Perimeter bridges between adjacent ducts (4.5 x 6.0 mm)
    bridge_span = 2.0 * MOTOR_XY - DUCT_OD + 6.0
    for bx, by, ang in [(0.0, MOTOR_XY, 0.0), (0.0, -MOTOR_XY, 0.0), (MOTOR_XY, 0.0, 90.0), (-MOTOR_XY, 0.0, 90.0)]:
        frame = frame + Location((bx, by, 0)) * Rotation(0, 0, ang) * Box(bridge_span, 4.5, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # FC mounting bosses (4x exact 25.5 x 25.5 mm SpeedyBee F405 AIO diamond -> R=18.031 mm)
    fc_pts = [(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)]
    for fx, fy in fc_pts:
        frame = frame + Location((fx, fy, 0)) * Cylinder(3.8, FC_BOSS_H, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Canopy mounting pillars (4x at +/-17.2, +/-17.2, height 18.0 mm)
    canopy_pts = [(CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)]
    for cx, cy in canopy_pts:
        frame = frame + Location((cx, cy, 0)) * Cylinder(3.8, DUCT_H, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Battery Tray M3 insert bosses (4x at +/-12.5, +14.0 / -28.0)
    batt_pts = [(BATT_X, BATT_Y_FWD), (-BATT_X, BATT_Y_FWD), (-BATT_X, BATT_Y_AFT), (BATT_X, BATT_Y_AFT)]
    for bx, by in batt_pts:
        frame = frame + Location((bx, by, 0)) * Cylinder(4.2, 6.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # --- SUBTRACT ALL CUTOUTS & NOMINAL HOLES ---
    for mx, my in motor_coords:
        frame = frame - Location((mx, my, MOTOR_PAD_THK)) * Cylinder(DUCT_ID / 2.0, DUCT_H + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Ø4.80 mm circlip clearance bore
        frame = frame - Location((mx, my, -0.5)) * Cylinder(2.40, MOTOR_PAD_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # 4x M2 nominal holes on Ø9.0 mm (90 deg) for T-Motor M1103
        for k in range(4):
            a = math.radians(k * 90.0)
            frame = frame - Location((mx + 4.5 * math.cos(a), my + 4.5 * math.sin(a), -0.5)) * Cylinder(
                M2_CLEAR_D / 2.0, MOTOR_PAD_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
            )

    # Ventilation slots under AIO FC/ESC
    for vx, vy, ang in [(6.5, 6.5, 45), (-6.5, 6.5, -45), (-6.5, -6.5, 45), (6.5, -6.5, -45)]:
        vsk = Location((vx, vy, -0.5)) * Rotation(0, 0, ang) * SlotOverall(11.0, 3.6)
        frame = frame - extrude(vsk, amount=DECK_THK + 2.0)
    frame = frame - Location((0, 0, -0.5)) * Cylinder(3.5, DECK_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # FC blind M2 insert holes (from top Z=8.0 down 5.0 mm, Ø3.20 mm)
    for fx, fy in fc_pts:
        frame = frame - Location((fx, fy, FC_BOSS_H - M2_INSERT_DEPTH)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )

    # Canopy pillar blind M2 insert holes (from top Z=18.0 down 5.0 mm, Ø3.20 mm)
    for cx, cy in canopy_pts:
        frame = frame - Location((cx, cy, DUCT_H - M2_INSERT_DEPTH)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )

    # Battery tray blind M3 insert holes (from bottom Z=0.0 up 5.0 mm, Ø4.20 mm)
    for bx, by in batt_pts:
        frame = frame - Location((bx, by, -0.2)) * Cylinder(
            M3_INSERT_D / 2.0, M3_INSERT_DEPTH + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )

    # MicoAir MTF-01 optical/wiring pass-through cutout (10 x 16 mm) + 4x M2 insert holes from bottom (24.3 x 12.0 mm)
    frame = frame - Location((0.0, MTF_Y, -0.5)) * Box(9.0, 16.0, 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for mx_off in (-MTF_DX, MTF_DX):
        for my_off in (-MTF_DY, MTF_DY):
            frame = frame - Location((mx_off, MTF_Y + my_off, -0.2)) * Cylinder(
                M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN)
            )

    frame.label = "P_Frame_Main"
    return frame


def build_top_canopy() -> Part:
    """Ventilated PLA top canopy (Z = 18.0..38.0 mm) cradling XIAO ESP32S3 Sense + HappyModel EP2 ELRS RX.
    Full-height corner bosses at (+/-17.2, +/-17.2) -> prints upside-down flat on Z=38 with ZERO supports."""
    z0 = DUCT_H       # 18.0
    h_tot = CANOPY_H  # 20.0 -> Z = 18.0..38.0

    shell = extrude(RectangleRounded(42.0, 42.0, radius=6.0), amount=h_tot).move(Location((0, 0, z0)))
    cavity = extrude(RectangleRounded(37.5, 37.5, radius=4.5), amount=h_tot - 2.4).move(Location((0, 0, z0 - 0.5)))
    canopy = shell - cavity

    # 4 full-height corner bosses at (+/-17.2, +/-17.2) -> zero floating overhangs
    for cx in (-CANOPY_XY, CANOPY_XY):
        for cy in (-CANOPY_XY, CANOPY_XY):
            canopy = canopy + Location((cx, cy, z0)) * Cylinder(4.0, h_tot, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Front camera mount boss block (Y = +21.0..+26.5, Z = 29.5..38.0)
    canopy = canopy + Location((0, 23.5, z0 + h_tot - 8.5)) * Box(24.0, 6.5, 8.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Internal XIAO ESP32S3 Sense cradle rails on underside of roof (17.5 wide x 21.0 long)
    for sx in (-10.0, 10.0):
        canopy = canopy + Location((sx, 0.0, z0 + h_tot - 9.5)) * Box(2.2, 22.0, 7.1, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # --- HOLES & WINDOWS ---
    for cx in (-CANOPY_XY, CANOPY_XY):
        for cy in (-CANOPY_XY, CANOPY_XY):
            canopy = canopy - Location((cx, cy, z0 - 0.5)) * Cylinder(M2_CLEAR_D / 2.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            canopy = canopy - Location((cx, cy, z0 + 3.2)) * Cylinder(2.5, h_tot, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Side cooling + SpeedyBee USB-C access windows (22 x 10.5 mm)
    for side in (-1, 1):
        canopy = canopy - Location((side * 20.0, 0.0, z0 + 3.5)) * Box(6.0, 22.0, 10.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Rear XIAO USB-C + microSD + U.FL antenna access window (19 x 12.5 mm)
    canopy = canopy - Location((0.0, -20.0, z0 + 3.0)) * Box(19.0, 6.0, 12.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Front OV2640 FPC ribbon slot
    canopy = canopy - Location((0.0, 20.0, z0 + 3.5)) * Box(14.0, 6.0, 7.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Top ventilation slots (3x)
    for ty in (-8.5, 0.0, 8.5):
        tsk = Location((0.0, ty, z0 + h_tot - 3.5)) * SlotOverall(20.0, 3.2)
        canopy = canopy - extrude(tsk, amount=4.0)

    # 2x M2 blind insert holes on front camera deck (Z=38.0 down 5.0 mm, Ø3.20 mm)
    for kx in (-8.0, 8.0):
        canopy = canopy - Location((kx, 23.5, z0 + h_tot - M2_INSERT_DEPTH)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )

    canopy.label = "P_Top_Canopy"
    return canopy


def build_camera_mount() -> Part:
    """Angled (10 deg downward) OV2640 camera bracket mounted to front of Top Canopy at Z=38.0."""
    z_base = DUCT_H + CANOPY_H  # 38.0
    flange = Location((0, 23.5, z_base)) * Box(24.0, 6.5, 2.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
    shroud = (
        Location((0, 28.2, z_base + 7.2))
        * Rotation(-10.0, 0, 0)
        * Box(13.5, 9.0, 13.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    shroud = shroud - Location((0, 28.2, z_base - 10.0)) * Box(20.0, 20.0, 20.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    gusset = Location((0, 25.8, z_base)) * Box(13.5, 5.0, 8.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    cam_mnt = flange + shroud + gusset

    pocket = (
        Location((0, 27.2, z_base + 7.2))
        * Rotation(-10.0, 0, 0)
        * Box(9.0, 8.0, 9.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    lens_hole = (
        Location((0, 30.8, z_base + 6.7))
        * Rotation(-10.0, 0, 0)
        * Rotation(90.0, 0, 0)
        * Cylinder(4.0, 8.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    cam_mnt = cam_mnt - pocket - lens_hole

    for kx in (-8.0, 8.0):
        cam_mnt = cam_mnt - Location((kx, 23.5, z_base - 0.5)) * Cylinder(M2_CLEAR_D / 2.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    cam_mnt.label = "P_Camera_Mount"
    return cam_mnt


def build_battery_tray() -> Part:
    """Under-slung battery cradle + landing skids sized for Tattu R-Line 3S 550mAh LiHV (67.6 x 15.8 x 21.3 mm).
    Centered at Y = -7.0 mm to balance CG at (0,0) and give MTF-01 unobstructed 42 deg FoV.
    Inner pocket: 18.5 mm wide x 23.5 mm tall (+2.2 mm strap clearance); landing skids sit at Z = -28.9 mm."""
    tray = extrude(Location((0.0, BATT_CENTER_Y)) * RectangleRounded(33.0, 52.0, radius=4.5), amount=3.0).move(Location((0, 0, -3.0)))

    # 2 side walls: inner span = 18.5 mm (X = +/-9.25), wall = 2.25 mm -> center at +/-10.375 mm
    wall_h = -3.0 - BATT_TRAY_ZMIN  # 25.9 mm
    for sx in (-10.375, 10.375):
        tray = tray + Location((sx, BATT_CENTER_Y, BATT_TRAY_ZMIN)) * Box(2.25, 48.0, wall_h, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 3 bottom cross-bars (Z = -28.9..-26.5 -> 23.5 mm inner height for 21.3 mm 3S pack!)
    for dy in (-18.0, 0.0, 18.0):
        tray = tray + Location((0.0, BATT_CENTER_Y + dy, BATT_TRAY_ZMIN)) * Box(23.0, 6.0, 2.4, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 4x M3 nominal holes at (+/-12.5, +14.0 / -28.0)
    for bx in (-BATT_X, BATT_X):
        for by in (BATT_Y_FWD, BATT_Y_AFT):
            tray = tray - Location((bx, by, -3.5)) * Cylinder(M3_CLEAR_D / 2.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Center weight-relief cutout
    tray = tray - Location((0, BATT_CENTER_Y, -3.5)) * Box(13.5, 32.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 16 x 2.8 mm Velcro strap slots
    for sx in (-10.375, 10.375):
        tray = tray - Location((sx, BATT_CENTER_Y, -15.5)) * Box(4.0, 16.0, 2.8, align=(Align.CENTER, Align.CENTER, Align.CENTER))

    tray.label = "P_Battery_Tray"
    return tray


# ---------------------------------------------------------------------------
# Electronics Models (Rev 3 Verified Official Envelopes)
# ---------------------------------------------------------------------------

def build_aio_fc() -> Part:
    """SpeedyBee F405 AIO 40A (33.0 x 33.0 x 8.0 mm with CNC heatsink, 25.5 x 25.5 mm diamond mount, USB-C)."""
    pcb = extrude(RectangleRounded(33.0, 33.0, radius=3.5), amount=1.6)
    heatsink = Location((0, 0, 1.6)) * Box(20.0, 20.0, 5.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
    usbc = Location((0, -14.5, 1.6)) * Box(9.0, 7.0, 3.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    fc = pcb + heatsink + usbc
    for x in (-12.75, 12.75):
        for y in (-12.75, 12.75):
            fc = fc - Location((x, y, -0.5)) * Cylinder(1.1, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    fc = Rotation(0, 0, 45.0) * fc
    fc.label = "E_AIO_FC_SpeedyBee_F405_40A"
    return fc


def build_mtf01() -> Part:
    """MicoAir MTF-01 Optical Flow + 8m LiDAR (29.3 Y x 17.0 X x 14.5 Z, 24.3x12.0 mm holes, connector +Y)."""
    pcb = extrude(RectangleRounded(17.0, 29.3, radius=2.0), amount=1.6)
    # Optical flow lens + ToF LiDAR optics pointing DOWN (-Z)
    optics = Location((0, -3.0, -12.9)) * Box(12.0, 16.0, 12.9, align=(Align.CENTER, Align.CENTER, Align.MIN))
    conn = Location((0, 11.5, -4.5)) * Box(8.0, 5.0, 4.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    mtf = pcb + optics + conn
    for x in (-MTF_DX, MTF_DX):
        for y in (-MTF_DY, MTF_DY):
            mtf = mtf - Location((x, y, -0.5)) * Cylinder(1.25, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    mtf.label = "E_MicoAir_MTF01_FlowLiDAR"
    return mtf


def build_ep2_rx() -> Part:
    """HappyModel EP2 TCXO 2.4GHz ELRS Nano RX (10.0 x 10.0 x 6.0 mm ceramic antenna)."""
    pcb = Box(10.0, 10.0, 1.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    ant = Location((0, 0, 1.2)) * Box(4.5, 4.5, 4.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    rx = pcb + ant
    rx.label = "E_HappyModel_EP2_ELRS"
    return rx


def build_motor_1103() -> Part:
    base = Cylinder(6.8, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bell = Location((0, 0, 2.0)) * Cylinder(7.2, 8.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    shaft = Location((0, 0, 10.0)) * Cylinder(0.75, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    m = base + bell + shaft
    m.label = "E_Motor_1103_8000KV"
    return m


def build_prop_2512() -> Part:
    prop = Cylinder(3.5, 4.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for k in range(3):
        blade = Rotation(0, 0, k * 120.0) * Location((16.5, 0, 2.1)) * Rotation(14.0, 0, 0) * Box(30.0, 7.5, 1.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        prop = prop + blade
    prop = prop - Location((0, 0, -0.5)) * Cylinder(0.75, 5.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    prop.label = "E_Prop_2512_3Blade"
    return prop


def build_xiao_esp32s3() -> Part:
    pcb = Box(17.5, 21.0, 7.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    usbc = Location((0, -9.5, 1.5)) * Box(8.9, 5.0, 3.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    sd = Location((0, 1.5, 7.2)) * Box(12.0, 14.0, 1.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    xiao = pcb + usbc + sd
    xiao.label = "E_XIAO_ESP32S3_Sense"
    return xiao


def build_ov2640_cam() -> Part:
    body = Box(8.5, 4.5, 8.5, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    lens = Location((0, 3.5, 0)) * Rotation(90, 0, 0) * Cylinder(3.5, 3.5, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    cam = body + lens
    cam.label = "E_OV2640_Camera"
    return cam


def build_lipo_3s() -> Part:
    """Tattu R-Line 550mAh 3S 95C 11.4V LiHV Long Pack (verified 15.8 W x 67.6 L x 21.3 H mm)."""
    batt = Box(15.8, 67.6, 21.3, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    batt.label = "E_LiPo_3S_550mAh"
    return batt


# ---------------------------------------------------------------------------
# Standard Hardware
# ---------------------------------------------------------------------------

def build_shcs(dia, length, head_d, head_h, name) -> Part:
    b = Location((0, 0, -length)) * Cylinder(dia / 2.0, length, align=(Align.CENTER, Align.CENTER, Align.MIN)) + Cylinder(head_d / 2.0, head_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    b.label = name
    return b

def build_washer(id_d, od_d, thk, name) -> Part:
    w = Cylinder(od_d / 2.0, thk, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Location((0, 0, -0.2)) * Cylinder(id_d / 2.0, thk + 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
    w.label = name
    return w

def build_heat_insert(id_d, od_d, length, name) -> Part:
    ins = Cylinder(od_d / 2.0, length, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Location((0, 0, -0.2)) * Cylinder(id_d / 2.0, length + 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
    ins.label = name
    return ins


def build_3mf_from_stls(stl_entries, out_3mf: Path):
    import trimesh
    model_ns = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    ET.register_namespace("", model_ns)
    model = ET.Element(f"{{{model_ns}}}model", unit="millimeter")
    meta = ET.SubElement(model, f"{{{model_ns}}}metadata", name="Title")
    meta.text = "IndoorScan-25 Rev 3 (Hover-Assisted ArduPilot) PLA Print Plate — Bambu P2S 0.4mm, 0 Supports"
    resources = ET.SubElement(model, f"{{{model_ns}}}resources")
    build = ET.SubElement(model, f"{{{model_ns}}}build")

    placed_boxes = []
    for idx, (name, stl_path, (tx, ty, tz)) in enumerate(stl_entries, start=1):
        mesh = trimesh.load_mesh(str(stl_path))
        bmin, bmax = mesh.bounds
        mesh.apply_translation([-0.5 * (bmin[0] + bmax[0]), -0.5 * (bmin[1] + bmax[1]), -bmin[2]])
        bmin2, bmax2 = mesh.bounds
        wx0, wx1 = bmin2[0] + tx, bmax2[0] + tx
        wy0, wy1 = bmin2[1] + ty, bmax2[1] + ty
        wz0, wz1 = bmin2[2] + tz, bmax2[2] + tz
        print(f"  3MF Part {name:16s}: watertight={mesh.is_watertight}  bed X=[{wx0:.1f},{wx1:.1f}] Y=[{wy0:.1f},{wy1:.1f}] Z=[{wz0:.1f},{wz1:.1f}]")
        assert mesh.is_watertight, f"{name} is not watertight!"
        assert 0.0 <= wx0 and wx1 <= 256.0 and 0.0 <= wy0 and wy1 <= 256.0, f"{name} exceeds 256x256 P2S bed!"
        for pname, px0, px1, py0, py1 in placed_boxes:
            assert not (min(wx1, px1) > max(wx0, px0) and min(wy1, py1) > max(wy0, py0)), f"Overlap: {name} vs {pname}"
        placed_boxes.append((name, wx0, wx1, wy0, wy1))

        obj = ET.SubElement(resources, f"{{{model_ns}}}object", id=str(idx), name=name, type="model")
        m_el = ET.SubElement(obj, f"{{{model_ns}}}mesh")
        verts_el = ET.SubElement(m_el, f"{{{model_ns}}}vertices")
        for v in mesh.vertices:
            ET.SubElement(verts_el, f"{{{model_ns}}}vertex", x=f"{v[0]:.4f}", y=f"{v[1]:.4f}", z=f"{v[2]:.4f}")
        tris_el = ET.SubElement(m_el, f"{{{model_ns}}}triangles")
        for f in mesh.faces:
            ET.SubElement(tris_el, f"{{{model_ns}}}triangle", v1=str(int(f[0])), v2=str(int(f[1])), v3=str(int(f[2])))
        ET.SubElement(build, f"{{{model_ns}}}item", objectid=str(idx), transform=f"1 0 0 0 1 0 0 0 1 {tx:.3f} {ty:.3f} {tz:.3f}")

    model_xml = ET.tostring(model, encoding="utf-8", xml_declaration=True)
    content_types = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
        '  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
        '  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
        '</Types>\n'
    )
    rels = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        '  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n'
        '</Relationships>\n'
    )
    with zipfile.ZipFile(out_3mf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", content_types)
        zf.writestr("_rels/.rels", rels)
        zf.writestr("3D/3dmodel.model", model_xml)


def main():
    # Clean old Rev 2 replaced parts
    for old in ("E_AIO_FC_BetaFPV_F4_20A.step", "E_VL53L1X_ToF.step", "E_LiPo_2S_650mAh.step"):
        p = PARTS_DIR / old
        if p.exists():
            p.unlink()

    p_frame = build_frame_main()
    p_canopy = build_top_canopy()
    p_cam = build_camera_mount()
    p_batt = build_battery_tray()

    e_fc = build_aio_fc()
    e_mtf = build_mtf01()
    e_rx = build_ep2_rx()
    e_motor = build_motor_1103()
    e_prop = build_prop_2512()
    e_xiao = build_xiao_esp32s3()
    e_cam = build_ov2640_cam()
    e_lipo = build_lipo_3s()

    h_m2x4 = build_shcs(2.0, 4.0, 3.8, 2.0, "H_M2x4_SHCS")
    h_m2x6 = build_shcs(2.0, 6.0, 3.8, 2.0, "H_M2x6_SHCS")
    h_m2x8 = build_shcs(2.0, 8.0, 3.8, 2.0, "H_M2x8_SHCS")
    h_m3x8 = build_shcs(3.0, 8.0, 5.5, 3.0, "H_M3x8_SHCS")
    h_m2_w = build_washer(2.2, 5.0, 0.3, "H_M2_Washer")
    h_m3_w = build_washer(3.2, 7.0, 0.5, "H_M3_Washer")
    h_m2_ins = build_heat_insert(1.6, 3.2, 4.0, "H_M2x4x3.2_HeatInsert")
    h_m3_ins = build_heat_insert(2.5, 4.2, 4.0, "H_M3x4x4.2_HeatInsert")

    all_parts = [
        p_frame, p_canopy, p_cam, p_batt,
        e_fc, e_mtf, e_rx, e_motor, e_prop, e_xiao, e_cam, e_lipo,
        h_m2x4, h_m2x6, h_m2x8, h_m3x8, h_m2_w, h_m3_w, h_m2_ins, h_m3_ins,
    ]
    for part in all_parts:
        export_step(part, str(PARTS_DIR / f"{part.label}.step"))
        export_stl(part, str(RENDER_STL / f"{part.label}.stl"), tolerance=0.05)

    pla_vol_cm3 = (p_frame.volume + p_canopy.volume + p_cam.volume + p_batt.volume) / 1000.0
    print(f"Total PLA solid volume: {pla_vol_cm3:.2f} cm^3 -> est. printed mass (~55% fill): {pla_vol_cm3 * 1.24 * 0.55:.1f} g")

    c_frame = Color(0.18, 0.22, 0.28)
    c_canopy = Color(0.12, 0.48, 0.82)
    c_cam = Color(0.95, 0.45, 0.12)
    c_batt = Color(0.22, 0.25, 0.30)
    c_pcb = Color(0.08, 0.38, 0.18)
    c_mtf = Color(0.38, 0.18, 0.68)
    c_rx = Color(0.75, 0.18, 0.22)
    c_motor = Color(0.55, 0.58, 0.62)
    c_prop = Color(0.15, 0.15, 0.18)
    c_lipo = Color(0.10, 0.10, 0.12)
    c_steel = Color(0.30, 0.32, 0.35)
    c_brass = Color(0.83, 0.65, 0.22)

    def styled(part: Part, loc: Location, color: Color, label: str) -> Part:
        inst = part.moved(loc)
        inst.color = color
        inst.label = label
        return inst

    motor_coords = [
        ( MOTOR_XY,  MOTOR_XY, "M1_FR"),
        (-MOTOR_XY,  MOTOR_XY, "M3_FL"),
        (-MOTOR_XY, -MOTOR_XY, "M2_RL"),
        ( MOTOR_XY, -MOTOR_XY, "M4_RR"),
    ]
    z_top = DUCT_H + CANOPY_H  # 38.0
    lipo_z = -14.8             # Z = -25.45..-4.15 (1.15 mm clear of top plate -3.0 and 1.05 mm clear of bottom ribs -26.5!)

    folder_printed = Compound(label="Printed Parts", children=[
        styled(p_frame, Location(), c_frame, "P_Frame_Main"),
        styled(p_canopy, Location(), c_canopy, "P_Top_Canopy"),
        styled(p_cam, Location(), c_cam, "P_Camera_Mount"),
        styled(p_batt, Location(), c_batt, "P_Battery_Tray"),
    ])

    elec_children = [
        styled(e_fc, Location((0, 0, FC_BOSS_H)), c_pcb, "E_AIO_FC_SpeedyBee_F405_40A"),
        styled(e_xiao, Location((0, 0.0, 23.5)), c_pcb, "E_XIAO_ESP32S3_Sense"),
        styled(e_rx, Location((0, -13.5, 19.0)), c_rx, "E_HappyModel_EP2_ELRS"),
        styled(e_cam, Location((0, 27.8, z_top + 7.2)) * Rotation(-10.0, 0, 0), c_lipo, "E_OV2640_Camera"),
        styled(e_mtf, Location((0, MTF_Y, -1.6)), c_mtf, "E_MicoAir_MTF01_FlowLiDAR"),
        styled(e_lipo, Location((0, BATT_CENTER_Y, lipo_z)), c_lipo, "E_LiPo_3S_550mAh"),
    ]
    for mx, my, tag in motor_coords:
        elec_children.append(styled(e_motor, Location((mx, my, MOTOR_PAD_THK)), c_motor, f"E_Motor_{tag}"))
        elec_children.append(styled(e_prop, Location((mx, my, MOTOR_PAD_THK + 10.0)), c_prop, f"E_Prop_{tag}"))
    folder_elec = Compound(label="Electronics", children=elec_children)

    # Bolts-Nuts-Washers (16x M2x4 + 6x M2x6 + 8x M2x8 + 4x M3x8 = 34 bolts, 14 washers)
    bnw = []
    for mx, my, tag in motor_coords:
        for k in range(4):
            a = math.radians(k * 90.0)
            bnw.append(styled(h_m2x4, Location((mx + 4.5 * math.cos(a), my + 4.5 * math.sin(a), 0.0)) * Rotation(180, 0, 0), c_steel, f"H_M2x4_{tag}_{k+1}"))
    for idx, (fx, fy) in enumerate([(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)], 1):
        bnw.append(styled(h_m2_w, Location((fx, fy, FC_BOSS_H + 1.6)), c_motor, f"H_M2_Washer_FC_{idx}"))
        bnw.append(styled(h_m2x8, Location((fx, fy, FC_BOSS_H + 1.9)), c_steel, f"H_M2x8_FC_{idx}"))
    for idx, (cx, cy) in enumerate([(CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)], 1):
        bnw.append(styled(h_m2x8, Location((cx, cy, DUCT_H + 3.2)), c_steel, f"H_M2x8_Canopy_{idx}"))
    for idx, kx in enumerate((-8.0, 8.0), 1):
        bnw.append(styled(h_m2_w, Location((kx, 23.5, z_top + 2.4)), c_motor, f"H_M2_Washer_Cam_{idx}"))
        bnw.append(styled(h_m2x6, Location((kx, 23.5, z_top + 2.7)), c_steel, f"H_M2x6_Cam_{idx}"))
    mtf_i = 0
    for mx_off in (-MTF_DX, MTF_DX):
        for my_off in (-MTF_DY, MTF_DY):
            mtf_i += 1
            bnw.append(styled(h_m2_w, Location((mx_off, MTF_Y + my_off, -1.9)), c_motor, f"H_M2_Washer_MTF_{mtf_i}"))
            bnw.append(styled(h_m2x6, Location((mx_off, MTF_Y + my_off, -1.9)) * Rotation(180, 0, 0), c_steel, f"H_M2x6_MTF_{mtf_i}"))
    for idx, (bx, by) in enumerate([(BATT_X, BATT_Y_FWD), (-BATT_X, BATT_Y_FWD), (-BATT_X, BATT_Y_AFT), (BATT_X, BATT_Y_AFT)], 1):
        bnw.append(styled(h_m3_w, Location((bx, by, -3.5)), c_motor, f"H_M3_Washer_Batt_{idx}"))
        bnw.append(styled(h_m3x8, Location((bx, by, -3.5)) * Rotation(180, 0, 0), c_steel, f"H_M3x8_Batt_{idx}"))
    folder_bnw = Compound(label="Bolts-Nuts-Washers", children=bnw)

    # Heat Inserts (14x M2x4x3.2 + 4x M3x4x4.2 = 18 inserts)
    ins = []
    for idx, (fx, fy) in enumerate([(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)], 1):
        ins.append(styled(h_m2_ins, Location((fx, fy, FC_BOSS_H - 4.0)), c_brass, f"H_M2_Insert_FC_{idx}"))
    for idx, (cx, cy) in enumerate([(CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)], 1):
        ins.append(styled(h_m2_ins, Location((cx, cy, DUCT_H - 4.0)), c_brass, f"H_M2_Insert_Canopy_{idx}"))
    for idx, kx in enumerate((-8.0, 8.0), 1):
        ins.append(styled(h_m2_ins, Location((kx, 23.5, z_top - 4.0)), c_brass, f"H_M2_Insert_Cam_{idx}"))
    mtf_i = 0
    for mx_off in (-MTF_DX, MTF_DX):
        for my_off in (-MTF_DY, MTF_DY):
            mtf_i += 1
            ins.append(styled(h_m2_ins, Location((mx_off, MTF_Y + my_off, 0.0)), c_brass, f"H_M2_Insert_MTF_{mtf_i}"))
    for idx, (bx, by) in enumerate([(BATT_X, BATT_Y_FWD), (-BATT_X, BATT_Y_FWD), (-BATT_X, BATT_Y_AFT), (BATT_X, BATT_Y_AFT)], 1):
        ins.append(styled(h_m3_ins, Location((bx, by, 0.0)), c_brass, f"H_M3_Insert_Batt_{idx}"))
    folder_ins = Compound(label="Heat Inserts", children=ins)

    top_asm = Compound(label="IndoorScanDrone_Assembly", children=[folder_printed, folder_elec, folder_bnw, folder_ins])
    asm_path = CAD_DIR / "IndoorScanDrone_Assembly.step"
    export_step(top_asm, str(asm_path))
    print(f"Exported assembly: {asm_path} ({asm_path.stat().st_size / 1024:.1f} KB)")

    # 12 Solid Interference Checks
    pairs = [
        ("Frame vs Canopy", p_frame, p_canopy),
        ("Frame vs BatteryTray", p_frame, p_batt),
        ("Frame vs SpeedyBee_FC", p_frame, e_fc.moved(Location((0, 0, FC_BOSS_H)))),
        ("Frame vs LiPo_3S", p_frame, e_lipo.moved(Location((0, BATT_CENTER_Y, lipo_z)))),
        ("Frame vs MTF01", p_frame, e_mtf.moved(Location((0, MTF_Y, -1.6)))),
        ("LiPo_3S vs MTF01", e_lipo.moved(Location((0, BATT_CENTER_Y, lipo_z))), e_mtf.moved(Location((0, MTF_Y, -1.6)))),
        ("Canopy vs SpeedyBee_FC", p_canopy, e_fc.moved(Location((0, 0, FC_BOSS_H)))),
        ("Canopy vs XIAO", p_canopy, e_xiao.moved(Location((0, 0.0, 23.5)))),
        ("Canopy vs EP2_RX", p_canopy, e_rx.moved(Location((0, -13.5, 19.0)))),
        ("Canopy vs CameraMount", p_canopy, p_cam),
        ("BatteryTray vs LiPo_3S", p_batt, e_lipo.moved(Location((0, BATT_CENTER_Y, lipo_z)))),
        ("Frame vs Prop_FR", p_frame, e_prop.moved(Location((MOTOR_XY, MOTOR_XY, MOTOR_PAD_THK + 10.0)))),
    ]
    for name, a, b in pairs:
        inter = a.intersect(b)
        vol = 0.0 if inter is None else (inter.volume if hasattr(inter, "volume") else sum(getattr(s, "volume", 0.0) for s in inter))
        print(f"  INTERFERENCE {name:24s}: {'PASS' if vol < 0.05 else f'FAIL ({vol:.2f} mm^3)'}")
        assert vol < 0.05, f"Interference failed: {name} = {vol}"

    # Export print-oriented STLs & pack 3MF
    p_frame_stl = STL_TMP / "P_Frame_Main.stl"
    export_stl(p_frame, str(p_frame_stl), tolerance=0.05)

    p_canopy_print = Rotation(180, 0, 0) * p_canopy.moved(Location((0, 0, -z_top)))
    p_canopy_stl = STL_TMP / "P_Top_Canopy.stl"
    export_stl(p_canopy_print, str(p_canopy_stl), tolerance=0.05)

    p_batt_print = Rotation(180, 0, 0) * p_batt
    p_batt_stl = STL_TMP / "P_Battery_Tray.stl"
    export_stl(p_batt_print, str(p_batt_stl), tolerance=0.05)

    p_cam_print = p_cam.moved(Location((0, -23.5, -z_top)))
    p_cam_stl = STL_TMP / "P_Camera_Mount.stl"
    export_stl(p_cam_print, str(p_cam_stl), tolerance=0.05)

    out_3mf = CAD_DIR / "IndoorScanDrone_P2S_PLA_0.4.3mf"
    build_3mf_from_stls([
        ("P_Frame_Main", p_frame_stl, (100.0, 128.0, 0.0)),
        ("P_Top_Canopy", p_canopy_stl, (215.0, 70.0, 0.0)),
        ("P_Battery_Tray", p_batt_stl, (215.0, 150.0, 0.0)),
        ("P_Camera_Mount", p_cam_stl, (215.0, 210.0, 0.0)),
    ], out_3mf)
    print(f"Exported verified Rev 3 3MF: {out_3mf} ({out_3mf.stat().st_size / 1024:.1f} KB)")

if __name__ == "__main__":
    main()
