#!/usr/bin/env python3
"""
Parametric Metric (MMGS) CAD Generator for IndoorScan-25 (Rev 2 — Primary-Source Audited)
2.5" Ducted Indoor 3D-Scanning Quadcopter (PLA, Bambu P2S, 0.4mm nozzle)

Verified against official manufacturer docs:
- BetaFPV F4 2-3S 20A AIO FC V1: 26.0 x 26.0 mm diamond mount (R = 18.385 mm), SH1.0 4-pin USB port, 5V 3A BEC, UART1 free.
- T-Motor M1103 8000KV: 4-hole Ø9.0 mm (90 deg) M2 pattern, Ø14.4 x 14.0 mm envelope, 1.5 mm shaft, Ø4.8 mm circlip clearance.
- Gemfan Hurricane 2512: 2.5" (63.5 mm) tri-blade, 1.5 mm press-fit shaft.
- Seeed XIAO ESP32S3 Sense: 21.0 x 17.5 x 9.0 mm stacked, rear USB-C + microSD + U.FL access.
- Adafruit VL53L1X (#3967): 25.5 x 17.5 x 4.6 mm, 20.32 mm hole spacing, 27 deg nadir FoV cone.
- RDQ 2S 650mAh 60C LiHV (XT30): 63.0 x 17.0 x 16.0 mm pack -> 19.0 x 18.0 mm tray pocket (+2.0 mm strap clearance).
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
# Master Parametric Dimensions (mm) — Verified Official Specs
# ---------------------------------------------------------------------------
MOTOR_XY = 45.25           # Diagonal wheelbase = 2 * sqrt(2) * 45.25 = 127.99 mm (~128 mm)
PROP_DIA = 63.50           # 2.5 inch Gemfan 2512
TIP_CLEARANCE = 2.00       # Radial prop-tip clearance
DUCT_ID = PROP_DIA + 2.0 * TIP_CLEARANCE  # 67.50 mm
DUCT_WALL = 2.25           # 5 perimeters @ 0.45 mm
DUCT_OD = DUCT_ID + 2.0 * DUCT_WALL       # 72.00 mm
DUCT_H = 18.00             # Shroud height (prop sits cleanly inside at Z=12.2..16.4 mm)

DECK_THK = 3.20            # Central deck thickness
MOTOR_PAD_THK = 2.20       # Motor mount pad thickness (M2x4 -> 1.8 mm thread into M1103 base)

# Verified mounting coordinates
FC_MOUNT_R = 26.0 / math.sqrt(2.0)  # 18.385 mm (exact 26.0 x 26.0 mm BetaFPV F4 20A V1 diamond pattern)
FC_BOSS_H = 8.00
CANOPY_XY = 15.80          # 4x Canopy pillars at (+/-15.8, +/-15.8) — clear of rotated 30x30 FC & ducts
CANOPY_H = 18.00           # Canopy Z = 18.0..36.0 mm (generous clearance for 9 mm stacked XIAO Sense + SD + U.FL)
BATT_X = 13.00             # 4x Battery tray M3 mounts at (+/-13.0, +/-24.0)
BATT_Y = 24.00
BATT_TRAY_ZMIN = -23.40    # Z=-3.0 down to -23.40 (bottom ribs 2.4 mm -> 18.0 mm inner height for 16.0 mm LiHV + strap!)
TOF_Y = 37.00              # Downward VL53L1X center Y
TOF_HOLE_DX = 10.16        # 20.32 mm Adafruit mounting hole spacing

# Nominal hardware diameters (NO FDM clearance baked in; Finn uses XY comp in Bambu Studio)
M2_CLEAR_D = 2.00
M3_CLEAR_D = 3.00
M2_INSERT_D = 3.20         # INCLY M2x4x3.2 nominal OD
M2_INSERT_DEPTH = 5.00     # 4.0 mm insert + 1.0 mm clearance
M3_INSERT_D = 4.20         # INCLY M3x4x4.2 nominal OD
M3_INSERT_DEPTH = 5.00     # 4.0 mm insert + 1.0 mm clearance


def build_frame_main() -> Part:
    """Main ducted quadcopter frame (PLA, prints flat on Z=0, zero supports).
    4-hole Ø9.0 mm (90 deg) M2 motor pads for T-Motor M1103 8000KV + 26x26 mm FC diamond bosses."""
    motor_coords = [
        ( MOTOR_XY,  MOTOR_XY),
        (-MOTOR_XY,  MOTOR_XY),
        (-MOTOR_XY, -MOTOR_XY),
        ( MOTOR_XY, -MOTOR_XY),
    ]

    # Central rounded deck
    frame = extrude(RectangleRounded(58.0, 58.0, radius=9.0), amount=DECK_THK)

    # Front nose extension for downward Adafruit VL53L1X ToF sensor
    frame = frame + extrude(Location((0.0, 34.5)) * RectangleRounded(30.0, 19.0, radius=4.0), amount=6.0)

    for mx, my in motor_coords:
        # Outer duct ring
        duct_outer = Location((mx, my, 0)) * Cylinder(
            DUCT_OD / 2.0, DUCT_H, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        duct_inner = Location((mx, my, -0.5)) * Cylinder(
            DUCT_ID / 2.0, DUCT_H + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        frame = frame + (duct_outer - duct_inner)

        # Motor hub pad (Ø18.4 mm, thickness 2.2 mm)
        hub = Location((mx, my, 0)) * Cylinder(
            9.2, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        frame = frame + hub

        # 4 symmetric radial spokes at 45/135/225/315 deg (stiffer PLA duct, keeps 0/90/180/270 bolt holes in solid hub)
        for k in range(4):
            ang = 45.0 + k * 90.0
            spoke = (
                Location((mx, my, 0))
                * Rotation(0, 0, ang)
                * Location((DUCT_ID / 4.0, 0, 0))
                * Box(DUCT_ID / 2.0 + 1.0, 3.6, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
            )
            frame = frame + spoke

        # Stiffened diagonal arm beam (12 x 6 mm) connecting center deck to duct outer wall
        arm_ang = math.degrees(math.atan2(my, mx))
        arm_len = math.hypot(mx, my) - DUCT_OD / 2.0 + 6.0
        arm = (
            Rotation(0, 0, arm_ang)
            * Location((arm_len / 2.0, 0, 0))
            * Box(arm_len, 12.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        )
        frame = frame + arm

    # Perimeter bridges between adjacent ducts (4.5 x 6.0 mm for high torsional stiffness / low gyro noise)
    bridge_span = 2.0 * MOTOR_XY - DUCT_OD + 6.0
    for bx, by, ang in [
        (0.0,  MOTOR_XY, 0.0),
        (0.0, -MOTOR_XY, 0.0),
        ( MOTOR_XY, 0.0, 90.0),
        (-MOTOR_XY, 0.0, 90.0),
    ]:
        br = (
            Location((bx, by, 0))
            * Rotation(0, 0, ang)
            * Box(bridge_span, 4.5, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        )
        frame = frame + br

    # FC mounting bosses (4x exact 26.0 x 26.0 mm diamond pattern -> R = 18.385 mm, Ø7.6 mm OD)
    fc_pts = [(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)]
    for fx, fy in fc_pts:
        frame = frame + Location((fx, fy, 0)) * Cylinder(3.8, FC_BOSS_H, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Canopy mounting pillars (4x at +/-15.8, +/-15.8, Ø7.6 mm OD, height 18.0 mm)
    canopy_pts = [
        ( CANOPY_XY,  CANOPY_XY),
        (-CANOPY_XY,  CANOPY_XY),
        (-CANOPY_XY, -CANOPY_XY),
        ( CANOPY_XY, -CANOPY_XY),
    ]
    for cx, cy in canopy_pts:
        frame = frame + Location((cx, cy, 0)) * Cylinder(3.8, DUCT_H, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Battery Tray M3 insert bosses (4x at +/-13.0, +/-24.0, Ø8.4 mm OD -> 2.1 mm wall around Ø4.20 mm insert)
    batt_pts = [
        ( BATT_X,  BATT_Y),
        (-BATT_X,  BATT_Y),
        (-BATT_X, -BATT_Y),
        ( BATT_X, -BATT_Y),
    ]
    for bx, by in batt_pts:
        frame = frame + Location((bx, by, 0)) * Cylinder(4.2, 6.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # --- SUBTRACT ALL CUTOUTS & NOMINAL HOLES ---
    for mx, my in motor_coords:
        # Clean duct interior
        frame = frame - Location((mx, my, MOTOR_PAD_THK)) * Cylinder(
            DUCT_ID / 2.0, DUCT_H + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        # Center circlip / E-clip clearance bore (Ø4.80 mm)
        frame = frame - Location((mx, my, -0.5)) * Cylinder(
            2.40, MOTOR_PAD_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        # 4x M2 nominal motor mounting holes on Ø9.0 mm bolt circle (90 deg intervals — T-Motor M1103 spec!)
        for k in range(4):
            a = math.radians(k * 90.0)
            hx = mx + 4.5 * math.cos(a)
            hy = my + 4.5 * math.sin(a)
            frame = frame - Location((hx, hy, -0.5)) * Cylinder(
                M2_CLEAR_D / 2.0, MOTOR_PAD_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
            )

    # Ventilation slots under AIO FC/ESC MOSFETs (PLA thermal protection)
    for vx, vy, ang in [(6.5, 6.5, 45), (-6.5, 6.5, -45), (-6.5, -6.5, 45), (6.5, -6.5, -45)]:
        vsk = Location((vx, vy, -0.5)) * Rotation(0, 0, ang) * SlotOverall(11.0, 3.6)
        frame = frame - extrude(vsk, amount=DECK_THK + 2.0)

    # Center weight-relief / wire-pass hole
    frame = frame - Location((0, 0, -0.5)) * Cylinder(3.5, DECK_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # FC blind M2 insert holes (from top Z=8.0 down 5.0 mm, Ø3.20 mm straight)
    for fx, fy in fc_pts:
        frame = frame - Location((fx, fy, FC_BOSS_H - M2_INSERT_DEPTH)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )

    # Canopy pillar blind M2 insert holes (from top Z=18.0 down 5.0 mm, Ø3.20 mm straight)
    for cx, cy in canopy_pts:
        frame = frame - Location((cx, cy, DUCT_H - M2_INSERT_DEPTH)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )

    # Battery tray blind M3 insert holes (from bottom Z=0.0 up 5.0 mm, Ø4.20 mm straight)
    for bx, by in batt_pts:
        frame = frame - Location((bx, by, -0.2)) * Cylinder(
            M3_INSERT_D / 2.0, M3_INSERT_DEPTH + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )

    # VL53L1X ToF nadir optical window (12 x 8 mm -> 100% unobstructed 27 deg FoV cone) + 2x M2 insert holes
    frame = frame - Location((0.0, TOF_Y, -0.5)) * Box(12.0, 8.0, 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for tx in (-TOF_HOLE_DX, TOF_HOLE_DX):
        frame = frame - Location((tx, TOF_Y, -0.2)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )

    frame.label = "P_Frame_Main"
    return frame


def build_top_canopy() -> Part:
    """Ventilated PLA top canopy + internal XIAO ESP32S3 Sense cradle + front camera mount deck.
    Assembled Z = 18.0..36.0 mm (18 mm tall -> 10.5 mm internal room for stacked XIAO Sense + SD + U.FL).
    Prints upside-down flat on Z=36.0 face with ZERO supports."""
    z0 = DUCT_H          # 18.0
    h_tot = CANOPY_H     # 18.0 -> Z = 18.0..36.0

    shell = extrude(RectangleRounded(39.0, 39.0, radius=6.0), amount=h_tot).move(Location((0, 0, z0)))
    cavity = extrude(RectangleRounded(34.5, 34.5, radius=4.5), amount=h_tot - 2.4).move(Location((0, 0, z0 - 0.5)))
    canopy = shell - cavity

    # 4 full-height corner mounting bosses at (+/-15.8, +/-15.8) -> zero floating overhangs!
    for cx in (-CANOPY_XY, CANOPY_XY):
        for cy in (-CANOPY_XY, CANOPY_XY):
            canopy = canopy + Location((cx, cy, z0)) * Cylinder(4.0, h_tot, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Front camera mount boss block (Y = +19.5..+25.0, Z = 27.5..36.0)
    canopy = canopy + Location((0, 22.0, z0 + h_tot - 8.5)) * Box(24.0, 6.5, 8.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Internal XIAO ESP32S3 Sense cradle rails on underside of roof (XIAO is 17.5 wide x 21.0 long)
    for sx in (-10.0, 10.0):
        canopy = canopy + Location((sx, -1.0, z0 + h_tot - 9.5)) * Box(2.2, 22.0, 7.1, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # --- SUBTRACT HOLES & COOLING / ACCESS WINDOWS ---
    for cx in (-CANOPY_XY, CANOPY_XY):
        for cy in (-CANOPY_XY, CANOPY_XY):
            hole = Location((cx, cy, z0 - 0.5)) * Cylinder(M2_CLEAR_D / 2.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            access = Location((cx, cy, z0 + 3.2)) * Cylinder(2.5, h_tot, align=(Align.CENTER, Align.CENTER, Align.MIN))
            canopy = canopy - hole - access

    # Side cooling + FC SH1.0 4-pin USB adapter access windows (20 x 9.5 mm)
    for side in (-1, 1):
        canopy = canopy - Location((side * 18.5, 0.0, z0 + 3.5)) * Box(6.0, 20.0, 9.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Wide rear USB-C + microSD insertion + U.FL antenna exit window (18 x 11.5 mm)
    canopy = canopy - Location((0.0, -18.5, z0 + 3.0)) * Box(18.0, 6.0, 11.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Front OV2640 FPC ribbon cable pass-through slot
    canopy = canopy - Location((0.0, 18.5, z0 + 3.5)) * Box(14.0, 6.0, 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Top roof ventilation slots (3x)
    for ty in (-8.0, 0.0, 8.0):
        tsk = Location((0.0, ty, z0 + h_tot - 3.5)) * SlotOverall(18.0, 3.2)
        canopy = canopy - extrude(tsk, amount=4.0)

    # 2x M2 blind heat-set insert holes on top of front camera deck (Z=36.0 down 5.0 mm, Ø3.20 mm straight)
    for kx in (-8.0, 8.0):
        canopy = canopy - Location((kx, 22.0, z0 + h_tot - M2_INSERT_DEPTH)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )

    canopy.label = "P_Top_Canopy"
    return canopy


def build_camera_mount() -> Part:
    """Angled (10 deg downward) OV2640 camera bracket mounted to front of Top Canopy at Z=36.0."""
    z_base = DUCT_H + CANOPY_H  # 36.0
    flange = Location((0, 22.0, z_base)) * Box(24.0, 6.5, 2.4, align=(Align.CENTER, Align.CENTER, Align.MIN))

    shroud = (
        Location((0, 26.7, z_base + 7.2))
        * Rotation(-10.0, 0, 0)
        * Box(13.5, 9.0, 13.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    shroud = shroud - Location((0, 26.7, z_base - 10.0)) * Box(20.0, 20.0, 20.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    gusset = Location((0, 24.3, z_base)) * Box(13.5, 5.0, 8.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    cam_mnt = flange + shroud + gusset

    pocket = (
        Location((0, 25.7, z_base + 7.2))
        * Rotation(-10.0, 0, 0)
        * Box(9.0, 8.0, 9.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    lens_hole = (
        Location((0, 29.3, z_base + 6.7))
        * Rotation(-10.0, 0, 0)
        * Rotation(90.0, 0, 0)
        * Cylinder(4.0, 8.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    cam_mnt = cam_mnt - pocket - lens_hole

    for kx in (-8.0, 8.0):
        cam_mnt = cam_mnt - Location((kx, 22.0, z_base - 0.5)) * Cylinder(
            M2_CLEAR_D / 2.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )

    cam_mnt.label = "P_Camera_Mount"
    return cam_mnt


def build_battery_tray() -> Part:
    """Under-slung battery cradle sized for verified RDQ 2S 650mAh LiHV (63 x 17 x 16 mm).
    Inner pocket: 19.0 mm wide x 18.0 mm tall (+2.0 mm strap clearance), open ends for 63 mm pack + XT30 lead.
    Bolts to Main Frame underside at (+/-13.0, +/-24.0) with 4x M3x8 SHCS."""
    tray = extrude(RectangleRounded(34.0, 56.0, radius=4.5), amount=3.0).move(Location((0, 0, -3.0)))

    # 2 side walls: inner span = 19.0 mm (X = +/-9.5), wall = 2.25 mm -> center at +/-10.625 mm
    wall_h = -3.0 - BATT_TRAY_ZMIN  # 20.4 mm
    for sx in (-10.625, 10.625):
        tray = tray + Location((sx, 0.0, BATT_TRAY_ZMIN)) * Box(2.25, 52.0, wall_h, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 3 bottom cross-bars (Z = -23.4..-21.0 -> 18.0 mm inner vertical pocket for 16.0 mm tall pack!)
    for ry in (-20.0, 0.0, 20.0):
        tray = tray + Location((0.0, ry, BATT_TRAY_ZMIN)) * Box(23.5, 6.0, 2.4, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 4x M3 nominal clearance holes at (+/-13.0, +/-24.0)
    for bx in (-BATT_X, BATT_X):
        for by in (-BATT_Y, BATT_Y):
            tray = tray - Location((bx, by, -3.5)) * Cylinder(M3_CLEAR_D / 2.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Center weight-relief cutout
    tray = tray - Location((0, 0, -3.5)) * Box(14.0, 36.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 16 x 2.8 mm Velcro strap slots
    for sx in (-10.625, 10.625):
        tray = tray - Location((sx, 0.0, -13.0)) * Box(4.0, 16.0, 2.8, align=(Align.CENTER, Align.CENTER, Align.CENTER))

    tray.label = "P_Battery_Tray"
    return tray


# ---------------------------------------------------------------------------
# Electronics Models (Verified Official Envelopes)
# ---------------------------------------------------------------------------

def build_aio_fc() -> Part:
    """BetaFPV F4 2-3S 20A AIO FC V1 (30 x 30 mm PCB, exact 26.0 x 26.0 mm holes, SH1.0 USB)."""
    pcb = extrude(RectangleRounded(30.0, 30.0, radius=3.0), amount=1.6)
    mcu = Location((0, 0, 1.6)) * Box(14.0, 14.0, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    sh1 = Location((0, -13.5, 1.6)) * Box(6.0, 4.5, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    fc = pcb + mcu + sh1
    for x in (-13.0, 13.0):
        for y in (-13.0, 13.0):
            fc = fc - Location((x, y, -0.5)) * Cylinder(1.1, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    fc = Rotation(0, 0, 45.0) * fc
    fc.label = "E_AIO_FC_BetaFPV_F4_20A"
    return fc


def build_motor_1103() -> Part:
    """T-Motor M1103 8000KV (verified Ø14.4 x 10.0 mm body + Ø1.5 x 4.0 mm shaft = 14.0 mm)."""
    base = Cylinder(6.8, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bell = Location((0, 0, 2.0)) * Cylinder(7.2, 8.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    shaft = Location((0, 0, 10.0)) * Cylinder(0.75, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    m = base + bell + shaft
    m.label = "E_Motor_1103_8000KV"
    return m


def build_prop_2512() -> Part:
    """Gemfan Hurricane 2512 2.5" (63.5 mm) tri-blade propeller (1.5 mm press-fit)."""
    prop = Cylinder(3.5, 4.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for k in range(3):
        blade = (
            Rotation(0, 0, k * 120.0)
            * Location((16.5, 0, 2.1))
            * Rotation(14.0, 0, 0)
            * Box(30.0, 7.5, 1.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        )
        prop = prop + blade
    prop = prop - Location((0, 0, -0.5)) * Cylinder(0.75, 5.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    prop.label = "E_Prop_2512_3Blade"
    return prop


def build_xiao_esp32s3() -> Part:
    """Seeed Studio XIAO ESP32S3 Sense (verified 17.5 x 21.0 x 9.0 mm stacked with B2B Sense shield)."""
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


def build_vl53l1x() -> Part:
    """Adafruit VL53L1X #3967 (verified 25.5 x 17.5 x 4.6 mm)."""
    pcb = extrude(RectangleRounded(25.5, 17.5, radius=2.5), amount=1.6)
    sensor = Location((0, 0, -1.6)) * Box(4.9, 2.5, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
    tof = pcb + sensor
    for x in (-TOF_HOLE_DX, TOF_HOLE_DX):
        tof = tof - Location((x, 0, -0.5)) * Cylinder(1.25, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    tof.label = "E_VL53L1X_ToF"
    return tof


def build_lipo_2s() -> Part:
    """RDQ Series 7.6V 2S 650mAh 60C LiHV (verified 17.0 x 63.0 x 16.0 mm)."""
    batt = Box(17.0, 63.0, 16.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    batt.label = "E_LiPo_2S_650mAh"
    return batt


# ---------------------------------------------------------------------------
# Standard Hardware
# ---------------------------------------------------------------------------

def build_shcs(dia: float, length: float, head_d: float, head_h: float, name: str) -> Part:
    bolt = (
        Location((0, 0, -length)) * Cylinder(dia / 2.0, length, align=(Align.CENTER, Align.CENTER, Align.MIN))
        + Cylinder(head_d / 2.0, head_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )
    bolt.label = name
    return bolt

def build_washer(id_d: float, od_d: float, thk: float, name: str) -> Part:
    w = Cylinder(od_d / 2.0, thk, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Location((0, 0, -0.2)) * Cylinder(
        id_d / 2.0, thk + 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    w.label = name
    return w

def build_heat_insert(id_d: float, od_d: float, length: float, name: str) -> Part:
    ins = Cylinder(od_d / 2.0, length, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Location((0, 0, -0.2)) * Cylinder(
        id_d / 2.0, length + 0.4, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    ins.label = name
    return ins


def build_3mf_from_stls(stl_entries, out_3mf: Path):
    import trimesh
    model_ns = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    ET.register_namespace("", model_ns)
    model = ET.Element(f"{{{model_ns}}}model", unit="millimeter")
    meta = ET.SubElement(model, f"{{{model_ns}}}metadata", name="Title")
    meta.text = "IndoorScan-25 PLA Print Plate (Bambu P2S, 0.4mm nozzle, 0 supports)"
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
    p_frame = build_frame_main()
    p_canopy = build_top_canopy()
    p_cam = build_camera_mount()
    p_batt = build_battery_tray()

    e_fc = build_aio_fc()
    e_motor = build_motor_1103()
    e_prop = build_prop_2512()
    e_xiao = build_xiao_esp32s3()
    e_cam = build_ov2640_cam()
    e_tof = build_vl53l1x()
    e_lipo = build_lipo_2s()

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
        e_fc, e_motor, e_prop, e_xiao, e_cam, e_tof, e_lipo,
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
        ( MOTOR_XY,  MOTOR_XY, "M2_FR"),
        (-MOTOR_XY,  MOTOR_XY, "M4_FL"),
        (-MOTOR_XY, -MOTOR_XY, "M3_RL"),
        ( MOTOR_XY, -MOTOR_XY, "M1_RR"),
    ]
    z_top = DUCT_H + CANOPY_H  # 36.0
    lipo_z = -12.0             # Z = -20.0..-4.0 (1.0 mm clear of top plate at -3.0 and bottom ribs at -21.0!)

    folder_printed = Compound(label="Printed Parts", children=[
        styled(p_frame, Location(), c_frame, "P_Frame_Main"),
        styled(p_canopy, Location(), c_canopy, "P_Top_Canopy"),
        styled(p_cam, Location(), c_cam, "P_Camera_Mount"),
        styled(p_batt, Location(), c_batt, "P_Battery_Tray"),
    ])

    elec_children = [
        styled(e_fc, Location((0, 0, FC_BOSS_H)), c_pcb, "E_AIO_FC_BetaFPV_F4_20A"),
        styled(e_xiao, Location((0, -1.0, 21.5)), c_pcb, "E_XIAO_ESP32S3_Sense"),
        styled(e_cam, Location((0, 26.3, z_top + 7.2)) * Rotation(-10.0, 0, 0), c_lipo, "E_OV2640_Camera"),
        styled(e_tof, Location((0, TOF_Y, -1.6)), Color(0.12, 0.12, 0.45), "E_VL53L1X_ToF"),
        styled(e_lipo, Location((0, 0, lipo_z)), c_lipo, "E_LiPo_2S_650mAh"),
    ]
    for mx, my, tag in motor_coords:
        elec_children.append(styled(e_motor, Location((mx, my, MOTOR_PAD_THK)), c_motor, f"E_Motor_{tag}"))
        elec_children.append(styled(e_prop, Location((mx, my, MOTOR_PAD_THK + 10.0)), c_prop, f"E_Prop_{tag}"))
    folder_elec = Compound(label="Electronics", children=elec_children)

    # Bolts-Nuts-Washers (16x M2x4 + 4x M2x6 + 8x M2x8 + 4x M3x8 = 32 bolts, 12 washers)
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
        bnw.append(styled(h_m2_w, Location((kx, 22.0, z_top + 2.4)), c_motor, f"H_M2_Washer_Cam_{idx}"))
        bnw.append(styled(h_m2x6, Location((kx, 22.0, z_top + 2.7)), c_steel, f"H_M2x6_Cam_{idx}"))
    for idx, tx in enumerate((-TOF_HOLE_DX, TOF_HOLE_DX), 1):
        bnw.append(styled(h_m2_w, Location((tx, TOF_Y, -1.9)), c_motor, f"H_M2_Washer_ToF_{idx}"))
        bnw.append(styled(h_m2x6, Location((tx, TOF_Y, -1.9)) * Rotation(180, 0, 0), c_steel, f"H_M2x6_ToF_{idx}"))
    for idx, (bx, by) in enumerate([(BATT_X, BATT_Y), (-BATT_X, BATT_Y), (-BATT_X, -BATT_Y), (BATT_X, -BATT_Y)], 1):
        bnw.append(styled(h_m3_w, Location((bx, by, -3.5)), c_motor, f"H_M3_Washer_Batt_{idx}"))
        bnw.append(styled(h_m3x8, Location((bx, by, -3.5)) * Rotation(180, 0, 0), c_steel, f"H_M3x8_Batt_{idx}"))
    folder_bnw = Compound(label="Bolts-Nuts-Washers", children=bnw)

    ins = []
    for idx, (fx, fy) in enumerate([(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)], 1):
        ins.append(styled(h_m2_ins, Location((fx, fy, FC_BOSS_H - 4.0)), c_brass, f"H_M2_Insert_FC_{idx}"))
    for idx, (cx, cy) in enumerate([(CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)], 1):
        ins.append(styled(h_m2_ins, Location((cx, cy, DUCT_H - 4.0)), c_brass, f"H_M2_Insert_Canopy_{idx}"))
    for idx, kx in enumerate((-8.0, 8.0), 1):
        ins.append(styled(h_m2_ins, Location((kx, 22.0, z_top - 4.0)), c_brass, f"H_M2_Insert_Cam_{idx}"))
    for idx, tx in enumerate((-TOF_HOLE_DX, TOF_HOLE_DX), 1):
        ins.append(styled(h_m2_ins, Location((tx, TOF_Y, 0.0)), c_brass, f"H_M2_Insert_ToF_{idx}"))
    for idx, (bx, by) in enumerate([(BATT_X, BATT_Y), (-BATT_X, BATT_Y), (-BATT_X, -BATT_Y), (BATT_X, -BATT_Y)], 1):
        ins.append(styled(h_m3_ins, Location((bx, by, 0.0)), c_brass, f"H_M3_Insert_Batt_{idx}"))
    folder_ins = Compound(label="Heat Inserts", children=ins)

    top_asm = Compound(label="IndoorScanDrone_Assembly", children=[folder_printed, folder_elec, folder_bnw, folder_ins])
    asm_path = CAD_DIR / "IndoorScanDrone_Assembly.step"
    export_step(top_asm, str(asm_path))
    print(f"Exported assembly: {asm_path} ({asm_path.stat().st_size / 1024:.1f} KB)")

    # Interference checks
    pairs = [
        ("Frame vs Canopy", p_frame, p_canopy),
        ("Frame vs BatteryTray", p_frame, p_batt),
        ("Frame vs AIO_FC", p_frame, e_fc.moved(Location((0, 0, FC_BOSS_H)))),
        ("Frame vs LiPo", p_frame, e_lipo.moved(Location((0, 0, lipo_z)))),
        ("Frame vs ToF", p_frame, e_tof.moved(Location((0, TOF_Y, -1.6)))),
        ("Canopy vs AIO_FC", p_canopy, e_fc.moved(Location((0, 0, FC_BOSS_H)))),
        ("Canopy vs XIAO", p_canopy, e_xiao.moved(Location((0, -1.0, 21.5)))),
        ("Canopy vs CameraMount", p_canopy, p_cam),
        ("BatteryTray vs LiPo", p_batt, e_lipo.moved(Location((0, 0, lipo_z)))),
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

    p_cam_print = p_cam.moved(Location((0, -22.0, -z_top)))
    p_cam_stl = STL_TMP / "P_Camera_Mount.stl"
    export_stl(p_cam_print, str(p_cam_stl), tolerance=0.05)

    out_3mf = CAD_DIR / "IndoorScanDrone_P2S_PLA_0.4.3mf"
    build_3mf_from_stls([
        ("P_Frame_Main", p_frame_stl, (100.0, 128.0, 0.0)),
        ("P_Top_Canopy", p_canopy_stl, (215.0, 70.0, 0.0)),
        ("P_Battery_Tray", p_batt_stl, (215.0, 150.0, 0.0)),
        ("P_Camera_Mount", p_cam_stl, (215.0, 210.0, 0.0)),
    ], out_3mf)
    print(f"Exported verified 3MF: {out_3mf} ({out_3mf.stat().st_size / 1024:.1f} KB)")

if __name__ == "__main__":
    main()
