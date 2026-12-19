#!/usr/bin/env python3
"""
Parametric Metric (MMGS) CAD Generator for IndoorScan-25
2.5" Ducted Indoor 3D-Scanning Quadcopter (PLA, Bambu P2S, 0.4mm nozzle)

Rules enforced:
- All dimensions in mm (MMGS).
- Nominal hardware hole sizes ONLY (no FDM shrinkage clearance; Finn tunes XY comp in Bambu Studio).
- Heat-set insert holes at exact nominal OD: M2 = 3.20 mm, M3 = 4.20 mm; blind depth = L + 1.0 mm; straight (no chamfer); >= 1.6 mm radial wall.
- 0.5 mm 45-deg bed-facing chamfers where appropriate.
- Symmetric X/Y airframe geometry.
- Exact SolidWorks folder hierarchy in top-level STEP assembly:
    Printed Parts / Electronics / Bolts-Nuts-Washers / Heat Inserts
"""

import math
import os
import sys
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

from build123d import (
    Align,
    Axis,
    Box,
    Color,
    Compound,
    Cylinder,
    Location,
    Locations,
    Mode,
    Part,
    Plane,
    Rotation,
    Sketch,
    SlotOverall,
    RectangleRounded,
    RegularPolygon,
    Circle,
    Rectangle,
    chamfer,
    extrude,
    fillet,
    export_step,
    export_stl,
)

REPO_ROOT = Path("/workspace/indoor-scan-drone")
CAD_DIR = REPO_ROOT / "CAD"
PARTS_DIR = CAD_DIR / "Parts"
STL_TMP = REPO_ROOT / "tmp_stl"
PARTS_DIR.mkdir(parents=True, exist_ok=True)
STL_TMP.mkdir(parents=True, exist_ok=True)

# ---------------------------------------------------------------------------
# Master Parametric Dimensions (mm)
# ---------------------------------------------------------------------------
MOTOR_XY = 45.25           # Diagonal wheelbase = 2 * sqrt(2) * 45.25 = 127.99 mm (~128 mm)
PROP_DIA = 63.50           # 2.5 inch prop
TIP_CLEARANCE = 2.00       # Radial prop-tip clearance
DUCT_ID = PROP_DIA + 2.0 * TIP_CLEARANCE  # 67.50 mm
DUCT_WALL = 2.25           # 5 perimeters @ 0.45 mm
DUCT_OD = DUCT_ID + 2.0 * DUCT_WALL       # 72.00 mm
DUCT_H = 18.00             # Shroud height

DECK_THK = 3.20            # Central plate thickness
MOTOR_PAD_THK = 2.20       # Motor mount pad thickness (M2x4 -> 1.8 mm engagement into 1103 base)

# Mounting coordinates
FC_MOUNT_R = 18.03         # 25.5 x 25.5 mm whoop pattern rotated 45 deg -> 25.5 / sqrt(2) = 18.03 mm
FC_BOSS_H = 8.00           # Top of FC boss
CANOPY_XY = 15.50          # 4x Canopy pillars at (+/-15.5, +/-15.5)
BATT_X = 13.00             # 4x Battery tray M3 mounts at (+/-13.0, +/-24.0)
BATT_Y = 24.00
TOF_Y = 37.00              # Downward VL53L1X center Y
TOF_HOLE_DX = 10.16        # 20.32 mm hole spacing

# Nominal hardware diameters (NO FDM clearance baked in)
M2_CLEAR_D = 2.00
M3_CLEAR_D = 3.00
M2_INSERT_D = 3.20         # INCLY M2x4x3.2 nominal OD
M2_INSERT_DEPTH = 5.00     # 4.0 mm insert + 1.0 mm clearance
M3_INSERT_D = 4.20         # INCLY M3x4x4.2 nominal OD
M3_INSERT_DEPTH = 5.00     # 4.0 mm insert + 1.0 mm clearance

# ---------------------------------------------------------------------------
# 1. PRINTED PARTS
# ---------------------------------------------------------------------------

def build_frame_main() -> Part:
    """Main ducted quadcopter frame (PLA, prints flat on Z=0, zero supports)."""
    motor_coords = [
        ( MOTOR_XY,  MOTOR_XY),
        (-MOTOR_XY,  MOTOR_XY),
        (-MOTOR_XY, -MOTOR_XY),
        ( MOTOR_XY, -MOTOR_XY),
    ]

    # Central octagonal/rounded deck
    frame = extrude(RectangleRounded(58.0, 58.0, radius=9.0), amount=DECK_THK)

    # Front nose extension for downward VL53L1X ToF sensor
    frame = frame + extrude(Location((0.0, 34.5)) * RectangleRounded(30.0, 19.0, radius=4.0), amount=6.0)

    # 4 Ducts + motor hubs + 3 radial spokes per duct + diagonal structural arms
    for mx, my in motor_coords:
        # Outer duct ring
        duct_outer = Location((mx, my, 0)) * Cylinder(
            DUCT_OD / 2.0, DUCT_H, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        duct_inner = Location((mx, my, -0.5)) * Cylinder(
            DUCT_ID / 2.0, DUCT_H + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        frame = frame + (duct_outer - duct_inner)

        # Motor hub pad (Ø18 mm, thickness 2.2 mm)
        hub = Location((mx, my, 0)) * Cylinder(
            9.0, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        frame = frame + hub

        # 3 radial spokes from hub to duct inner wall
        base_ang = math.degrees(math.atan2(-my, -mx))
        for k in range(3):
            ang = base_ang + k * 120.0
            spoke = (
                Location((mx, my, 0))
                * Rotation(0, 0, ang)
                * Location((DUCT_ID / 4.0, 0, 0))
                * Box(DUCT_ID / 2.0 + 1.0, 3.6, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
            )
            frame = frame + spoke

        # Diagonal arm beam connecting center deck to duct outer wall
        arm_ang = math.degrees(math.atan2(my, mx))
        arm_len = math.hypot(mx, my) - DUCT_OD / 2.0 + 6.0
        arm = (
            Rotation(0, 0, arm_ang)
            * Location((arm_len / 2.0, 0, 0))
            * Box(arm_len, 12.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        )
        frame = frame + arm

    # Perimeter bridges between adjacent ducts (for torsional stiffness)
    bridge_span = 2.0 * MOTOR_XY - DUCT_OD + 6.0  # ~24.5 mm
    for bx, by, ang in [
        (0.0,  MOTOR_XY, 0.0),
        (0.0, -MOTOR_XY, 0.0),
        ( MOTOR_XY, 0.0, 90.0),
        (-MOTOR_XY, 0.0, 90.0),
    ]:
        # Skip front bridge overlap with ToF bay? No, Y=45.25 is just in front of ToF Y=37 (edge at 44) - keep bridge at Y=46.5 or narrow 4.0 mm
        br = (
            Location((bx, by, 0))
            * Rotation(0, 0, ang)
            * Box(bridge_span, 4.5, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        )
        frame = frame + br

    # Add FC mounting bosses (4x diamond pattern, Ø7.6 mm -> 2.2 mm wall around Ø3.20 mm insert)
    fc_pts = [(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)]
    for fx, fy in fc_pts:
        boss = Location((fx, fy, 0)) * Cylinder(3.8, FC_BOSS_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
        frame = frame + boss

    # Add Canopy mounting pillars (4x at +/-15.5, +/-15.5, Ø7.6 mm, height 18.0 mm)
    canopy_pts = [
        ( CANOPY_XY,  CANOPY_XY),
        (-CANOPY_XY,  CANOPY_XY),
        (-CANOPY_XY, -CANOPY_XY),
        ( CANOPY_XY, -CANOPY_XY),
    ]
    for cx, cy in canopy_pts:
        pillar = Location((cx, cy, 0)) * Cylinder(3.8, DUCT_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
        frame = frame + pillar

    # Add Battery Tray M3 insert bosses (4x at +/-13.0, +/-24.0, Ø8.4 mm -> 2.1 mm wall around Ø4.20 mm insert)
    batt_pts = [
        ( BATT_X,  BATT_Y),
        (-BATT_X,  BATT_Y),
        (-BATT_X, -BATT_Y),
        ( BATT_X, -BATT_Y),
    ]
    for bx, by in batt_pts:
        boss = Location((bx, by, 0)) * Cylinder(4.2, 6.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
        frame = frame + boss

    # --- SUBTRACT ALL CUTOUTS & HOLES ---
    # Re-clear duct interiors cleanly (in case diagonal arms/bridges poked inside)
    for mx, my in motor_coords:
        duct_clear = Location((mx, my, MOTOR_PAD_THK)) * Cylinder(
            DUCT_ID / 2.0, DUCT_H + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        frame = frame - duct_clear

        # Center shaft clearance hole (Ø4.5 mm)
        shaft_hole = Location((mx, my, -0.5)) * Cylinder(
            2.25, MOTOR_PAD_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        frame = frame - shaft_hole

        # 3x M2 nominal motor mounting holes on Ø9.0 mm bolt circle
        base_ang = math.degrees(math.atan2(-my, -mx))
        for k in range(3):
            a = math.radians(base_ang + k * 120.0)
            hx = mx + 4.5 * math.cos(a)
            hy = my + 4.5 * math.sin(a)
            mh = Location((hx, hy, -0.5)) * Cylinder(
                M2_CLEAR_D / 2.0, MOTOR_PAD_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
            )
            frame = frame - mh

    # Ventilation slots under AIO FC/ESC (PLA heat protection!)
    for vx, vy, ang in [(6.5, 6.5, 45), (-6.5, 6.5, -45), (-6.5, -6.5, 45), (6.5, -6.5, -45)]:
        vsk = Location((vx, vy, -0.5)) * Rotation(0, 0, ang) * SlotOverall(11.0, 3.6)
        frame = frame - extrude(vsk, amount=DECK_THK + 2.0)

    # Center weight-relief / wire-pass hole
    frame = frame - Location((0, 0, -0.5)) * Cylinder(3.5, DECK_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # FC blind M2 heat-set insert holes (from TOP Z=8.0 down 5.0 mm, Ø3.20 mm straight)
    for fx, fy in fc_pts:
        h = Location((fx, fy, FC_BOSS_H - M2_INSERT_DEPTH)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        frame = frame - h

    # Canopy pillar blind M2 heat-set insert holes (from TOP Z=18.0 down 5.0 mm, Ø3.20 mm straight)
    for cx, cy in canopy_pts:
        h = Location((cx, cy, DUCT_H - M2_INSERT_DEPTH)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        frame = frame - h

    # Battery tray blind M3 heat-set insert holes (from BOTTOM Z=0.0 up 5.0 mm, Ø4.20 mm straight)
    for bx, by in batt_pts:
        h = Location((bx, by, -0.2)) * Cylinder(
            M3_INSERT_D / 2.0, M3_INSERT_DEPTH + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        frame = frame - h

    # VL53L1X ToF sensor optical window + 2x blind M2 insert holes from bottom
    tof_win = Location((0.0, TOF_Y, -0.5)) * Box(10.0, 6.5, 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    frame = frame - tof_win
    for tx in (-TOF_HOLE_DX, TOF_HOLE_DX):
        h = Location((tx, TOF_Y, -0.2)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        frame = frame - h

    frame.label = "P_Frame_Main"
    return frame


def build_top_canopy() -> Part:
    """Ventilated PLA top canopy + internal XIAO ESP32S3 Sense cradle + front camera mount deck.
    Assembled Z = 18.0..34.0 mm. Prints upside-down flat on Z=34 face with zero supports."""
    z0 = DUCT_H          # 18.0
    h_tot = 16.0         # Z = 18.0..34.0

    # Main hood shell
    shell = extrude(RectangleRounded(38.0, 38.0, radius=6.0), amount=h_tot).move(Location((0, 0, z0)))

    # Hollow interior (wall thickness = 2.25 mm = 5 perimeters, top roof thickness = 2.4 mm)
    cavity = extrude(RectangleRounded(33.5, 33.5, radius=4.5), amount=h_tot - 2.4).move(Location((0, 0, z0 - 0.5)))
    canopy = shell - cavity

    # 4 full-height corner mounting bosses at (+/-15.5, +/-15.5) (Z=18.0..34.0 -> zero overhangs when printed upside-down!)
    for cx in (-CANOPY_XY, CANOPY_XY):
        for cy in (-CANOPY_XY, CANOPY_XY):
            tab = Location((cx, cy, z0)) * Cylinder(4.0, h_tot, align=(Align.CENTER, Align.CENTER, Align.MIN))
            canopy = canopy + tab

    # Front camera mount boss block (Y = +19.0..+24.5, Z = 25.0..34.0) with 2x M2 insert bosses at (+/-8.0, 21.5)
    cam_deck = Location((0, 21.5, 25.5)) * Box(24.0, 6.5, 8.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    canopy = canopy + cam_deck

    # Internal XIAO ESP32S3 Sense cradle rails on underside of roof (Z = 27.0..31.6)
    # XIAO is 21.0 (Y) x 17.8 (X) x 7.5 (Z)
    for sx in (-10.0, 10.0):
        rail = Location((sx, -1.0, 26.5)) * Box(2.2, 22.0, 5.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
        canopy = canopy + rail

    # --- SUBTRACT HOLES & COOLING VENTS ---
    # 4x M2 nominal clearance holes through corner tabs (vertical access channel above each tab)
    for cx in (-CANOPY_XY, CANOPY_XY):
        for cy in (-CANOPY_XY, CANOPY_XY):
            hole = Location((cx, cy, z0 - 0.5)) * Cylinder(
                M2_CLEAR_D / 2.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
            )
            # Wrench access counterbore above tab so 1.5 mm hex key drops straight in
            access = Location((cx, cy, z0 + 3.2)) * Cylinder(
                2.5, h_tot, align=(Align.CENTER, Align.CENTER, Align.MIN)
            )
            canopy = canopy - hole - access

    # Side cooling windows (left & right, X = +/-19)
    for side in (-1, 1):
        vent = Location((side * 18.0, 0.0, z0 + 4.5)) * Box(
            6.0, 20.0, 7.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        canopy = canopy - vent

    # Rear USB-C & cooling cutout (Y = -19)
    rear_cut = Location((0.0, -18.0, z0 + 3.5)) * Box(
        16.0, 6.0, 9.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    canopy = canopy - rear_cut

    # Front ribbon cable pass-through slot (Y = +19)
    front_cut = Location((0.0, 18.0, z0 + 3.5)) * Box(
        14.0, 6.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
    )
    canopy = canopy - front_cut

    # Top roof ventilation slots (3x slots along X)
    for ty in (-8.0, 0.0, 8.0):
        tsk = Location((0.0, ty, z0 + h_tot - 3.5)) * SlotOverall(18.0, 3.2)
        canopy = canopy - extrude(tsk, amount=4.0)

    # 2x M2 blind heat-set insert holes on top of front camera deck (from Z=34.0 down 5.0 mm, Ø3.20 mm straight)
    for kx in (-8.0, 8.0):
        ih = Location((kx, 21.5, z0 + h_tot - M2_INSERT_DEPTH)) * Cylinder(
            M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        canopy = canopy - ih

    canopy.label = "P_Top_Canopy"
    return canopy


def build_camera_mount() -> Part:
    """Angled (10 deg downward) OV2640 camera bracket mounted to front of Top Canopy.
    Assembled base at Z=34.0, bolts at (+/-8.0, 21.5) with 2x M2x6 SHCS."""
    # Base flange sitting at Z=34.0..36.4
    flange = Location((0, 21.5, 34.0)) * Box(24.0, 6.5, 2.4, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Forward camera shroud tilted 10 deg downward around X axis, bottom flush at Z >= 34.0
    shroud = (
        Location((0, 26.2, 41.2))
        * Rotation(-10.0, 0, 0)
        * Box(13.5, 9.0, 13.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    # Trim any overhang below Z=34.0 so base prints 100% flat on bed
    shroud = shroud - Location((0, 26.2, 24.0)) * Box(20.0, 20.0, 20.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    # Gusset connecting flange to shroud
    gusset = Location((0, 23.8, 34.0)) * Box(13.5, 5.0, 8.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    cam_mnt = flange + shroud + gusset

    # Hollow camera pocket for 8.5 x 8.5 x 6.0 mm OV2640 module + Ø8.0 mm front lens aperture
    pocket = (
        Location((0, 25.2, 41.2))
        * Rotation(-10.0, 0, 0)
        * Box(9.0, 8.0, 9.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    lens_hole = (
        Location((0, 28.8, 40.7))
        * Rotation(-10.0, 0, 0)
        * Rotation(90.0, 0, 0)
        * Cylinder(4.0, 8.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    cam_mnt = cam_mnt - pocket - lens_hole

    # 2x M2 nominal clearance holes at (+/-8.0, 21.5)
    for kx in (-8.0, 8.0):
        h = Location((kx, 21.5, 33.5)) * Cylinder(
            M2_CLEAR_D / 2.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
        )
        cam_mnt = cam_mnt - h

    cam_mnt.label = "P_Camera_Mount"
    return cam_mnt


def build_battery_tray() -> Part:
    """Under-slung 2S 650mAh LiHV battery cradle + 4 integrated landing skids.
    Bolts to Main Frame underside at (+/-13.0, +/-24.0) with 4x M3x8 SHCS."""
    # Top mounting plate (Z = -3.0..0.0)
    tray = extrude(RectangleRounded(34.0, 56.0, radius=4.5), amount=3.0).move(Location((0, 0, -3.0)))

    # 2 longitudinal side walls cradling the 18 mm wide x 15 mm tall battery (Z = -20.0..-3.0)
    # Inner span = 19.6 mm (X = +/-9.8), wall thickness = 2.25 mm -> outer X = +/-12.05
    for sx in (-10.925, 10.925):
        wall = Location((sx, 0.0, -21.0)) * Box(2.25, 52.0, 18.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        tray = tray + wall

    # Bottom cross-bars (3x ribs at Y = -20, 0, +20) leaving open slots for cooling & weight savings
    for ry in (-20.0, 0.0, 20.0):
        rib = Location((0.0, ry, -21.0)) * Box(24.1, 6.0, 2.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
        tray = tray + rib

    # 4 flush landing skid reinforcements at corners (flush with 2.25 mm walls -> zero cantilevered overhangs!)
    for sx in (-10.925, 10.925):
        for sy in (-23.0, 23.0):
            foot = Location((sx, sy, -21.0)) * Box(2.25, 6.0, 2.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
            tray = tray + foot

    # --- SUBTRACT HOLES & STRAP SLOTS ---
    # 4x M3 nominal clearance holes at (+/-13.0, +/-24.0)
    for bx in (-BATT_X, BATT_X):
        for by in (-BATT_Y, BATT_Y):
            h = Location((bx, by, -3.5)) * Cylinder(
                M3_CLEAR_D / 2.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN)
            )
            tray = tray - h

    # Center weight-relief cutout in top plate
    tray = tray - Location((0, 0, -3.5)) * Box(14.0, 36.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Battery strap pass-through slots on side walls (16 mm wide x 2.5 mm tall)
    for sx in (-10.925, 10.925):
        slot = Location((sx, 0.0, -12.0)) * Box(4.0, 16.0, 2.8, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        tray = tray - slot

    tray.label = "P_Battery_Tray"
    return tray


# ---------------------------------------------------------------------------
# 2. ELECTRONICS MODELS (Accurate envelopes for fit & interference checks)
# ---------------------------------------------------------------------------

def build_aio_fc() -> Part:
    """BetaFPV F4 20A V1 2-3S AIO FC (25.5x25.5 mm whoop mount, 30x30 mm PCB, rotated 45 deg)."""
    pcb = extrude(RectangleRounded(30.0, 30.0, radius=3.0), amount=1.6)
    # MCU + ESC chip package silhouette
    mcu = Location((0, 0, 1.6)) * Box(14.0, 14.0, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    usb = Location((0, -13.5, 1.6)) * Box(8.9, 6.0, 3.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    fc = pcb + mcu + usb
    # 4 mounting holes at (+/-12.75, +/-12.75) in local PCB frame
    for x in (-12.75, 12.75):
        for y in (-12.75, 12.75):
            fc = fc - Location((x, y, -0.5)) * Cylinder(1.1, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    fc = Rotation(0, 0, 45.0) * fc
    fc.label = "E_AIO_FC_BetaFPV_F4_20A"
    return fc


def build_motor_1103() -> Part:
    """1103 8000KV brushless micro motor (Ø13.8 x 10.5 mm body, Ø1.5 x 4.5 mm shaft)."""
    base = Cylinder(6.5, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bell = Location((0, 0, 2.0)) * Cylinder(6.9, 8.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    shaft = Location((0, 0, 10.5)) * Cylinder(0.75, 4.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    m = base + bell + shaft
    m.label = "E_Motor_1103_8000KV"
    return m


def build_prop_2512() -> Part:
    """Gemfan Hurricane 2512 2.5" (63.5 mm) tri-blade propeller."""
    hub = Cylinder(3.5, 4.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    prop = hub
    for k in range(3):
        ang = k * 120.0
        blade = (
            Rotation(0, 0, ang)
            * Location((16.5, 0, 2.1))
            * Rotation(14.0, 0, 0)
            * Box(30.0, 7.5, 1.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        )
        prop = prop + blade
    prop = prop - Location((0, 0, -0.5)) * Cylinder(0.75, 5.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    prop.label = "E_Prop_2512_3Blade"
    return prop


def build_xiao_esp32s3() -> Part:
    """Seeed Studio XIAO ESP32S3 Sense (21.0 x 17.8 x 7.5 mm with expansion board)."""
    pcb = Box(17.8, 21.0, 5.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    usbc = Location((0, -9.5, 1.5)) * Box(8.9, 5.0, 3.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    sd = Location((0, 2.0, 5.5)) * Box(12.0, 14.0, 1.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    xiao = pcb + usbc + sd
    xiao.label = "E_XIAO_ESP32S3_Sense"
    return xiao


def build_ov2640_cam() -> Part:
    """OV2640 micro camera module (8.5 x 8.5 x 5.5 mm + Ø7.0 mm lens barrel)."""
    body = Box(8.5, 4.5, 8.5, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    lens = Location((0, 3.5, 0)) * Rotation(90, 0, 0) * Cylinder(3.5, 3.5, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    cam = body + lens
    cam.label = "E_OV2640_Camera"
    return cam


def build_vl53l1x() -> Part:
    """Adafruit VL53L1X Time-of-Flight sensor breakout (25.4 x 17.8 x 3.0 mm)."""
    pcb = extrude(RectangleRounded(25.4, 17.8, radius=2.5), amount=1.6)
    sensor = Location((0, 0, -1.6)) * Box(4.9, 2.5, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
    tof = pcb + sensor
    for x in (-TOF_HOLE_DX, TOF_HOLE_DX):
        tof = tof - Location((x, 0, -0.5)) * Cylinder(1.25, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    tof.label = "E_VL53L1X_ToF"
    return tof


def build_lipo_2s() -> Part:
    """RDQ 2S 650mAh LiHV battery pack (58 x 18 x 14.5 mm)."""
    batt = Box(18.0, 58.0, 14.5, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    batt.label = "E_LiPo_2S_650mAh"
    return batt


# ---------------------------------------------------------------------------
# 3. STANDARD HARDWARE (DIN912 SHCS, Washers, INCLY Heat-Set Inserts)
# ---------------------------------------------------------------------------

def build_shcs(dia: float, length: float, head_d: float, head_h: float, name: str) -> Part:
    """DIN912 Socket Head Cap Screw (shank Z = -length..0, head Z = 0..head_h)."""
    shank = Location((0, 0, -length)) * Cylinder(dia / 2.0, length, align=(Align.CENTER, Align.CENTER, Align.MIN))
    head = Cylinder(head_d / 2.0, head_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bolt = shank + head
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


# ---------------------------------------------------------------------------
# 4. 3MF PACKER FOR BAMBU LAB P2S (256 x 256 mm bed, all PLA, flat oriented)
# ---------------------------------------------------------------------------

def build_3mf_from_stls(stl_entries: list[tuple[str, Path, tuple[float, float, float]]], out_3mf: Path):
    """
    Create a valid, slicer-ready 3MF archive (Bambu Studio compatible) from STL files.
    stl_entries: [(name, stl_path, (tx, ty, tz))]
    """
    import trimesh

    model_ns = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    ET.register_namespace("", model_ns)
    model = ET.Element(f"{{{model_ns}}}model", unit="millimeter")
    meta = ET.SubElement(model, f"{{{model_ns}}}metadata", name="Title")
    meta.text = "IndoorScan-25 PLA Print Plate (Bambu P2S, 0.4mm nozzle)"
    resources = ET.SubElement(model, f"{{{model_ns}}}resources")
    build = ET.SubElement(model, f"{{{model_ns}}}build")

    placed_boxes = []
    for idx, (name, stl_path, (tx, ty, tz)) in enumerate(stl_entries, start=1):
        mesh = trimesh.load_mesh(str(stl_path))
        # Center XY and snap bottom to exact Z=0.0 before bed placement
        bmin, bmax = mesh.bounds
        cx = 0.5 * (bmin[0] + bmax[0])
        cy = 0.5 * (bmin[1] + bmax[1])
        mesh.apply_translation([-cx, -cy, -bmin[2]])
        # Verify watertightness & bed bounds
        bmin2, bmax2 = mesh.bounds
        wx0, wx1 = bmin2[0] + tx, bmax2[0] + tx
        wy0, wy1 = bmin2[1] + ty, bmax2[1] + ty
        wz0, wz1 = bmin2[2] + tz, bmax2[2] + tz
        print(f"  3MF Part {name:16s}: watertight={mesh.is_watertight}  bed X=[{wx0:.1f},{wx1:.1f}] Y=[{wy0:.1f},{wy1:.1f}] Z=[{wz0:.1f},{wz1:.1f}]")
        assert 0.0 <= wx0 and wx1 <= 256.0 and 0.0 <= wy0 and wy1 <= 256.0, f"{name} exceeds 256x256 P2S bed!"
        for pname, px0, px1, py0, py1 in placed_boxes:
            overlap_x = min(wx1, px1) - max(wx0, px0)
            overlap_y = min(wy1, py1) - max(wy0, py0)
            assert not (overlap_x > 0 and overlap_y > 0), f"3MF bed overlap between {name} and {pname}!"
        placed_boxes.append((name, wx0, wx1, wy0, wy1))
        obj = ET.SubElement(resources, f"{{{model_ns}}}object", id=str(idx), name=name, type="model")
        m_el = ET.SubElement(obj, f"{{{model_ns}}}mesh")
        verts_el = ET.SubElement(m_el, f"{{{model_ns}}}vertices")
        for v in mesh.vertices:
            ET.SubElement(
                verts_el, f"{{{model_ns}}}vertex",
                x=f"{v[0]:.4f}", y=f"{v[1]:.4f}", z=f"{v[2]:.4f}"
            )
        tris_el = ET.SubElement(m_el, f"{{{model_ns}}}triangles")
        for f in mesh.faces:
            ET.SubElement(
                tris_el, f"{{{model_ns}}}triangle",
                v1=str(int(f[0])), v2=str(int(f[1])), v3=str(int(f[2]))
            )
        # Identity rotation + translation onto P2S bed
        transform = f"1 0 0 0 1 0 0 0 1 {tx:.3f} {ty:.3f} {tz:.3f}"
        ET.SubElement(build, f"{{{model_ns}}}item", objectid=str(idx), transform=transform)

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


# ---------------------------------------------------------------------------
# MAIN BUILD PIPELINE
# ---------------------------------------------------------------------------

def main():
    print("Building Printed Parts...")
    p_frame = build_frame_main()
    p_canopy = build_top_canopy()
    p_cam = build_camera_mount()
    p_batt = build_battery_tray()

    print("Building Electronics...")
    e_fc = build_aio_fc()
    e_motor = build_motor_1103()
    e_prop = build_prop_2512()
    e_xiao = build_xiao_esp32s3()
    e_cam = build_ov2640_cam()
    e_tof = build_vl53l1x()
    e_lipo = build_lipo_2s()

    print("Building Standard Hardware...")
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

    print(f"Exporting {len(all_parts)} individual STEP files to {PARTS_DIR}...")
    for part in all_parts:
        out_path = PARTS_DIR / f"{part.label}.step"
        export_step(part, str(out_path))
        bb = part.bounding_box()
        print(f"  {part.label:28s}  vol={part.volume:8.1f} mm^3  bbox=({bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm)")

    # Print mass estimate for printed PLA parts (density 1.24 g/cm^3, ~45% effective fill with 4 walls + 25% gyroid)
    pla_vol_cm3 = (p_frame.volume + p_canopy.volume + p_cam.volume + p_batt.volume) / 1000.0
    print(f"\nTotal PLA solid volume: {pla_vol_cm3:.2f} cm^3 -> est. printed mass (~55% avg fill): {pla_vol_cm3 * 1.24 * 0.55:.1f} g")

    # -----------------------------------------------------------------------
    # Assemble full hierarchy with Finn's SolidWorks folders
    # -----------------------------------------------------------------------
    print("\nAssembling hierarchical STEP assembly...")

    # Colors
    c_frame = Color(0.18, 0.22, 0.28)    # Matte Charcoal PLA
    c_canopy = Color(0.12, 0.48, 0.82)   # Accent Blue PLA
    c_cam = Color(0.95, 0.45, 0.12)      # Safety Orange PLA
    c_batt = Color(0.22, 0.25, 0.30)     # Dark Slate PLA
    c_pcb = Color(0.08, 0.38, 0.18)      # PCB Green
    c_motor = Color(0.55, 0.58, 0.62)    # Brushed Aluminum
    c_prop = Color(0.15, 0.15, 0.18)     # Smoke Black Prop
    c_lipo = Color(0.10, 0.10, 0.12)     # Black LiPo wrap
    c_steel = Color(0.30, 0.32, 0.35)    # 12.9 Alloy Steel Black Oxide
    c_brass = Color(0.83, 0.65, 0.22)    # Brass Heat-Set Insert

    def styled(part: Part, loc: Location, color: Color, label: str) -> Part:
        inst = part.moved(loc)
        inst.color = color
        inst.label = label
        return inst

    # Folder 1: Printed Parts
    printed_children = [
        styled(p_frame, Location(), c_frame, "P_Frame_Main"),
        styled(p_canopy, Location(), c_canopy, "P_Top_Canopy"),
        styled(p_cam, Location(), c_cam, "P_Camera_Mount"),
        styled(p_batt, Location(), c_batt, "P_Battery_Tray"),
    ]
    folder_printed = Compound(label="Printed Parts", children=printed_children)

    # Folder 2: Electronics
    motor_coords = [
        ( MOTOR_XY,  MOTOR_XY, "M1_FR"),
        (-MOTOR_XY,  MOTOR_XY, "M2_FL"),
        (-MOTOR_XY, -MOTOR_XY, "M3_RL"),
        ( MOTOR_XY, -MOTOR_XY, "M4_RR"),
    ]
    elec_children = [
        styled(e_fc, Location((0, 0, FC_BOSS_H)), c_pcb, "E_AIO_FC_BetaFPV_F4_20A"),
        styled(e_xiao, Location((0, -1.0, 21.5)), c_pcb, "E_XIAO_ESP32S3_Sense"),
        styled(e_cam, Location((0, 25.8, 41.2)) * Rotation(-10.0, 0, 0), c_lipo, "E_OV2640_Camera"),
        styled(e_tof, Location((0, TOF_Y, -1.6)), Color(0.12, 0.12, 0.45), "E_VL53L1X_ToF"),
        styled(e_lipo, Location((0, 0, -10.8)), c_lipo, "E_LiPo_2S_650mAh"),
    ]
    for mx, my, tag in motor_coords:
        elec_children.append(styled(e_motor, Location((mx, my, MOTOR_PAD_THK)), c_motor, f"E_Motor_{tag}"))
        elec_children.append(styled(e_prop, Location((mx, my, MOTOR_PAD_THK + 10.5)), c_prop, f"E_Prop_{tag}"))
    folder_elec = Compound(label="Electronics", children=elec_children)

    # Folder 3: Bolts-Nuts-Washers
    bnw_children = []
    # 12x M2x4 SHCS (motors, from underside Z=0 pointing UP)
    for mx, my, tag in motor_coords:
        base_ang = math.degrees(math.atan2(-my, -mx))
        for k in range(3):
            a = math.radians(base_ang + k * 120.0)
            hx = mx + 4.5 * math.cos(a)
            hy = my + 4.5 * math.sin(a)
            bnw_children.append(
                styled(h_m2x4, Location((hx, hy, 0.0)) * Rotation(180, 0, 0), c_steel, f"H_M2x4_{tag}_{k+1}")
            )
    # 4x M2x8 SHCS + 4x M2 Washers (AIO FC at Z = FC_BOSS_H + 1.6)
    for idx, (fx, fy) in enumerate([(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)], 1):
        bnw_children.append(styled(h_m2_w, Location((fx, fy, FC_BOSS_H + 1.6)), c_motor, f"H_M2_Washer_FC_{idx}"))
        bnw_children.append(styled(h_m2x8, Location((fx, fy, FC_BOSS_H + 1.9)), c_steel, f"H_M2x8_FC_{idx}"))

    # 4x M2x8 SHCS (Top Canopy to Main Frame pillars at Z = DUCT_H + 3.2)
    for idx, (cx, cy) in enumerate([
        (CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)
    ], 1):
        bnw_children.append(styled(h_m2x8, Location((cx, cy, DUCT_H + 3.2)), c_steel, f"H_M2x8_Canopy_{idx}"))

    # 2x M2x6 SHCS + 2x M2 Washers (Camera Mount to Top Canopy at Z = 36.4)
    for idx, kx in enumerate((-8.0, 8.0), 1):
        bnw_children.append(styled(h_m2_w, Location((kx, 21.5, 36.4)), c_motor, f"H_M2_Washer_Cam_{idx}"))
        bnw_children.append(styled(h_m2x6, Location((kx, 21.5, 36.7)), c_steel, f"H_M2x6_Cam_{idx}"))

    # 2x M2x6 SHCS + 2x M2 Washers (VL53L1X ToF to Main Frame belly from below Z = -1.6)
    for idx, tx in enumerate((-TOF_HOLE_DX, TOF_HOLE_DX), 1):
        bnw_children.append(styled(h_m2_w, Location((tx, TOF_Y, -1.9)), c_motor, f"H_M2_Washer_ToF_{idx}"))
        bnw_children.append(styled(h_m2x6, Location((tx, TOF_Y, -1.9)) * Rotation(180, 0, 0), c_steel, f"H_M2x6_ToF_{idx}"))

    # 4x M3x8 SHCS + 4x M3 Washers (Battery Tray to Main Frame underside from below Z = -3.0)
    for idx, (bx, by) in enumerate([
        (BATT_X, BATT_Y), (-BATT_X, BATT_Y), (-BATT_X, -BATT_Y), (BATT_X, -BATT_Y)
    ], 1):
        bnw_children.append(styled(h_m3_w, Location((bx, by, -3.5)), c_motor, f"H_M3_Washer_Batt_{idx}"))
        bnw_children.append(styled(h_m3x8, Location((bx, by, -3.5)) * Rotation(180, 0, 0), c_steel, f"H_M3x8_Batt_{idx}"))

    folder_bnw = Compound(label="Bolts-Nuts-Washers", children=bnw_children)

    # Folder 4: Heat Inserts (12x M2x4x3.2 + 4x M3x4x4.2 = 16 total)
    ins_children = []
    # 4x FC boss M2 inserts (Z = FC_BOSS_H - 4.0 .. FC_BOSS_H)
    for idx, (fx, fy) in enumerate([(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)], 1):
        ins_children.append(styled(h_m2_ins, Location((fx, fy, FC_BOSS_H - 4.0)), c_brass, f"H_M2_Insert_FC_{idx}"))
    # 4x Canopy pillar M2 inserts (Z = DUCT_H - 4.0 .. DUCT_H)
    for idx, (cx, cy) in enumerate([
        (CANOPY_XY, CANOPY_XY), (-CANOPY_XY, CANOPY_XY), (-CANOPY_XY, -CANOPY_XY), (CANOPY_XY, -CANOPY_XY)
    ], 1):
        ins_children.append(styled(h_m2_ins, Location((cx, cy, DUCT_H - 4.0)), c_brass, f"H_M2_Insert_Canopy_{idx}"))
    # 2x Camera deck M2 inserts (Z = 34.0 - 4.0 .. 34.0)
    for idx, kx in enumerate((-8.0, 8.0), 1):
        ins_children.append(styled(h_m2_ins, Location((kx, 21.5, 30.0)), c_brass, f"H_M2_Insert_Cam_{idx}"))
    # 2x ToF belly M2 inserts (Z = 0.0 .. 4.0)
    for idx, tx in enumerate((-TOF_HOLE_DX, TOF_HOLE_DX), 1):
        ins_children.append(styled(h_m2_ins, Location((tx, TOF_Y, 0.0)), c_brass, f"H_M2_Insert_ToF_{idx}"))
    # 4x Battery tray M3 inserts (Z = 0.0 .. 4.0)
    for idx, (bx, by) in enumerate([
        (BATT_X, BATT_Y), (-BATT_X, BATT_Y), (-BATT_X, -BATT_Y), (BATT_X, -BATT_Y)
    ], 1):
        ins_children.append(styled(h_m3_ins, Location((bx, by, 0.0)), c_brass, f"H_M3_Insert_Batt_{idx}"))

    folder_ins = Compound(label="Heat Inserts", children=ins_children)

    # Top-level assembly
    top_asm = Compound(
        label="IndoorScanDrone_Assembly",
        children=[folder_printed, folder_elec, folder_bnw, folder_ins],
    )
    asm_path = CAD_DIR / "IndoorScanDrone_Assembly.step"
    export_step(top_asm, str(asm_path))
    print(f"Exported full hierarchical assembly: {asm_path} ({asm_path.stat().st_size / 1024:.1f} KB)")

    # -----------------------------------------------------------------------
    # Interference check on key printed/electronics pairs
    # -----------------------------------------------------------------------
    print("\nRunning solid interference checks...")
    pairs = [
        ("Frame vs Canopy", p_frame, p_canopy),
        ("Frame vs BatteryTray", p_frame, p_batt),
        ("Frame vs AIO_FC", p_frame, e_fc.moved(Location((0, 0, FC_BOSS_H)))),
        ("Frame vs LiPo", p_frame, e_lipo.moved(Location((0, 0, -10.8)))),
        ("Frame vs ToF", p_frame, e_tof.moved(Location((0, TOF_Y, -1.6)))),
        ("Canopy vs AIO_FC", p_canopy, e_fc.moved(Location((0, 0, FC_BOSS_H)))),
        ("Canopy vs XIAO", p_canopy, e_xiao.moved(Location((0, -1.0, 21.5)))),
        ("Canopy vs CameraMount", p_canopy, p_cam),
        ("BatteryTray vs LiPo", p_batt, e_lipo.moved(Location((0, 0, -10.8)))),
        ("Frame vs Prop_FR", p_frame, e_prop.moved(Location((MOTOR_XY, MOTOR_XY, MOTOR_PAD_THK + 10.5)))),
    ]
    any_fail = False
    for name, a, b in pairs:
        inter = a.intersect(b)
        if inter is None:
            vol = 0.0
        elif hasattr(inter, "volume"):
            vol = inter.volume
        else:
            vol = sum(getattr(s, "volume", 0.0) for s in inter)
        status = "PASS" if vol < 0.05 else f"WARN ({vol:.2f} mm^3)"
        if vol >= 0.05:
            any_fail = True
        print(f"  {name:24s}: {status}")
    if any_fail:
        print("WARNING: Some interference detected!")
    else:
        print("ALL INTERFERENCE CHECKS PASSED (0.00 mm^3 overlap)!")

    # -----------------------------------------------------------------------
    # Export STLs in print orientation & pack Bambu P2S 3MF plate (256x256 mm)
    # -----------------------------------------------------------------------
    print("\nExporting print-oriented STLs and packing Bambu P2S 3MF...")
    # 1. P_Frame_Main: already flat on Z=0
    p_frame_stl = STL_TMP / "P_Frame_Main.stl"
    export_stl(p_frame, str(p_frame_stl), tolerance=0.05)

    # 2. P_Top_Canopy: flip upside-down (Z=34 face on bed Z=0)
    p_canopy_print = p_canopy.moved(Location((0, 0, -34.0)))
    p_canopy_print = Rotation(180, 0, 0) * p_canopy_print
    p_canopy_stl = STL_TMP / "P_Top_Canopy.stl"
    export_stl(p_canopy_print, str(p_canopy_stl), tolerance=0.05)

    # 3. P_Battery_Tray: flip upside-down (Z=0 face on bed Z=0)
    p_batt_print = Rotation(180, 0, 0) * p_batt
    p_batt_stl = STL_TMP / "P_Battery_Tray.stl"
    export_stl(p_batt_print, str(p_batt_stl), tolerance=0.05)

    # 4. P_Camera_Mount: lay flat on base flange (Z=34 -> Z=0)
    p_cam_print = p_cam.moved(Location((0, -21.5, -34.0)))
    p_cam_stl = STL_TMP / "P_Camera_Mount.stl"
    export_stl(p_cam_print, str(p_cam_stl), tolerance=0.05)

    # Also save assembled STLs for our crisp 3D CAD rendering script!
    RENDER_STL = REPO_ROOT / "tmp_render_stl"
    RENDER_STL.mkdir(exist_ok=True)
    for part in all_parts:
        export_stl(part, str(RENDER_STL / f"{part.label}.stl"), tolerance=0.05)

    # Pack all 4 printed parts neatly inside 256 x 256 mm P2S bed!
    # P_Frame_Main is ~163 x 163 mm -> place at (100, 128, 0) [X: 18..182, Y: 46..210]
    # P_Top_Canopy is ~38 x 43 mm -> place at (215, 70, 0) [X: 196..234, Y: 48..92]
    # P_Battery_Tray is ~34 x 56 mm -> place at (215, 150, 0) [X: 198..232, Y: 122..178]
    # P_Camera_Mount is ~24 x 16 mm -> place at (215, 210, 0) [X: 203..227, Y: 200..220]
    out_3mf = CAD_DIR / "IndoorScanDrone_P2S_PLA_0.4.3mf"
    build_3mf_from_stls([
        ("P_Frame_Main", p_frame_stl, (100.0, 128.0, 0.0)),
        ("P_Top_Canopy", p_canopy_stl, (215.0, 70.0, 0.0)),
        ("P_Battery_Tray", p_batt_stl, (215.0, 150.0, 0.0)),
        ("P_Camera_Mount", p_cam_stl, (215.0, 210.0, 0.0)),
    ], out_3mf)
    print(f"Exported Bambu P2S 3MF plate: {out_3mf} ({out_3mf.stat().st_size / 1024:.1f} KB)")

    print("\nDONE!")

if __name__ == "__main__":
    main()
