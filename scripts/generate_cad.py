#!/usr/bin/env python3
"""
Parametric Metric (MMGS) Generative CAD Generator — IndoorScan-25 Rev 5
=======================================================================
2.5" Ducted Hover-Assisted Indoor 3D-Scanning Quadcopter
- SIMP Topology-Optimized Bionic Airframe (derived from scripts/run_topopt.py)
- Sleek Organic Aerodynamic Curves (Avata/Cinebot-inspired ducts, swept teardrop canopy,
  contoured curved landing skids, blended bionic arches & lightening pockets)
- Snap-Fit Toolless Architecture: Cuts hardware from 34 bolts / 18 inserts / 14 washers
  down to JUST 20 bolts / 4 inserts / 4 washers!
  * Bolted (safety/vibration critical): 16x M2x4 (motors) + 4x M2x8 + 4x M2 washers + 4x M2 inserts (FC)
  * Toolless Snap-Fit (0.30 mm clearance, 45° lead-ins): Canopy (4 latches), Battery Tray (4 latches + strap),
    MicoAir MTF-01 nadir cradle (2 compliant clips + locating pins), OV2640 Camera Clip, EP2 ELRS slot
- Hard Zero-Support FDM Constraint: Every printed part sits flat on Z=0, overhangs <= 45°,
  packs cleanly onto ONE single 256 x 256 mm Bambu P2S PLA build plate (.3mf)
"""

import json
import math
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from build123d import (
    Align,
    Axis,
    Box,
    BuildLine,
    BuildPart,
    BuildSketch,
    Color,
    Compound,
    Cylinder,
    Location,
    Part,
    Plane,
    Polyline,
    RectangleRounded,
    Rotation,
    extrude,
    loft,
    make_face,
    revolve,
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

for old_name in [
    "H_M3x8_SHCS.step",
    "H_M3_Washer.step",
    "H_M3x4x4.2_HeatInsert.step",
    "H_M2x6_SHCS.step",
    "P_Camera_Mount.step",
]:
    p = PARTS_DIR / old_name
    if p.exists():
        p.unlink()

# ---------------------------------------------------------------------------
# Master Parametric Dimensions (mm) — Rev 5 Verified Specs
# ---------------------------------------------------------------------------
MOTOR_XY = 45.25           # Diagonal wheelbase = 127.99 mm (~128 mm)
PROP_DIA = 63.50           # 2.5" Gemfan 2512
TIP_CLEARANCE = 2.00       # Radial prop-tip clearance
DUCT_ID = PROP_DIA + 2.0 * TIP_CLEARANCE  # 67.50 mm (R_in = 33.75 mm)
DUCT_R_IN = DUCT_ID / 2.0  # 33.75 mm
DUCT_WALL = 1.35           # Rev 5: 3 x 0.45 mm perimeters, prints solid (was 2.50-3.60 mm = 57% of the frame mass)
DUCT_R_OUT = DUCT_R_IN + DUCT_WALL        # 35.10 mm
DUCT_FLANGE_W, DUCT_FLANGE_H = 5.00, 2.40 # base flange: carries wall bumps in ring bending
DUCT_BEAD_W, DUCT_BEAD_H = 3.15, 2.40     # lip bead, 45 deg underside
DUCT_H = 18.50             # Sleek shroud height

DECK_THK = 3.60            # Central core thickness
ARM_THK = 5.40             # Bionic X-truss & perimeter arches height
ARM_TIP_H = 7.40           # Rev 5: arms step up outside the FC heatsink (0.60 mm under the FC board corner)
MOTOR_PAD_THK = 2.20
SPOKE_W = 2.70             # Rev 5: 6 x 0.45 mm lines
SPOKE_H = 5.40             # Rev 5: tall spokes (was 3.4 x 2.2 mm flat bars; motor bounce mode sat on the hover 1/rev)
SPOKE_ROOT_W = 7.00         # flared root, removes the re-entrant corner that peaked in the wall-bump case
SPOKE_FLARE_R = 17.0
SPOKE_RAMP_R = 9.40        # 45 deg ramp starts here, so the motor leads can leave between bell and spoke

# Verified mounting coordinates
FC_MOUNT_R = 25.5 / math.sqrt(2.0)  # 18.031 mm (exact 25.5x25.5 mm SpeedyBee F405 AIO)
FC_BOSS_H = 8.00

SNAP_CLEAR = 0.30          # FDM moving/snap clearance (per FDM design skill T16)

# Canopy snap-latch coordinates (4x upward latches on frame -> catch windows on canopy skirt)
CANOPY_LATCH_X = 17.40     # Latch arm outer face at +/-18.25 -> clears canopy inner wall +/-19.00 by 0.75 mm!
CANOPY_LATCH_Y = 12.50
CANOPY_BASE_Z = 18.60      # Canopy skirt sits cleanly 0.10 mm above 18.50 mm duct rims!
CANOPY_TOP_Z = 39.00       # Sleek teardrop crown height

# Battery tray (snap-fit + 15 mm Velcro strap backup, offset -7.0 mm Y for CG=(0,0))
BATT_CENTER_Y = -7.00
BATT_SNAP_X = 12.60
BATT_SNAP_Y_FWD = BATT_CENTER_Y + 21.00  # +14.00 mm
BATT_SNAP_Y_AFT = BATT_CENTER_Y - 21.00  # -28.00 mm
BATT_TRAY_ZMIN = -28.40    # Flat belly skid at Z=-28.40; inner floor Z=-26.0; clears 21.3 mm 3S pack + strap

# MicoAir MTF-01 Optical Flow + 8m LiDAR (29.3 Y x 17.0 X x 14.5 Z, connector +Y forward)
MTF_Y = 44.00
MTF_FLOOR_Z = 1.80
MTF_W = 17.00
MTF_L = 29.30
MTF_H = 14.50
MTF_DX = 6.00              # 12.0 mm width hole spacing
MTF_DY = 12.15             # 24.3 mm length hole spacing

# Nominal hardware diameters (NO FDM shrinkage baked in)
M2_CLEAR_D = 2.00
M2_INSERT_D = 3.20
M2_INSERT_DEPTH = 6.00     # Rev 5: M2x8 + washer + 2.0 mm PCB reaches 5.70 mm deep; 5.00 mm bottomed the screw 0.70 mm early

MOTOR_COORDS = [
    ( MOTOR_XY,  MOTOR_XY),
    (-MOTOR_XY,  MOTOR_XY),
    (-MOTOR_XY, -MOTOR_XY),
    ( MOTOR_XY, -MOTOR_XY),
]


def make_aero_duct() -> Part:
    """Prop guard ring (flat Z=0): 1.35 mm wall with a base flange and a lip bead, so it bends like an I-beam (Rev 5)."""
    pts = [
        (DUCT_R_IN,        0.0),
        (DUCT_R_IN + DUCT_FLANGE_W, 0.0),
        (DUCT_R_IN + DUCT_FLANGE_W, DUCT_FLANGE_H - 0.8),
        (DUCT_R_IN + DUCT_FLANGE_W - 0.8, DUCT_FLANGE_H),
        (DUCT_R_OUT,      DUCT_FLANGE_H),
        (DUCT_R_OUT,      DUCT_H - DUCT_BEAD_H - (DUCT_BEAD_W - DUCT_WALL)),
        (DUCT_R_IN + DUCT_BEAD_W, DUCT_H - DUCT_BEAD_H),
        (DUCT_R_IN + DUCT_BEAD_W, DUCT_H - 0.6),
        (DUCT_R_IN + DUCT_BEAD_W - 0.6, DUCT_H),
        (34.70,           DUCT_H),
        (DUCT_R_IN,       DUCT_H - 1.0),
        (DUCT_R_IN,        0.0),
    ]
    with BuildPart() as bp:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
        revolve(axis=Axis.Z, revolution_arc=360.0)
    return bp.part


def build_frame_main() -> Part:
    """SIMP Topology-Optimized Generative Organic Main Airframe (PLA, flat Z=0, 0 supports)."""
    aero_duct = make_aero_duct()

    # 1. Central bionic waisted deck (Z = 0..DECK_THK)
    frame = extrude(RectangleRounded(48.0, 50.0, radius=11.0), amount=DECK_THK)

    # 2. 4x SIMP-derived organic diagonal X-truss arms (Z = 0..ARM_THK)
    for mx, my in MOTOR_COORDS:
        ang = math.degrees(math.atan2(my, mx))
        arm_pts = [
            (13.0, -7.2), (21.0, -5.0), (28.5, -5.2), (35.5, -7.8),
            (35.5,  7.8), (28.5,  5.2), (21.0,  5.0), (13.0,  7.2),
        ]
        with BuildPart() as bp_arm:
            with BuildSketch(Plane.XY):
                with BuildLine():
                    Polyline(*arm_pts, close=True)
                make_face()
            extrude(amount=ARM_THK)
        frame = frame + (Rotation(0, 0, ang) * bp_arm.part)
        # Rev 5: taller outer arm, 45 deg ramp, where a corner drop bends the arm hardest
        tip_pts = [(19.0, -4.6), (24.0, -4.6), (28.3, -8.0), (32.5, -14.0), (35.5, -14.0),
                   (35.5, 14.0), (32.5, 14.0), (28.3, 8.0), (24.0, 4.6), (19.0, 4.6)]    # flared into the duct wall: no re-entrant corner
        with BuildPart() as bp_tip:
            with BuildSketch(Plane.XY):
                with BuildLine():
                    Polyline(*tip_pts, close=True)
                make_face()
            extrude(amount=ARM_TIP_H)
        with BuildPart() as bp_env:
            with BuildSketch(Plane.XZ):
                with BuildLine():
                    Polyline((19.0, 0.0), (19.0, ARM_THK), (19.0 + ARM_TIP_H - ARM_THK, ARM_TIP_H), (35.5, ARM_TIP_H), (35.5, 0.0), close=True)
                make_face()
            extrude(amount=15.0, both=True)
        frame = frame + (Rotation(0, 0, ang) * (bp_tip.part & bp_env.part))

    # 3. SIMP-derived inward-curving bionic side arches (Left & Right)
    for sx in (-1.0, 1.0):
        arch_outer = [
            (sx * 69.5, -19.5), (sx * 63.0, -8.0), (sx * 61.5, 0.0), (sx * 63.0, 8.0), (sx * 69.5, 19.5),
            (sx * 60.0,  19.0), (sx * 55.8,  8.0), (sx * 54.5, 0.0), (sx * 55.8, -8.0), (sx * 60.0, -19.0),
        ]
        with BuildPart() as bp_side:
            with BuildSketch(Plane.XY):
                with BuildLine():
                    Polyline(*arch_outer, close=True)
                make_face()
            extrude(amount=ARM_THK)
        frame = frame + bp_side.part

    # 4. SIMP-derived swept rear parabolic arch bridge
    rear_arch_pts = [
        (-18.0, -58.0), (-8.0, -52.5), (0.0, -51.0), (8.0, -52.5), (18.0, -58.0),
        ( 16.0, -48.0), ( 7.0, -45.5), (0.0, -44.8), (-7.0, -45.5), (-16.0, -48.0),
    ]
    with BuildPart() as bp_rear:
        with BuildSketch(Plane.XY):
            with BuildLine():
                Polyline(*rear_arch_pts, close=True)
            make_face()
        extrude(amount=ARM_THK)
    frame = frame + bp_rear.part

    # 5. Swept front nose fairing & armored MicoAir MTF-01 toolless snap-in cradle
    nose_body = Location((0.0, 44.2, 0.0)) * extrude(RectangleRounded(22.8, 36.0, radius=4.5), amount=6.2)
    frame = frame + nose_body
    # Rev 5: front tie arch, closes the ring between the front ducts (corner drop peaked at the nose / duct corner)
    with BuildPart() as bp_front:
        with BuildSketch(Plane.XY):
            with BuildLine():
                Polyline((-20.0, 58.0), (-14.5, 61.5), (-10.0, 64.0), (10.0, 64.0), (14.5, 61.5), (20.0, 58.0), (17.0, 48.0), (-17.0, 48.0), close=True)
            make_face()
        extrude(amount=ARM_THK)
    frame = frame + bp_front.part
    for sx in (-1.0, 1.0):
        gusset = Location((sx * 10.5, 25.0, 0.0)) * Rotation(0, 0, sx * -14.0) * Box(5.0, 14.0, ARM_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
        frame = frame + gusset

    # 6. 4x Aerodynamic Ducts + Motor Hubs + Tapered Aero Spokes
    for mx, my in MOTOR_COORDS:
        frame = frame + Location((mx, my, 0.0)) * aero_duct
        frame = frame + Location((mx, my, 0.0)) * Cylinder(9.2, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
        for k in range(4):
            ang = 45.0 + k * 90.0
            spoke = (
                Location((mx, my, 0.0))
                * Rotation(0, 0, ang)
                * Location((DUCT_R_IN / 2.0, 0.0, 0.0))
                * Box(DUCT_R_IN + 1.0, SPOKE_W, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
            )
            frame = frame + spoke

    # 7. SpeedyBee F405 AIO 4x Diamond Mounting Bosses (ONLY 4 heat-set inserts on entire drone!)
    fc_pts = [(FC_MOUNT_R, 0.0), (-FC_MOUNT_R, 0.0), (0.0, FC_MOUNT_R), (0.0, -FC_MOUNT_R)]
    for fx, fy in fc_pts:
        frame = frame + Location((fx, fy, 0.0)) * Cylinder(3.8, FC_BOSS_H, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 8. 4x Canopy Support Ledges & Upward Toolless Snap-Fit Latches (0 supports, 0.30 mm clearance!)
    # Canopy inner cavity X = +/-19.00, outer skirt X = +/-21.20, skirt bottom Z = 16.80, window Z = 19.0..22.8
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            lx = sx * CANOPY_LATCH_X
            ly = sy * CANOPY_LATCH_Y
            # Base support pillar up to Z = CANOPY_BASE_Z - 0.15 (canopy skirt rests on top ledge!)
            pillar = Location((lx + sx * 1.4, ly, 0.0)) * Box(4.0, 5.2, CANOPY_BASE_Z - 0.05, align=(Align.CENTER, Align.CENTER, Align.MIN))
            frame = frame + pillar
            # Compliant snap cantilever inside canopy cavity (X = +/-16.90 .. +/-18.65 -> clears +/-19.00 by 0.35 mm!)
            snap_arm = Location((lx, ly, 0.0)) * Box(1.70, 3.8, CANOPY_BASE_Z + 4.9, align=(Align.CENTER, Align.CENTER, Align.MIN))
            frame = frame + snap_arm
            # 45° outward barb engaging strictly inside canopy catch window (Z = 19.3..21.8, X out to +/-19.55!)
            barb_pts = [
                (0.0, 0.0),
                (sx * 0.90, 0.90),
                (sx * 0.90, 1.50),
                (0.0, 2.40),
            ]
            with BuildPart() as bp_barb:
                with BuildSketch(Plane.XZ):
                    with BuildLine():
                        Polyline(*barb_pts, close=True)
                    make_face()
                extrude(amount=1.8, both=True)  # 3.6 mm Y width inside 5.2 mm Y window
            barb = Location((lx + sx * 0.85, ly, CANOPY_BASE_Z + 2.6)) * bp_barb.part
            frame = frame + barb

    # 9. MicoAir MTF-01 Toolless Snap-In Retention Clips (Front Y=+59.95 & Rear Y=+28.05, 0 supports!)
    for sy_clip, y_pos in [(-1.0, MTF_Y - MTF_L / 2.0 - 1.30), (1.0, MTF_Y + MTF_L / 2.0 + 1.30)]:
        clip_post = Location((0.0, y_pos, 0.0)) * Box(7.6, 1.8, MTF_FLOOR_Z + MTF_H + 2.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
        frame = frame + clip_post
        # 45° inward retention lip starting 0.25 mm ABOVE MTF-01 top (Z = 16.55..18.55 -> 0.000 mm^3 overlap!)
        lip_pts = [
            (0.0, 0.0),
            (-sy_clip * 0.85, 0.85),
            (-sy_clip * 0.85, 1.35),
            (0.0, 2.20),
        ]
        with BuildPart() as bp_lip:
            with BuildSketch(Plane.YZ):
                with BuildLine():
                    Polyline(*lip_pts, close=True)
                make_face()
            extrude(amount=3.6, both=True)
        lip = Location((0.0, y_pos - sy_clip * 0.85, MTF_FLOOR_Z + MTF_H + 0.25)) * bp_lip.part
        frame = frame + lip

    # 10. Built-in HappyModel EP2 ELRS RX Slide-In Retention Cradle (rear deck Y=-25.5, Z=3.6..9.4)
    ep2_outer = Location((0.0, -25.5, DECK_THK)) * Box(13.6, 13.6, 5.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    frame = frame + ep2_outer

    # -----------------------------------------------------------------------
    # SUBTRACTIVE CUTS (Exact clearances, bionic pockets, nominal holes)
    # -----------------------------------------------------------------------
    # Re-clear exact propeller bores
    for mx, my in MOTOR_COORDS:
        frame = frame - Location((mx, my, MOTOR_PAD_THK + 0.01)) * Cylinder(DUCT_R_IN, DUCT_H + 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        frame = frame - Location((mx, my, -0.5)) * Cylinder(2.40, MOTOR_PAD_THK + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        for k in range(4):
            a = math.radians(k * 90.0)
            hx = mx + 4.50 * math.cos(a)
            hy = my + 4.50 * math.sin(a)
            frame = frame - Location((hx, hy, -0.5)) * Cylinder(M2_CLEAR_D / 2.0, MOTOR_PAD_THK + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Rev 5: raise the 16 spokes to SPOKE_H outside the motor bell (added after the bore re-cut)
    rise = SPOKE_H - MOTOR_PAD_THK + 0.2
    for mx, my in MOTOR_COORDS:
        for k in range(4):
            with BuildPart() as bp_sp:
                with BuildSketch(Plane.XZ):
                    with BuildLine():
                        Polyline((SPOKE_RAMP_R, SPOKE_H - rise), (DUCT_R_IN + 0.6, SPOKE_H - rise), (DUCT_R_IN + 0.6, SPOKE_H),
                                 (SPOKE_RAMP_R + rise, SPOKE_H), close=True)
                    make_face()
                extrude(amount=SPOKE_ROOT_W, both=True)
            with BuildPart() as bp_fl:
                with BuildSketch(Plane.XY):
                    with BuildLine():
                        h0, h1 = SPOKE_ROOT_W / 2.0, SPOKE_W / 2.0
                        Polyline((7.6, -h0), (SPOKE_FLARE_R, -h1), (DUCT_R_IN + 0.6, -h1), (DUCT_R_IN + 0.6, h1), (SPOKE_FLARE_R, h1), (7.6, h0), close=True)
                    make_face()
                extrude(amount=SPOKE_H)
            foot = bp_fl.part & Location((0.0, 0.0, 0.0)) * Box(80.0, 20.0, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
            spoke = foot + (bp_fl.part & bp_sp.part)
            frame = frame + Location((mx, my, 0.0)) * Rotation(0, 0, 45.0 + k * 90.0) * spoke

    # Clear EP2 RX slide-in cavity cleanly through any deck/arm overlap (Z=3.6..10.5)
    frame = frame - Location((0.0, -25.5, DECK_THK)) * Box(10.6, 10.6, 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    frame = frame - Location((0.0, -19.5, DECK_THK + 0.8)) * Box(6.4, 4.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # MicoAir MTF-01 recessed snap-in pocket (Z = MTF_FLOOR_Z .. 16.50, 0.30 mm clearance each side!)
    frame = frame - Location((0.0, MTF_Y, MTF_FLOOR_Z)) * Box(MTF_W + 2 * SNAP_CLEAR, MTF_L + 2 * SNAP_CLEAR, 14.70, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # Unobstructed nadir optical-flow + LiDAR window (13.0 x 11.0 mm -> >60 deg clear cone!)
    frame = frame - Location((0.0, MTF_Y, -0.5)) * extrude(RectangleRounded(13.0, 11.0, radius=2.5), amount=MTF_FLOOR_Z + 1.5)
    # 2x diagonal locating pins (Ø2.2 mm x 1.5 mm tall) matching MTF-01's Ø2.5 mm mounting holes
    for px, py in [(MTF_DX, MTF_Y + MTF_DY), (-MTF_DX, MTF_Y - MTF_DY)]:
        frame = frame + Location((px, py, MTF_FLOOR_Z - 0.1)) * Cylinder(1.10, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 4x Nominal M2x4x3.2 Heat-Set Insert blind holes on FC bosses (Ø3.20 x 5.0 mm from top Z=8.0)
    for fx, fy in fc_pts:
        frame = frame - Location((fx, fy, FC_BOSS_H - M2_INSERT_DEPTH)) * Cylinder(M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 4x Battery-Tray Belly Snap-Catch Slots + local Z=3.60 flat catch ledge (0.000 mm^3 overlap!)
    for sx in (-1.0, 1.0):
        for by in (BATT_SNAP_Y_FWD, BATT_SNAP_Y_AFT):
            # Through-slot (2.4 x 6.0 mm) for 1.8 x 5.4 mm tongue (0.30 mm clearance all around!)
            frame = frame - Location((sx * (BATT_SNAP_X - 0.15), by, -0.5)) * Box(2.4, 6.0, ARM_THK + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            # Local flat catch-ledge pocket above Z=DECK_THK (clears outward barb above Z=3.85!)
            frame = frame - Location((sx * (BATT_SNAP_X + 0.8), by, DECK_THK)) * Box(3.5, 6.8, ARM_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 2x 15 mm Velcro battery strap slots
    for sx in (-1.0, 1.0):
        frame = frame - Location((sx * 10.8, BATT_CENTER_Y, -0.5)) * Box(2.8, 16.8, ARM_THK + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # SIMP-Derived Organic Lightening Pockets
    frame = frame - Location((0.0, 0.0, -0.5)) * extrude(RectangleRounded(12.0, 12.0, radius=5.5), amount=DECK_THK + 1.5)
    for sx in (-1.0, 1.0):
        frame = frame - Location((sx * 24.5, 0.0, -0.5)) * extrude(RectangleRounded(6.0, 14.0, radius=2.8), amount=ARM_THK + 1.5)

    frame.label = "P_Frame_Main"
    return frame


def build_top_canopy() -> Part:
    """
    Sleek Aerodynamic Teardrop Canopy with Integrated 10° Camera Nose Hood (PLA, 0 supports!).
    - Prints upright flat on Z=0 (assembled at Z=CANOPY_BASE_Z=16.80 mm)
    - Smooth lofted 45°-compliant aerodynamic crown (short 18 mm flat interior bridge -> 0 supports!)
    - 4x recessed catch windows (45° peaked top -> 0 supports!) mate with P_Frame_Main's 4 snap latches
    - Integrated 10°-downward OV2640 camera nose hood (retains camera via toolless P_Camera_Clip)
    """
    H = CANOPY_TOP_Z - CANOPY_BASE_Z  # 20.70 mm

    with BuildPart() as bp_outer:
        with BuildSketch(Plane.XY):
            RectangleRounded(42.4, 52.0, radius=9.5)
        with BuildSketch(Plane.XY.offset(10.5)):
            RectangleRounded(39.0, 48.0, radius=9.5)
        with BuildSketch(Plane.XY.offset(H)):
            RectangleRounded(26.0, 34.0, radius=7.5)
        loft()

    # Sleek sculpted forward camera nose fairing (starts cleanly behind MTF-01 rear clip Y=26.5 -> 0 overlap!)
    with BuildPart() as bp_nose:
        with BuildSketch(Plane.XY):
            Location((0.0, 23.0)) * RectangleRounded(15.6, 11.0, radius=4.0)
        with BuildSketch(Plane.XY.offset(15.0)):
            Location((0.0, 20.0)) * RectangleRounded(12.6, 9.0, radius=3.5)
        loft()

    outer = bp_outer.part + bp_nose.part

    # Hollow interior cavity (2.2 mm wall, 45° sloped inner dome -> short 16 mm top bridge, 0 supports!)
    with BuildPart() as bp_inner:
        with BuildSketch(Plane.XY.offset(-0.5)):
            RectangleRounded(38.0, 47.6, radius=7.5)
        with BuildSketch(Plane.XY.offset(10.0)):
            RectangleRounded(34.6, 43.6, radius=7.5)
        with BuildSketch(Plane.XY.offset(H - 2.2)):
            RectangleRounded(21.6, 29.6, radius=6.0)
        loft()

    canopy = outer - bp_inner.part

    # Built-in XIAO ESP32S3 Sense internal support rails (45° sloped underside -> ZERO supports!)
    for sx in (-1.0, 1.0):
        rail_pts = [
            (sx * 18.9, 0.0),
            (sx * 18.9, 4.8),
            (sx *  9.0, 4.8),
            (sx * 14.0, 0.0),
        ]
        with BuildPart() as bp_rail:
            with BuildSketch(Plane.XZ):
                with BuildLine():
                    Polyline(*rail_pts, close=True)
                make_face()
            extrude(amount=8.0, both=True)
        canopy = canopy + Location((0.0, -2.0, 0.0)) * bp_rail.part

    # 4x recessed snap-catch windows on lower skirt (45° peaked top -> 0 supports!)
    # Matches frame barbs at local Z = 2.6..5.0, Y = +/-16.50
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            wx = sx * 20.0
            wy = sy * CANOPY_LATCH_Y
            win_pts = [(-2.6, 2.3), (2.6, 2.3), (2.6, 4.8), (0.0, 6.4), (-2.6, 4.8)]
            with BuildPart() as bp_win:
                with BuildSketch(Plane.YZ):
                    with BuildLine():
                        Polyline(*win_pts, close=True)
                    make_face()
                extrude(amount=4.5, both=True)
            canopy = canopy - Location((wx, wy, 0.0)) * bp_win.part

    # Rear 45° peaked service arch (XIAO USB-C, microSD, U.FL & SpeedyBee USB-C access -> 0 supports!)
    rear_arch = [(-9.5, -0.5), (9.5, -0.5), (9.5, 9.0), (0.0, 16.5), (-9.5, 9.0)]
    with BuildPart() as bp_rarch:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(*rear_arch, close=True)
            make_face()
        extrude(amount=14.0, both=True)
    canopy = canopy - Location((0.0, -24.0, 0.0)) * bp_rarch.part

    # Side 45° aerodynamic cooling chevron louvers (0 supports!)
    for sx in (-1.0, 1.0):
        for cy in (-6.0, 0.0, 6.0):
            louver = [(-1.3, 4.5), (1.3, 4.5), (1.3, 9.5), (0.0, 10.8), (-1.3, 9.5)]
            with BuildPart() as bp_lv:
                with BuildSketch(Plane.YZ):
                    with BuildLine():
                        Polyline(*louver, close=True)
                    make_face()
                extrude(amount=6.0, both=True)
            canopy = canopy - Location((sx * 19.8, cy, 0.0)) * bp_lv.part

    # Front nose OV2640 10°-downward camera bay & peaked teardrop aperture (0 supports!)
    cam_bay = (
        Location((0.0, 22.8, 7.6))
        * Rotation(-10.0, 0.0, 0.0)
        * Box(9.4, 14.0, 9.4, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    canopy = canopy - cam_bay
    lens_port = (
        Location((0.0, 28.5, 6.6))
        * Rotation(-10.0, 0.0, 0.0)
        * Rotation(90.0, 0.0, 0.0)
        * Cylinder(4.2, 8.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    )
    canopy = canopy - lens_port

    canopy = Location((0.0, 0.0, CANOPY_BASE_Z)) * canopy
    canopy.label = "P_Top_Canopy"
    return canopy


def build_camera_clip() -> Part:
    """Toolless PLA Snap-In Camera Retainer Clip (XY-plane flexible U-arms, 0 bolts, 0 supports)."""
    outer = extrude(RectangleRounded(12.6, 8.8, radius=2.0), amount=3.2)
    inner = Location((0.0, 1.5, -0.5)) * Box(8.6, 6.8, 4.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    clip = outer - inner
    for sx in (-1.0, 1.0):
        clip = clip + Location((sx * 6.3, 2.5, 0.0)) * Cylinder(0.65, 3.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    clip_world = (
        Location((0.0, 18.0, CANOPY_BASE_Z + 8.4))
        * Rotation(-10.0, 0.0, 0.0)
        * Rotation(90.0, 0.0, 0.0)
        * clip
    )
    clip_world.label = "P_Camera_Clip"
    return clip_world


def build_battery_tray() -> Part:
    """
    Sleek Contoured Belly Battery Cradle & Curved Landing Skids (PLA, upright flat belly on Z=0, 0 supports!).
    - Replaces 4x M3 bolts, 4x M3 washers, and 4x M3 heat-set inserts with 4 positive-locking
      snap-fit latches + 15 mm Velcro strap backup!
    """
    tray_len = 66.0
    tray_w = 24.4

    with BuildPart() as bp_hull:
        with BuildSketch(Plane.XY.offset(BATT_TRAY_ZMIN)):
            Location((0.0, BATT_CENTER_Y)) * RectangleRounded(20.6, tray_len - 4.0, radius=5.0)
        with BuildSketch(Plane.XY.offset(BATT_TRAY_ZMIN + 3.0)):
            Location((0.0, BATT_CENTER_Y)) * RectangleRounded(tray_w, tray_len, radius=5.0)
        with BuildSketch(Plane.XY.offset(-0.05)):
            Location((0.0, BATT_CENTER_Y)) * RectangleRounded(tray_w, tray_len, radius=5.0)
        loft()

    tray = bp_hull.part

    # Hollow battery pocket (18.8 mm X x 72 mm open Y x 26.5 mm Z from Z=-26.0 up)
    tray = tray - Location((0.0, BATT_CENTER_Y, -26.0)) * Box(18.8, 72.0, 27.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Sleek 45° diamond lightening windows on side walls (0 supports!)
    for sx in (-1.0, 1.0):
        for wy in (BATT_CENTER_Y - 16.0, BATT_CENTER_Y + 16.0):
            hex_pts = [(-5.5, -14.0), (0.0, -19.5), (5.5, -14.0), (5.5, -9.0), (0.0, -3.5), (-5.5, -9.0)]
            with BuildPart() as bp_hw:
                with BuildSketch(Plane.YZ):
                    with BuildLine():
                        Polyline(*hex_pts, close=True)
                    make_face()
                extrude(amount=4.0, both=True)
            tray = tray - Location((sx * 11.5, wy, 0.0)) * bp_hw.part

    # Rev 5: centre side windows + two floor windows (tray was 21.9 g sliced, 10 % of take-off mass)
    for sx in (-1.0, 1.0):
        ctr = [(-5.0, -15.0), (0.0, -20.0), (5.0, -15.0), (5.0, -9.5), (0.0, -4.5), (-5.0, -9.5)]
        with BuildPart() as bp_cw:
            with BuildSketch(Plane.YZ):
                with BuildLine():
                    Polyline(*ctr, close=True)
                make_face()
            extrude(amount=4.0, both=True)
        tray = tray - Location((sx * 11.5, BATT_CENTER_Y, 0.0)) * bp_cw.part
    for wy in (BATT_CENTER_Y - 19.5, BATT_CENTER_Y + 19.5):
        tray = tray - Location((0.0, wy, BATT_TRAY_ZMIN - 0.5)) * extrude(RectangleRounded(12.0, 15.0, radius=3.0), amount=4.0)

    # Bottom 15 mm Velcro strap recess channel (45° chamfered entry -> 0 supports!)
    tray = tray - Location((0.0, BATT_CENTER_Y, BATT_TRAY_ZMIN - 0.1)) * Box(26.0, 16.5, 0.8, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 4x Upward Positive-Locking Snap-Fit Latches (grow straight up from Z=-0.05 -> 0 supports!)
    for sx in (-1.0, 1.0):
        for by in (BATT_SNAP_Y_FWD, BATT_SNAP_Y_AFT):
            tongue = Location((sx * (BATT_SNAP_X - 0.15), by, -1.0)) * Box(1.8, 5.4, DECK_THK + 2.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
            tray = tray + tongue
            barb_pts = [
                (0.0, 0.0),
                (sx * 0.85, 0.85),
                (sx * 0.85, 1.35),
                (0.0, 2.20),
            ]
            with BuildPart() as bp_tb:
                with BuildSketch(Plane.XZ):
                    with BuildLine():
                        Polyline(*barb_pts, close=True)
                    make_face()
                extrude(amount=2.6, both=True)
            barb = Location((sx * (BATT_SNAP_X + 0.70), by, DECK_THK + 0.30)) * bp_tb.part
            tray = tray + barb

    tray.label = "P_Battery_Tray"
    return tray


# ---------------------------------------------------------------------------
# Off-the-Shelf Electronics & Remaining Hardware
# ---------------------------------------------------------------------------
def build_aio_fc() -> Part:
    pcb = extrude(RectangleRounded(33.0, 33.0, radius=3.0), amount=2.0)
    heatsink = Location((0.0, 0.0, 2.0)) * extrude(RectangleRounded(22.0, 22.0, radius=2.0), amount=5.5)
    usbc = Location((0.0, -15.5, 2.0)) * Box(9.0, 6.5, 3.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    fc = pcb + heatsink + usbc
    for fx, fy in [(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)]:
        fc = fc - Location((fx, fy, -0.5)) * Cylinder(1.1, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    fc.label = "E_AIO_FC_SpeedyBee_F405_40A"
    return fc


def build_motor() -> Part:
    m = (
        Cylinder(7.2, 2.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
        + Location((0.0, 0.0, 2.5)) * Cylinder(7.2, 8.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        + Location((0.0, 0.0, 10.5)) * Cylinder(0.75, 3.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )
    m.label = "E_Motor_1103_8000KV"
    return m


def build_prop() -> Part:
    prop = Cylinder(3.5, 4.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for k in range(3):
        prop = prop + (
            Rotation(0, 0, k * 120.0)
            * Location((17.0, 0.0, 2.1))
            * Rotation(14.0, 0.0, 0.0)
            * Box(29.0, 7.2, 0.9, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        )
    prop.label = "E_Prop_2512_3Blade"
    return prop


def build_mtf01() -> Part:
    pcb = extrude(RectangleRounded(17.0, 29.3, radius=1.5), amount=1.6)
    housing = Location((0.0, 0.0, 1.6)) * Box(14.5, 22.0, 12.9, align=(Align.CENTER, Align.CENTER, Align.MIN))
    p = pcb + housing
    # Cut real 4x Ø2.5 mm mounting holes at (+/-6.0, +/-12.15)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            p = p - Location((sx * MTF_DX, sy * MTF_DY, -0.5)) * Cylinder(1.25, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    p.label = "E_MicoAir_MTF01_FlowLiDAR"
    return p


def build_xiao() -> Part:
    b = extrude(RectangleRounded(17.5, 21.0, radius=1.5), amount=9.0)
    b.label = "E_XIAO_ESP32S3_Sense"
    return b


def build_ov2640() -> Part:
    base = Box(8.5, 3.0, 8.5, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    lens = Location((0.0, 3.0, 0.0)) * Rotation(90.0, 0.0, 0.0) * Cylinder(3.4, 3.2, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    c = base + lens
    c.label = "E_OV2640_Camera"
    return c


def build_ep2() -> Part:
    e = Box(10.0, 10.0, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN)) + Location((0.0, 0.0, 1.6)) * Box(3.5, 3.5, 4.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
    e.label = "E_HappyModel_EP2_ELRS"
    return e


def build_lipo() -> Part:
    b = Box(15.8, 67.6, 21.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
    b.label = "E_LiPo_3S_550mAh"
    return b


def build_shcs(d: float, length: float, head_d: float, head_h: float, name: str) -> Part:
    p = Cylinder(d / 2.0, length, align=(Align.CENTER, Align.CENTER, Align.MAX)) + Cylinder(head_d / 2.0, head_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    p.label = name
    return p


def build_washer(id_d: float, od_d: float, thk: float, name: str) -> Part:
    p = Cylinder(od_d / 2.0, thk, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Location((0, 0, -0.1)) * Cylinder(id_d / 2.0, thk + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    p.label = name
    return p


def build_insert(id_d: float, od_d: float, length: float, name: str) -> Part:
    p = Cylinder(od_d / 2.0, length, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Location((0, 0, -0.1)) * Cylinder(id_d / 2.0, length + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    p.label = name
    return p


def export_single_plate_3mf(plate_items: list[tuple[str, Path, tuple[float, float, float]]], out_3mf: Path):
    ns = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    ET.register_namespace("", ns)
    model = ET.Element(f"{{{ns}}}model", unit="millimeter", attrib={"xml:lang": "en-US"})
    md = ET.SubElement(model, f"{{{ns}}}metadata", name="Title")
    md.text = "IndoorScan-25 Rev 5 — Single-Plate Bambu P2S PLA (0.4mm, 0 Supports)"
    resources = ET.SubElement(model, f"{{{ns}}}resources")
    build = ET.SubElement(model, f"{{{ns}}}build")

    stats = []
    for idx, (name, stl_path, (tx, ty, tz)) in enumerate(plate_items, start=1):
        mesh = trimesh.load_mesh(stl_path)
        bounds = mesh.bounds
        cx = 0.5 * (bounds[0][0] + bounds[1][0])
        cy = 0.5 * (bounds[0][1] + bounds[1][1])
        zmin = bounds[0][2]
        mesh.apply_translation([tx - cx, ty - cy, -zmin + tz])
        b2 = mesh.bounds

        # Overhang audit: distinguish steep angled overhangs (-0.98 < nz < -0.766) from clean flat bridges (nz <= -0.98)
        normals = mesh.face_normals
        areas = mesh.area_faces
        centroids = mesh.triangles_center
        off_bed = centroids[:, 2] > 0.35
        steep_angled_mm2 = float(areas[off_bed & (normals[:, 2] < -0.766) & (normals[:, 2] > -0.98)].sum())
        flat_bridge_mm2 = float(areas[off_bed & (normals[:, 2] <= -0.98)].sum())

        stats.append({
            "name": name,
            "watertight": bool(mesh.is_watertight),
            "volume_cm3": round(float(mesh.volume) / 1000.0, 2),
            "mass_pla_g": round(float(mesh.volume) / 1000.0 * 1.24 * 0.62, 1),
            "bounds_mm": [[round(v, 2) for v in b2[0]], [round(v, 2) for v in b2[1]]],
            "steep_angled_overhang_mm2": round(steep_angled_mm2, 2),
            "flat_bridge_mm2": round(flat_bridge_mm2, 2),
        })

        obj = ET.SubElement(resources, f"{{{ns}}}object", id=str(idx), name=name, type="model")
        m_el = ET.SubElement(obj, f"{{{ns}}}mesh")
        verts_el = ET.SubElement(m_el, f"{{{ns}}}vertices")
        for v in mesh.vertices:
            ET.SubElement(verts_el, f"{{{ns}}}vertex", x=f"{v[0]:.4f}", y=f"{v[1]:.4f}", z=f"{v[2]:.4f}")
        tris_el = ET.SubElement(m_el, f"{{{ns}}}triangles")
        for f in mesh.faces:
            ET.SubElement(tris_el, f"{{{ns}}}triangle", v1=str(int(f[0])), v2=str(int(f[1])), v3=str(int(f[2])))
        ET.SubElement(build, f"{{{ns}}}item", objectid=str(idx))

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
    model_xml = ET.tostring(model, encoding="utf-8", xml_declaration=True)
    with zipfile.ZipFile(out_3mf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", content_types)
        zf.writestr("_rels/.rels", rels)
        zf.writestr("3D/3dmodel.model", model_xml)
    return stats


def main():
    print("Building IndoorScan-25 Rev 5 Generative Organic Parts...")
    p_frame = build_frame_main()
    p_canopy = build_top_canopy()
    p_cam_clip = build_camera_clip()
    p_tray = build_battery_tray()

    e_fc = build_aio_fc()
    e_motor = build_motor()
    e_prop = build_prop()
    e_mtf = build_mtf01()
    e_xiao = build_xiao()
    e_cam = build_ov2640()
    e_ep2 = build_ep2()
    e_lipo = build_lipo()

    h_m2x4 = build_shcs(2.0, 4.0, 3.8, 2.0, "H_M2x4_SHCS")
    h_m2x8 = build_shcs(2.0, 8.0, 3.8, 2.0, "H_M2x8_SHCS")
    h_m2w = build_washer(2.2, 5.0, 0.3, "H_M2_Washer")
    h_m2ins = build_insert(2.0, 3.2, 4.0, "H_M2x4x3.2_HeatInsert")

    all_parts = [
        p_frame, p_canopy, p_cam_clip, p_tray,
        e_fc, e_motor, e_prop, e_mtf, e_xiao, e_cam, e_ep2, e_lipo,
        h_m2x4, h_m2x8, h_m2w, h_m2ins,
    ]
    for pt in all_parts:
        export_step(pt, str(PARTS_DIR / f"{pt.label}.step"))
    print(f"Exported {len(all_parts)} individual STEP parts to {PARTS_DIR}")

    fc_pos = Location((0.0, 0.0, FC_BOSS_H)) * e_fc
    mtf_pos = Location((0.0, MTF_Y, MTF_FLOOR_Z + 0.05)) * e_mtf
    xiao_pos = Location((0.0, -2.0, CANOPY_BASE_Z + 4.9)) * e_xiao
    cam_pos = Location((0.0, 22.8, CANOPY_BASE_Z + 7.6)) * Rotation(-10.0, 0.0, 0.0) * e_cam
    ep2_pos = Location((0.0, -25.5, DECK_THK + 0.1)) * e_ep2
    lipo_pos = Location((0.0, BATT_CENTER_Y, -25.8)) * e_lipo

    motors_pos = [Location((mx, my, MOTOR_PAD_THK)) * e_motor for mx, my in MOTOR_COORDS]
    props_pos = [Location((mx, my, MOTOR_PAD_THK + 11.2)) * e_prop for mx, my in MOTOR_COORDS]

    bolts_pos, washers_pos, inserts_pos = [], [], []
    for mx, my in MOTOR_COORDS:
        for k in range(4):
            a = math.radians(k * 90.0)
            bolts_pos.append(Location((mx + 4.50 * math.cos(a), my + 4.50 * math.sin(a), 0.0)) * Rotation(180.0, 0.0, 0.0) * h_m2x4)

    for fx, fy in [(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)]:
        inserts_pos.append(Location((fx, fy, FC_BOSS_H - 4.0)) * h_m2ins)
        washers_pos.append(Location((fx, fy, FC_BOSS_H + 2.0)) * h_m2w)
        bolts_pos.append(Location((fx, fy, FC_BOSS_H + 2.3)) * h_m2x8)

    check_pairs = [
        ("P_Frame_Main", p_frame, "P_Top_Canopy", p_canopy),
        ("P_Frame_Main", p_frame, "P_Battery_Tray", p_tray),
        ("P_Frame_Main", p_frame, "E_AIO_FC", fc_pos),
        ("P_Frame_Main", p_frame, "E_MicoAir_MTF01", mtf_pos),
        ("P_Frame_Main", p_frame, "E_HappyModel_EP2", ep2_pos),
        ("P_Frame_Main", p_frame, "E_Prop_FL", props_pos[0]),
        ("P_Frame_Main", p_frame, "E_Motor_FL", motors_pos[0]),
        ("P_Top_Canopy", p_canopy, "E_AIO_FC", fc_pos),
        ("P_Top_Canopy", p_canopy, "E_XIAO_ESP32S3", xiao_pos),
        ("P_Top_Canopy", p_canopy, "E_OV2640_Camera", cam_pos),
        ("P_Top_Canopy", p_canopy, "P_Camera_Clip", p_cam_clip),
        ("P_Battery_Tray", p_tray, "E_LiPo_3S_550mAh", lipo_pos),
        ("E_LiPo_3S_550mAh", lipo_pos, "E_MicoAir_MTF01", mtf_pos),
        ("E_AIO_FC", fc_pos, "E_XIAO_ESP32S3", xiao_pos),
    ]
    print("\n=== SOLID INTERFERENCE AUDIT ===")
    max_ov = 0.0
    for n1, s1, n2, s2 in check_pairs:
        inter = s1 & s2
        vol = float(inter.volume) if inter and hasattr(inter, "volume") else 0.0
        max_ov = max(max_ov, vol)
        status = "PASS" if vol < 0.01 else "FAIL"
        print(f"  [{status}] {n1:18s} vs {n2:18s} => {vol:.3f} mm^3")

    p_frame.color = Color(0.18, 0.21, 0.26)
    p_canopy.color = Color(0.08, 0.62, 0.85)
    p_cam_clip.color = Color(0.95, 0.55, 0.12)
    p_tray.color = Color(0.22, 0.25, 0.30)

    asm = Compound(label="IndoorScanDrone_Rev5_Assembly", children=[
        Compound(label="Printed Parts", children=[p_frame, p_canopy, p_cam_clip, p_tray]),
        Compound(label="Electronics", children=[fc_pos, mtf_pos, xiao_pos, cam_pos, ep2_pos, lipo_pos, *motors_pos, *props_pos]),
        Compound(label="Bolts-Nuts-Washers", children=[*bolts_pos, *washers_pos]),
        Compound(label="Heat Inserts", children=[*inserts_pos]),
    ])
    export_step(asm, str(CAD_DIR / "IndoorScanDrone_Assembly.step"))

    # Print-oriented parts (ALL flat on Z=0 with ZERO supports!)
    p_frame_print = p_frame
    p_canopy_print = Location((0.0, 0.0, -CANOPY_BASE_Z)) * p_canopy
    p_tray_print = p_tray  # Upright: flat belly skids on Z=0, snap tongues point straight UP!
    p_clip_print = (
        extrude(RectangleRounded(12.6, 8.8, radius=2.0), amount=3.2)
        - Location((0.0, 1.5, -0.5)) * Box(8.6, 6.8, 4.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
        + Location(( 6.3, 2.5, 0.0)) * Cylinder(0.65, 3.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
        + Location((-6.3, 2.5, 0.0)) * Cylinder(0.65, 3.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )

    stl_map = [
        ("P_Frame_Main", p_frame_print, (98.0, 128.0, 0.0)),
        ("P_Top_Canopy", p_canopy_print, (216.0, 88.0, 0.0)),
        ("P_Battery_Tray", p_tray_print, (218.0, 188.0, 0.0)),
        ("P_Camera_Clip", p_clip_print, (216.0, 32.0, 0.0)),
    ]
    plate_items = []
    for name, part_obj, pos in stl_map:
        sp = STL_TMP / f"{name}.stl"
        export_stl(part_obj, str(sp), tolerance=0.05, angular_tolerance=0.15)
        plate_items.append((name, sp, pos))

    out_3mf = CAD_DIR / "IndoorScanDrone_P2S_PLA_0.4.3mf"
    plate_stats = export_single_plate_3mf(plate_items, out_3mf)

    render_parts = {
        "P_Frame_Main": p_frame,
        "P_Top_Canopy": p_canopy,
        "P_Camera_Clip": p_cam_clip,
        "P_Battery_Tray": p_tray,
        "E_AIO_FC": fc_pos,
        "E_MicoAir_MTF01": mtf_pos,
        "E_XIAO_ESP32S3": xiao_pos,
        "E_OV2640": cam_pos,
        "E_HappyModel_EP2": ep2_pos,
        "E_LiPo_3S": lipo_pos,
        "E_Motors": Compound(children=motors_pos),
        "E_Props": Compound(children=props_pos),
        "H_Bolts": Compound(children=bolts_pos),
        "H_Washers": Compound(children=washers_pos),
        "H_Inserts": Compound(children=inserts_pos),
    }
    for rname, robj in render_parts.items():
        export_stl(robj, str(RENDER_STL / f"{rname}.stl"), tolerance=0.08, angular_tolerance=0.2)

    all_min_x = min(s["bounds_mm"][0][0] for s in plate_stats)
    all_min_y = min(s["bounds_mm"][0][1] for s in plate_stats)
    all_max_x = max(s["bounds_mm"][1][0] for s in plate_stats)
    all_max_y = max(s["bounds_mm"][1][1] for s in plate_stats)
    total_pla_g = round(sum(s["mass_pla_g"] for s in plate_stats), 1)

    summary = {
        "max_interference_mm3": round(max_ov, 4),
        "single_plate_bbox_mm": [round(all_min_x, 1), round(all_min_y, 1), round(all_max_x, 1), round(all_max_y, 1)],
        "fits_256x256_p2s": bool(all_min_x >= 0 and all_min_y >= 0 and all_max_x <= 256.0 and all_max_y <= 256.0),
        "total_estimated_pla_g": total_pla_g,
        "hardware_counts": {"bolts": len(bolts_pos), "washers": len(washers_pos), "heat_inserts": len(inserts_pos)},
        "parts": plate_stats,
    }
    (REPO_ROOT / "scripts" / "cad_audit_rev5.json").write_text(json.dumps(summary, indent=2))
    print("\n=== SINGLE-PLATE 3MF & PRINTABILITY AUDIT ===")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
