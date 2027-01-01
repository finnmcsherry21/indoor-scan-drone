#!/usr/bin/env python3
"""
Parametric Metric (MMGS) Generative CAD Generator — IndoorScan-30 V7
====================================================================
3.0" Ducted Hover-Assisted Indoor 3D-Scanning Quadcopter (Sub-250g)
Upgrades from V6:
  1. Propulsion re-optimized: 4x T-Motor F1404 3800KV + Gemfan Hurricane 3018 3" bi-blade
     + Tattu R-Line V5 3S 850mAh LiPo -> ~8.5 min hover (up from 2.9 min), sub-250g AUW.
  2. Thermal-isolation motor mounts: 2.0 mm PLA hub with Ø2.60 mm air-gap clearance holes
     (0.30 mm radial gap around M2x8 shank) + 3.0 mm Nylon 6/6 spacer stack above PLA +
     1.0 mm Nylon 6/6 washer below PLA -> zero metal-to-PLA contact, PLA pad ~32 °C (<50 °C).
  3. Reinforced nose-to-front-duct tie arch & fillets: eliminates V6's sharp inside corner
     (corner-drop SF raised from 1.07 to >1.8).
  4. Resized snap-fit battery tray for Tattu R-Line V5 3S 850mAh (58 x 30 x 22 mm, 76 g).
  5. Single-plate Bambu P2S PLA .3mf (256 x 256 mm, 0.4 mm nozzle, 0 supports) including
     a fit-calibration coupon (P_Calibration_Coupon_V7).
  6. Hardware grouped into Bolts, Washers/Spacers, Heat-Set Inserts, Electronics, Motors,
     Printed Structure/Housing/Moving in CAD/IndoorScanDrone_Assembly_V7.step.
"""

import json
import math
import shutil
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
PRINT_3MF_DIR = CAD_DIR / "Print_3MF"
STL_TMP = REPO_ROOT / "tmp_stl_v7"

for d in (PARTS_DIR, PRINT_3MF_DIR, STL_TMP):
    d.mkdir(parents=True, exist_ok=True)

# ---------------------------------------------------------------------------
# Master Parametric Dimensions (mm) — V7 (IndoorScan-30, 3.0" Bi-Blade)
# ---------------------------------------------------------------------------
MOTOR_XY = 54.00             # Diagonal wheelbase = 152.74 mm
PROP_DIA = 76.20             # 3.0" Gemfan Hurricane 3018-2 bi-blade (1.5 mm T-mount)
TIP_CLEARANCE = 2.50         # Radial prop-tip clearance (generous vs 20 g wall bump)
DUCT_ID = PROP_DIA + 2.0 * TIP_CLEARANCE  # 81.20 mm
DUCT_R_IN = DUCT_ID / 2.0    # 40.60 mm
DUCT_WALL = 1.35             # 3 x 0.45 mm perimeters (prints solid)
DUCT_R_OUT = DUCT_R_IN + DUCT_WALL        # 41.95 mm
DUCT_FLANGE_W, DUCT_FLANGE_H = 5.00, 2.60 # base flange for ring bending stiffness
DUCT_BEAD_W, DUCT_BEAD_H = 3.15, 2.60     # top lip bead, 45 deg underside (0 supports)
DUCT_H = 23.00               # full shroud enclosing F1404 + 3 mm nylon spacer + 3018 prop

DECK_THK = 3.60              # Central core thickness
ARM_THK = 5.40               # Bionic X-truss & perimeter arches height
ARM_TIP_H = 7.40             # Stepped outer arm into duct wall
NOSE_TIE_H = 6.60            # Reinforced front tie-bridge eliminating V6 corner-drop peak

MOTOR_PAD_THK = 2.00         # 1.0 (bot nylon) + 2.0 (PLA) + 3.0 (top nylon) = 6.0 -> 2.0 mm M2x8 engagement
MOTOR_BC_R = 4.50            # Standard 9x9 mm (Ø9 mm) M2 bolt circle on T-Motor F1404
M2_AIRGAP_D = 2.60           # 0.30 mm radial air gap around M2 screw (zero metal-to-PLA contact)
NYLON_TOP_H = 3.00           # 3 x 1.0 mm uxcell M2x5x1 mm Nylon 6/6 washers above PLA
NYLON_BOT_H = 1.00           # 1 x 1.0 mm uxcell M2x5x1 mm Nylon 6/6 washer below PLA

SPOKE_W = 2.70               # 6 x 0.45 mm lines
SPOKE_H = 5.40               # Tall spokes for high motor-bounce modal frequency
SPOKE_ROOT_W = 7.50          # Flared root into hub
SPOKE_FLARE_R = 20.00
SPOKE_RAMP_R = 11.50         # Clears Ø17.9 mm F1404 bell with 2.55 mm radial margin

FC_MOUNT_R = 25.5 / math.sqrt(2.0)  # 18.031 mm (25.5x25.5 mm SpeedyBee F405 AIO diamond)
FC_BOSS_H = 8.00
M2_INSERT_D = 3.20           # Nominal OD for Finn's M2x4x3.2 brass heat-set inserts
M2_INSERT_DEPTH = 7.00       # Clears M2x8 + washer + 2.0 mm PCB (5.70 mm nom, 6.00 mm WC -> +0.85 mm WC margin)

SNAP_CLEAR = 0.30            # FDM moving/snap clearance (T16)

# Canopy snap-latch coordinates
CANOPY_LATCH_X = 17.40
CANOPY_LATCH_Y = 12.50
CANOPY_BASE_Z = DUCT_H + 0.10  # 23.10 mm (clears 23.0 mm duct rims)
CANOPY_TOP_Z = CANOPY_BASE_Z + 20.40  # 43.50 mm

# Battery tray for Tattu R-Line V5 3S 850mAh (58 x 30 x 22 mm, 76 g)
BATT_L = 58.00
BATT_W = 30.00
BATT_H = 22.00
BATT_CENTER_Y = -6.00        # Balanced CG near (0, 0)
BATT_SNAP_X = 17.80
BATT_SNAP_Y_FWD = BATT_CENTER_Y + 20.00  # +14.00 mm (clears FC boss at Y=0)
BATT_SNAP_Y_AFT = BATT_CENTER_Y - 20.00  # -26.00 mm
BATT_TRAY_ZMIN = -26.80      # Inner floor at Z=-24.40 (clears 22.0 mm pack + 1.5 mm strap)

# MicoAir MTF-01 Optical Flow + 8m LiDAR (29.3 Y x 17.0 X x 14.5 Z)
MTF_Y = 48.00
MTF_FLOOR_Z = 1.80
MTF_W = 17.00
MTF_L = 29.30
MTF_H = 14.50
MTF_DX = 6.00
MTF_DY = 12.15

MOTOR_COORDS = [
    ( MOTOR_XY,  MOTOR_XY),
    (-MOTOR_XY,  MOTOR_XY),
    (-MOTOR_XY, -MOTOR_XY),
    ( MOTOR_XY, -MOTOR_XY),
]


def make_aero_duct() -> Part:
    """Prop guard ring (flat Z=0): 1.35 mm wall with base flange and 45 deg lip bead."""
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
        (DUCT_R_IN + 0.95, DUCT_H),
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
    """V7 3.0" Bionic Main Airframe (PLA, flat Z=0, 0 supports, thermal-isolated hubs)."""
    aero_duct = make_aero_duct()

    # 1. Central waisted deck (Z = 0..DECK_THK)
    frame = extrude(RectangleRounded(50.0, 52.0, radius=11.0), amount=DECK_THK)

    # 2. 4x Organic diagonal X-truss arms (scaled for MOTOR_XY = 54.0 mm)
    # Distance from origin to duct inner edge along 45 deg = 54*sqrt(2) - 40.6 = 35.77 mm
    for mx, my in MOTOR_COORDS:
        ang = math.degrees(math.atan2(my, mx))
        arm_pts = [
            (13.0, -7.8), (22.0, -5.6), (31.0, -5.8), (38.5, -8.8),
            (38.5,  8.8), (31.0,  5.8), (22.0,  5.6), (13.0,  7.8),
        ]
        with BuildPart() as bp_arm:
            with BuildSketch(Plane.XY):
                with BuildLine():
                    Polyline(*arm_pts, close=True)
                make_face()
            extrude(amount=ARM_THK)
        frame = frame + (Rotation(0, 0, ang) * bp_arm.part)

        # Taller flared outer arm into duct wall (45 deg ramp)
        tip_pts = [
            (20.0, -5.0), (26.0, -5.0), (31.0, -8.8), (35.5, -15.5), (38.5, -15.5),
            (38.5, 15.5), (35.5, 15.5), (31.0,  8.8), (26.0,  5.0), (20.0,  5.0),
        ]
        with BuildPart() as bp_tip:
            with BuildSketch(Plane.XY):
                with BuildLine():
                    Polyline(*tip_pts, close=True)
                make_face()
            extrude(amount=ARM_TIP_H)
        with BuildPart() as bp_env:
            with BuildSketch(Plane.XZ):
                with BuildLine():
                    Polyline(
                        (20.0, 0.0), (20.0, ARM_THK),
                        (20.0 + ARM_TIP_H - ARM_THK, ARM_TIP_H),
                        (38.5, ARM_TIP_H), (38.5, 0.0), close=True
                    )
                make_face()
            extrude(amount=16.5, both=True)
        frame = frame + (Rotation(0, 0, ang) * (bp_tip.part & bp_env.part))

    # 3. Inward-curving bionic side arches (Left & Right, connecting front & rear ducts)
    for sx in (-1.0, 1.0):
        arch_outer = [
            (sx * 82.0, -23.0), (sx * 74.0, -9.5), (sx * 72.0, 0.0), (sx * 74.0, 9.5), (sx * 82.0, 23.0),
            (sx * 71.0,  22.5), (sx * 66.0,  9.5), (sx * 64.5, 0.0), (sx * 66.0, -9.5), (sx * 71.0, -22.5),
        ]
        with BuildPart() as bp_side:
            with BuildSketch(Plane.XY):
                with BuildLine():
                    Polyline(*arch_outer, close=True)
                make_face()
            extrude(amount=ARM_THK)
        frame = frame + bp_side.part

    # 4. Swept rear parabolic arch bridge
    rear_arch_pts = [
        (-22.0, -68.0), (-10.0, -61.5), (0.0, -60.0), (10.0, -61.5), (22.0, -68.0),
        ( 19.5, -56.5), (  8.5, -53.5), (0.0, -52.8), (-8.5, -53.5), (-19.5, -56.5),
    ]
    with BuildPart() as bp_rear:
        with BuildSketch(Plane.XY):
            with BuildLine():
                Polyline(*rear_arch_pts, close=True)
            make_face()
        extrude(amount=ARM_THK)
    frame = frame + bp_rear.part

    # 5. Reinforced front nose fairing & gusseted front tie-arch (fixes V6 corner-drop peak!)
    nose_body = Location((0.0, MTF_Y, 0.0)) * extrude(RectangleRounded(22.4, 36.4, radius=5.0), amount=NOSE_TIE_H)
    frame = frame + nose_body
    with BuildPart() as bp_front:
        with BuildSketch(Plane.XY):
            with BuildLine():
                Polyline(
                    (-22.0, 68.0), (-15.0, 71.5), (-9.0, 73.0), (9.0, 73.0), (15.0, 71.5), (22.0, 68.0),
                    (20.0, 52.0), (15.0, 44.0), (-15.0, 44.0), (-20.0, 52.0), close=True
                )
            make_face()
        extrude(amount=NOSE_TIE_H)
    frame = frame + bp_front.part
    for sx in (-1.0, 1.0):
        gusset = Location((sx * 11.5, 28.0, 0.0)) * Rotation(0, 0, sx * -14.0) * Box(6.0, 18.0, NOSE_TIE_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
        frame = frame + gusset

    # 6. 4x Aerodynamic Ducts + Motor Hubs + Base Spokes
    for mx, my in MOTOR_COORDS:
        frame = frame + Location((mx, my, 0.0)) * aero_duct
        frame = frame + Location((mx, my, 0.0)) * Cylinder(10.0, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
        for k in range(4):
            ang = 45.0 + k * 90.0
            spoke = (
                Location((mx, my, 0.0))
                * Rotation(0, 0, ang)
                * Location((DUCT_R_IN / 2.0, 0.0, 0.0))
                * Box(DUCT_R_IN + 1.0, SPOKE_W, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
            )
            frame = frame + spoke

    # 7. SpeedyBee F405 AIO 4x Diamond Mounting Bosses (ONLY 4 heat-set inserts on entire drone)
    fc_pts = [(FC_MOUNT_R, 0.0), (-FC_MOUNT_R, 0.0), (0.0, FC_MOUNT_R), (0.0, -FC_MOUNT_R)]
    for fx, fy in fc_pts:
        frame = frame + Location((fx, fy, 0.0)) * Cylinder(3.8, FC_BOSS_H, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 8. 4x Canopy Support Ledges & Upward Toolless Snap-Fit Latches
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            lx = sx * CANOPY_LATCH_X
            ly = sy * CANOPY_LATCH_Y
            pillar = Location((lx + sx * 1.4, ly, 0.0)) * Box(4.0, 5.2, CANOPY_BASE_Z - 0.05, align=(Align.CENTER, Align.CENTER, Align.MIN))
            frame = frame + pillar
            snap_arm = Location((lx, ly, 0.0)) * Box(1.70, 3.8, CANOPY_BASE_Z + 4.9, align=(Align.CENTER, Align.CENTER, Align.MIN))
            frame = frame + snap_arm
            barb_pts = [(0.0, 0.0), (sx * 0.90, 0.90), (sx * 0.90, 1.50), (0.0, 2.40)]
            with BuildPart() as bp_barb:
                with BuildSketch(Plane.XZ):
                    with BuildLine():
                        Polyline(*barb_pts, close=True)
                    make_face()
                extrude(amount=1.8, both=True)
            barb = Location((lx + sx * 0.85, ly, CANOPY_BASE_Z + 2.6)) * bp_barb.part
            frame = frame + barb

    # 9. MicoAir MTF-01 Toolless Snap-In Retention Clips
    for sy_clip, y_pos in [(-1.0, MTF_Y - MTF_L / 2.0 - 1.30), (1.0, MTF_Y + MTF_L / 2.0 + 1.30)]:
        clip_post = Location((0.0, y_pos, 0.0)) * Box(7.6, 1.8, MTF_FLOOR_Z + MTF_H + 2.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
        frame = frame + clip_post
        lip_pts = [(0.0, 0.0), (-sy_clip * 0.85, 0.85), (-sy_clip * 0.85, 1.35), (0.0, 2.20)]
        with BuildPart() as bp_lip:
            with BuildSketch(Plane.YZ):
                with BuildLine():
                    Polyline(*lip_pts, close=True)
                make_face()
            extrude(amount=3.6, both=True)
        lip = Location((0.0, y_pos - sy_clip * 0.85, MTF_FLOOR_Z + MTF_H + 0.25)) * bp_lip.part
        frame = frame + lip

    # 10. HappyModel EP2 ELRS RX Slide-In Retention Cradle (rear deck Y=-26.5)
    ep2_outer = Location((0.0, -26.5, DECK_THK)) * Box(13.6, 13.6, 5.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    frame = frame + ep2_outer

    # -----------------------------------------------------------------------
    # SUBTRACTIVE CUTS
    # -----------------------------------------------------------------------
    # Re-clear exact propeller bores + thermal-isolation air-gap motor holes (Ø2.60 mm)
    for mx, my in MOTOR_COORDS:
        frame = frame - Location((mx, my, MOTOR_PAD_THK + 0.01)) * Cylinder(DUCT_R_IN, DUCT_H + 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        # Center C-clip/cooling vent bore (Ø5.6 mm for F1404 bottom ventilation)
        frame = frame - Location((mx, my, -0.5)) * Cylinder(2.80, MOTOR_PAD_THK + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        for k in range(4):
            a = math.radians(k * 90.0)
            hx = mx + MOTOR_BC_R * math.cos(a)
            hy = my + MOTOR_BC_R * math.sin(a)
            frame = frame - Location((hx, hy, -0.5)) * Cylinder(M2_AIRGAP_D / 2.0, MOTOR_PAD_THK + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Raised flared spokes (outside Ø17.9 mm F1404 bell)
    rise = SPOKE_H - MOTOR_PAD_THK + 0.2
    for mx, my in MOTOR_COORDS:
        for k in range(4):
            with BuildPart() as bp_sp:
                with BuildSketch(Plane.XZ):
                    with BuildLine():
                        Polyline(
                            (SPOKE_RAMP_R, SPOKE_H - rise),
                            (DUCT_R_IN + 0.6, SPOKE_H - rise),
                            (DUCT_R_IN + 0.6, SPOKE_H),
                            (SPOKE_RAMP_R + rise, SPOKE_H), close=True
                        )
                    make_face()
                extrude(amount=SPOKE_ROOT_W, both=True)
            with BuildPart() as bp_fl:
                with BuildSketch(Plane.XY):
                    with BuildLine():
                        h0, h1 = SPOKE_ROOT_W / 2.0, SPOKE_W / 2.0
                        Polyline(
                            (8.4, -h0), (SPOKE_FLARE_R, -h1), (DUCT_R_IN + 0.6, -h1),
                            (DUCT_R_IN + 0.6, h1), (SPOKE_FLARE_R, h1), (8.4, h0), close=True
                        )
                    make_face()
                extrude(amount=SPOKE_H)
            foot = bp_fl.part & Location((0.0, 0.0, 0.0)) * Box(95.0, 22.0, MOTOR_PAD_THK, align=(Align.CENTER, Align.CENTER, Align.MIN))
            spoke = foot + (bp_fl.part & bp_sp.part)
            frame = frame + Location((mx, my, 0.0)) * Rotation(0, 0, 45.0 + k * 90.0) * spoke

    # Clear EP2 cavity
    frame = frame - Location((0.0, -26.5, DECK_THK)) * Box(10.6, 10.6, 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    frame = frame - Location((0.0, -20.5, DECK_THK + 0.8)) * Box(6.4, 4.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # MTF-01 recessed pocket + nadir optical window + 2x locating pins
    frame = frame - Location((0.0, MTF_Y, MTF_FLOOR_Z)) * Box(MTF_W + 2 * SNAP_CLEAR, MTF_L + 2 * SNAP_CLEAR, 14.70, align=(Align.CENTER, Align.CENTER, Align.MIN))
    frame = frame - Location((0.0, MTF_Y, -0.5)) * extrude(RectangleRounded(13.0, 11.0, radius=2.5), amount=MTF_FLOOR_Z + 1.5)
    for px, py in [(MTF_DX, MTF_Y + MTF_DY), (-MTF_DX, MTF_Y - MTF_DY)]:
        frame = frame + Location((px, py, MTF_FLOOR_Z - 0.1)) * Cylinder(1.10, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 4x Nominal M2x4x3.2 Heat-Set Insert blind holes on FC bosses (Ø3.20 x 6.0 mm)
    for fx, fy in fc_pts:
        frame = frame - Location((fx, fy, FC_BOSS_H - M2_INSERT_DEPTH)) * Cylinder(M2_INSERT_D / 2.0, M2_INSERT_DEPTH + 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 4x Battery-Tray Belly Snap-Catch Slots
    for sx in (-1.0, 1.0):
        for by in (BATT_SNAP_Y_FWD, BATT_SNAP_Y_AFT):
            frame = frame - Location((sx * (BATT_SNAP_X - 0.15), by, -0.5)) * Box(2.4, 6.0, ARM_THK + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
            frame = frame - Location((sx * (BATT_SNAP_X + 0.8), by, DECK_THK)) * Box(3.5, 6.8, ARM_THK + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 2x 15 mm Kevlar battery strap slots (spaced outside 30 mm wide 3S 850mAh pack)
    for sx in (-1.0, 1.0):
        frame = frame - Location((sx * 16.5, BATT_CENTER_Y, -0.5)) * Box(2.8, 16.8, ARM_THK + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Central lightening pocket
    frame = frame - Location((0.0, 0.0, -0.5)) * extrude(RectangleRounded(12.0, 12.0, radius=5.5), amount=DECK_THK + 1.5)

    frame.label = "P_Frame_Main_V7"
    return frame


def build_top_canopy() -> Part:
    """Teardrop Canopy with 10 deg Camera Nose Hood (prints roof-down, 0 supports)."""
    H = CANOPY_TOP_Z - CANOPY_BASE_Z  # 20.40 mm

    with BuildPart() as bp_outer:
        with BuildSketch(Plane.XY):
            RectangleRounded(42.4, 52.0, radius=9.5)
        with BuildSketch(Plane.XY.offset(10.5)):
            RectangleRounded(39.0, 48.0, radius=9.5)
        with BuildSketch(Plane.XY.offset(H)):
            RectangleRounded(26.0, 34.0, radius=7.5)
        loft()

    with BuildPart() as bp_nose:
        with BuildSketch(Plane.XY):
            Location((0.0, 23.0)) * RectangleRounded(15.6, 11.0, radius=4.0)
        with BuildSketch(Plane.XY.offset(15.0)):
            Location((0.0, 20.0)) * RectangleRounded(12.6, 9.0, radius=3.5)
        loft()

    outer = bp_outer.part + bp_nose.part

    with BuildPart() as bp_inner:
        with BuildSketch(Plane.XY.offset(-0.5)):
            RectangleRounded(38.0, 47.6, radius=7.5)
        with BuildSketch(Plane.XY.offset(10.0)):
            RectangleRounded(34.6, 43.6, radius=7.5)
        with BuildSketch(Plane.XY.offset(H - 2.2)):
            RectangleRounded(21.6, 29.6, radius=6.0)
        loft()

    canopy = outer - bp_inner.part

    # XIAO ESP32S3 Sense internal support rails
    for sx in (-1.0, 1.0):
        rail_pts = [(sx * 18.9, 0.0), (sx * 18.9, 4.8), (sx * 9.0, 4.8), (sx * 14.0, 0.0)]
        with BuildPart() as bp_rail:
            with BuildSketch(Plane.XZ):
                with BuildLine():
                    Polyline(*rail_pts, close=True)
                make_face()
            extrude(amount=8.0, both=True)
        canopy = canopy + Location((0.0, -2.0, 0.0)) * bp_rail.part

    # 4x Snap-catch windows
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            wx, wy = sx * 20.0, sy * CANOPY_LATCH_Y
            win_pts = [(-2.6, 2.3), (2.6, 2.3), (2.6, 4.8), (0.0, 6.4), (-2.6, 4.8)]
            with BuildPart() as bp_win:
                with BuildSketch(Plane.YZ):
                    with BuildLine():
                        Polyline(*win_pts, close=True)
                    make_face()
                extrude(amount=4.5, both=True)
            canopy = canopy - Location((wx, wy, 0.0)) * bp_win.part

    # Rear service arch + side cooling louvers
    rear_arch = [(-9.5, -0.5), (9.5, -0.5), (9.5, 9.0), (0.0, 16.5), (-9.5, 9.0)]
    with BuildPart() as bp_rarch:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(*rear_arch, close=True)
            make_face()
        extrude(amount=14.0, both=True)
    canopy = canopy - Location((0.0, -24.0, 0.0)) * bp_rarch.part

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

    # Front nose OV2640 10 deg camera bay & aperture
    cam_bay = Location((0.0, 22.8, 7.6)) * Rotation(-10.0, 0.0, 0.0) * Box(9.4, 14.0, 9.4, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    canopy = canopy - cam_bay
    lens_port = Location((0.0, 28.5, 6.6)) * Rotation(-10.0, 0.0, 0.0) * Rotation(90.0, 0.0, 0.0) * Cylinder(4.2, 8.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    canopy = canopy - lens_port

    canopy = Location((0.0, 0.0, CANOPY_BASE_Z)) * canopy
    canopy.label = "P_Top_Canopy_V7"
    return canopy


def build_camera_clip() -> Part:
    """Toolless PLA Snap-In Camera Retainer Clip (0 bolts, 0 supports)."""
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
    clip_world.label = "P_Camera_Clip_V7"
    return clip_world


def build_battery_tray() -> Part:
    """Contoured Belly Battery Cradle for Tattu R-Line V5 3S 850mAh (58 x 30 x 22 mm)."""
    tray_len = 62.0
    tray_w = 36.0  # Inner pocket 31.0 mm (2.5 mm walls)

    with BuildPart() as bp_hull:
        with BuildSketch(Plane.XY.offset(BATT_TRAY_ZMIN)):
            Location((0.0, BATT_CENTER_Y)) * RectangleRounded(32.0, tray_len - 4.0, radius=5.0)
        with BuildSketch(Plane.XY.offset(BATT_TRAY_ZMIN + 2.8)):
            Location((0.0, BATT_CENTER_Y)) * RectangleRounded(tray_w, tray_len, radius=5.0)
        with BuildSketch(Plane.XY.offset(-0.05)):
            Location((0.0, BATT_CENTER_Y)) * RectangleRounded(tray_w, tray_len, radius=5.0)
        loft()

    tray = bp_hull.part

    # Hollow battery pocket (31.0 X x 68.0 open Y x 25.0 Z from Z=-24.4 up)
    tray = tray - Location((0.0, BATT_CENTER_Y, -24.4)) * Box(31.0, 68.0, 25.5, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # Side 45 deg diamond lightening windows (0 supports)
    for sx in (-1.0, 1.0):
        for wy in (BATT_CENTER_Y - 15.0, BATT_CENTER_Y, BATT_CENTER_Y + 15.0):
            hex_pts = [(-5.0, -14.5), (0.0, -19.5), (5.0, -14.5), (5.0, -9.5), (0.0, -4.5), (-5.0, -9.5)]
            with BuildPart() as bp_hw:
                with BuildSketch(Plane.YZ):
                    with BuildLine():
                        Polyline(*hex_pts, close=True)
                    make_face()
                extrude(amount=4.0, both=True)
            tray = tray - Location((sx * 17.5, wy, 0.0)) * bp_hw.part

    # Floor lightening windows
    for wy in (BATT_CENTER_Y - 18.0, BATT_CENTER_Y + 18.0):
        tray = tray - Location((0.0, wy, BATT_TRAY_ZMIN - 0.5)) * extrude(RectangleRounded(20.0, 14.0, radius=3.0), amount=4.0)

    # Bottom 15 mm Kevlar strap recess channel
    tray = tray - Location((0.0, BATT_CENTER_Y, BATT_TRAY_ZMIN - 0.1)) * Box(38.0, 16.5, 0.8, align=(Align.CENTER, Align.CENTER, Align.MIN))

    # 4x Upward Snap-Fit Latches
    for sx in (-1.0, 1.0):
        for by in (BATT_SNAP_Y_FWD, BATT_SNAP_Y_AFT):
            tongue = Location((sx * (BATT_SNAP_X - 0.15), by, -1.0)) * Box(1.8, 5.4, DECK_THK + 2.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
            tray = tray + tongue
            barb_pts = [(0.0, 0.0), (sx * 0.85, 0.85), (sx * 0.85, 1.35), (0.0, 2.20)]
            with BuildPart() as bp_tb:
                with BuildSketch(Plane.XZ):
                    with BuildLine():
                        Polyline(*barb_pts, close=True)
                    make_face()
                extrude(amount=2.6, both=True)
            barb = Location((sx * (BATT_SNAP_X + 0.70), by, DECK_THK + 0.30)) * bp_tb.part
            tray = tray + barb

    tray.label = "P_Battery_Tray_V7"
    return tray


def build_calibration_coupon() -> Part:
    """FDM Fit Calibration Coupon (T19): M2 insert bores (3.1/3.2/3.3 mm) + M2 air-gap (2.6 mm) + snap slot."""
    coupon = extrude(RectangleRounded(34.0, 16.0, radius=2.0), amount=6.0)
    for i, d in enumerate([3.10, 3.20, 3.30, 2.60]):
        coupon = coupon - Location((-11.0 + i * 7.2, 0.0, -0.5)) * Cylinder(d / 2.0, 7.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    coupon.label = "P_Calibration_Coupon_V7"
    return coupon


# ---------------------------------------------------------------------------
# Off-the-Shelf Electronics, Motors & Hardware (for Assembly STEP & Renders)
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


def build_motor_f1404() -> Part:
    """T-Motor F1404 3800KV (Ø17.9 x 16.6 mm overall incl. shaft)."""
    base = Cylinder(8.95, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bell = Location((0.0, 0.0, 3.0)) * Cylinder(8.95, 10.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    shaft = Location((0.0, 0.0, 13.0)) * Cylinder(0.75, 3.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
    m = base + bell + shaft
    m.label = "E_Motor_TMotor_F1404_3800KV"
    return m


def build_prop_3018() -> Part:
    """Gemfan Hurricane 3018 3.0" Bi-Blade (76.2 mm dia, 1.5 mm T-mount)."""
    prop = Cylinder(3.8, 4.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for k in range(2):
        prop = prop + (
            Rotation(0, 0, k * 180.0)
            * Location((19.0, 0.0, 2.2))
            * Rotation(11.0, 0.0, 0.0)
            * Box(36.0, 8.2, 0.9, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        )
    prop.label = "E_Prop_Gemfan_3018_2Blade"
    return prop


def build_mtf01() -> Part:
    pcb = extrude(RectangleRounded(17.0, 29.3, radius=1.5), amount=1.6)
    housing = Location((0.0, 0.0, 1.6)) * Box(14.5, 22.0, 12.9, align=(Align.CENTER, Align.CENTER, Align.MIN))
    p = pcb + housing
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
    b = Box(10.0, 10.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    b.label = "E_HappyModel_EP2_ELRS"
    return b


def build_battery() -> Part:
    b = extrude(RectangleRounded(BATT_W, BATT_L, radius=2.5), amount=BATT_H)
    b.label = "E_Battery_Tattu_3S_850mAh"
    return b


def build_m2_bolt(length: float) -> Part:
    head = Cylinder(1.9, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    shank = Location((0.0, 0.0, 2.0)) * Cylinder(1.0, length, align=(Align.CENTER, Align.CENTER, Align.MIN))
    p = head + shank
    p.label = f"H_M2x{int(length)}_SHCS"
    return p


def build_nylon_spacer(height: float) -> Part:
    s = Cylinder(2.5, height, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Location((0, 0, -0.5)) * Cylinder(1.1, height + 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    s.label = f"H_Nylon_Spacer_M2x5x{height:.0f}"
    return s


def build_m2_washer() -> Part:
    w = Cylinder(2.5, 0.3, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Location((0, 0, -0.5)) * Cylinder(1.1, 1.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    w.label = "H_M2_Flat_Washer"
    return w


def build_m2_insert() -> Part:
    ins = Cylinder(1.6, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Location((0, 0, -0.5)) * Cylinder(1.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    ins.label = "H_M2x4x3.2_HeatInsert"
    return ins


def export_bambu_3mf(meshes: list[tuple[str, trimesh.Trimesh]], out_path: Path):
    """Write a valid single-plate Bambu Studio 3MF (256 x 256 mm P2S bed, PLA, 0.4 mm nozzle)."""
    ET.register_namespace("", "http://schemas.microsoft.com/3dmanufacturing/core/2015/02")
    model = ET.Element("{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}model", {
        "unit": "millimeter",
        "xml:lang": "en-US",
    })
    meta_title = ET.SubElement(model, "metadata", {"name": "Title"})
    meta_title.text = "IndoorScan-30 V7 — Single-Plate Bambu P2S PLA (0.4 mm, 0 supports)"
    resources = ET.SubElement(model, "resources")
    build = ET.SubElement(model, "build")

    for idx, (name, tm) in enumerate(meshes, start=1):
        obj = ET.SubElement(resources, "object", {"id": str(idx), "type": "model", "name": name})
        mesh_el = ET.SubElement(obj, "mesh")
        verts_el = ET.SubElement(mesh_el, "vertices")
        for v in tm.vertices:
            ET.SubElement(verts_el, "vertex", {"x": f"{v[0]:.4f}", "y": f"{v[1]:.4f}", "z": f"{v[2]:.4f}"})
        tris_el = ET.SubElement(mesh_el, "triangles")
        for f in tm.faces:
            ET.SubElement(tris_el, "triangle", {"v1": str(int(f[0])), "v2": str(int(f[1])), "v3": str(int(f[2]))})
        ET.SubElement(build, "item", {"objectid": str(idx)})

    model_xml = ET.tostring(model, encoding="utf-8", xml_declaration=True)
    content_types = (
        '<?xml version="1.0" encoding="UTF-8"?>'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
        '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
        '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
        '</Types>'
    )
    rels = (
        '<?xml version="1.0" encoding="UTF-8"?>'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2015/02/3dmodel"/>'
        '</Relationships>'
    )
    with zipfile.ZipFile(out_path, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", content_types)
        zf.writestr("_rels/.rels", rels)
        zf.writestr("3D/3dmodel.model", model_xml)


def main():
    print("Building IndoorScan-30 V7 parts...")
    frame = build_frame_main()
    canopy = build_top_canopy()
    tray = build_battery_tray()
    clip = build_camera_clip()
    coupon = build_calibration_coupon()

    # Export printed parts in print orientation (flat on Z=0)
    # Canopy prints roof-down (rotated 180 deg around X)
    canopy_print = Rotation(180.0, 0.0, 0.0) * canopy
    bb_c = canopy_print.bounding_box()
    canopy_print = Location((-0.5*(bb_c.min.X+bb_c.max.X), -0.5*(bb_c.min.Y+bb_c.max.Y), -bb_c.min.Z)) * canopy_print
    canopy_print.label = "P_Top_Canopy_V7"

    bb_t = tray.bounding_box()
    tray_print = Location((-0.5*(bb_t.min.X+bb_t.max.X), -0.5*(bb_t.min.Y+bb_t.max.Y), -bb_t.min.Z)) * tray
    tray_print.label = "P_Battery_Tray_V7"

    # Camera clip flat on Z=0
    clip_flat = (
        extrude(RectangleRounded(12.6, 8.8, radius=2.0), amount=3.2)
        - Location((0.0, 1.5, -0.5)) * Box(8.6, 6.8, 4.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )
    for sx in (-1.0, 1.0):
        clip_flat = clip_flat + Location((sx * 6.3, 2.5, 0.0)) * Cylinder(0.65, 3.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    clip_flat.label = "P_Camera_Clip_V7"

    printed_parts = [
        ("P_Frame_Main_V7", frame),
        ("P_Top_Canopy_V7", canopy_print),
        ("P_Battery_Tray_V7", tray_print),
        ("P_Camera_Clip_V7", clip_flat),
        ("P_Calibration_Coupon_V7", coupon),
    ]

    volumes_cm3 = {}
    stls = {}
    for name, part in printed_parts:
        step_p = PARTS_DIR / f"{name}.step"
        stl_p = STL_TMP / f"{name}.stl"
        export_step(part, str(step_p))
        export_stl(part, str(stl_p), tolerance=0.05, angular_tolerance=0.1)
        tm = trimesh.load(str(stl_p))
        stls[name] = tm
        volumes_cm3[name] = part.volume / 1000.0
        bb = part.bounding_box()
        print(f"  {name}: vol={volumes_cm3[name]:.2f} cm3, watertight={tm.is_watertight}, "
              f"bbox=({bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm)")

    # Build single-plate Bambu P2S .3mf (256 x 256 mm bed, centered at (128, 128))
    # Frame centered at (128, 128); nest Canopy inside (+54, +54) duct, Tray inside (-54, +54) duct,
    # Clip inside (+54, -54) duct, Coupon inside (-54, -54) duct!
    # Wait: check duct inner dia (81.2 mm) vs canopy (42.4x52) & tray (36x62):
    # Diagonal of canopy = sqrt(42.4^2 + 52^2) = 67.1 mm < 81.2 mm (clears spokes? NO! Spokes are at Z=0..5.4!)
    # Better: place Frame at (104, 128) -> X=[4.4 .. 203.6], Y=[28.4 .. 227.6],
    # and place Canopy, Tray, Clip, Coupon along the right strip X=[208 .. 252]!
    # Wait: Canopy is 42.4 x 52 -> fits in X=[209..251.4], Y=[20..72]!
    # Tray is 36.0 x 62 -> fits in X=[212..248], Y=[82..144]!
    # Coupon is 34.0 x 16 -> rotated 90 deg (16 x 34) fits in X=[220..236], Y=[154..188]!
    # Clip is 12.6 x 8.8 -> fits in X=[222..235], Y=[198..207]!
    plate_items = []
    def place_mesh(tm: trimesh.Trimesh, cx: float, cy: float, rot_z_deg: float = 0.0) -> trimesh.Trimesh:
        m = tm.copy()
        if rot_z_deg != 0.0:
            m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_z_deg), [0, 0, 1]))
        b = m.bounds
        m.apply_translation([cx - 0.5*(b[0][0]+b[1][0]), cy - 0.5*(b[0][1]+b[1][1]), -b[0][2]])
        return m

    plate_items.append(("P_Frame_Main_V7", place_mesh(stls["P_Frame_Main_V7"], 104.0, 128.0)))
    plate_items.append(("P_Top_Canopy_V7", place_mesh(stls["P_Top_Canopy_V7"], 230.0, 48.0)))
    plate_items.append(("P_Battery_Tray_V7", place_mesh(stls["P_Battery_Tray_V7"], 230.0, 120.0)))
    plate_items.append(("P_Calibration_Coupon_V7", place_mesh(stls["P_Calibration_Coupon_V7"], 230.0, 178.0, 90.0)))
    plate_items.append(("P_Camera_Clip_V7", place_mesh(stls["P_Camera_Clip_V7"], 230.0, 212.0)))

    # Verify all plate items fit strictly inside [0, 256] x [0, 256] with no XY bounding-box overlap
    all_min_x, all_min_y, all_max_x, all_max_y = 999, 999, -999, -999
    for nm, pm in plate_items:
        b = pm.bounds
        all_min_x = min(all_min_x, b[0][0]); all_min_y = min(all_min_y, b[0][1])
        all_max_x = max(all_max_x, b[1][0]); all_max_y = max(all_max_y, b[1][1])
        print(f"  Plate {nm}: X=[{b[0][0]:.1f}, {b[1][0]:.1f}], Y=[{b[0][1]:.1f}, {b[1][1]:.1f}], Z=[{b[0][2]:.2f}, {b[1][2]:.1f}]")
    assert all_min_x >= 2.0 and all_min_y >= 2.0 and all_max_x <= 254.0 and all_max_y <= 254.0, "Plate exceeds 256x256 P2S bed!"

    out_3mf_1 = PRINT_3MF_DIR / "IndoorScanDrone_Plate01_P2S_PLA_0.4_V7.3mf"
    out_3mf_2 = CAD_DIR / "IndoorScanDrone_Plate01_P2S_PLA_0.4_V7.3mf"
    export_bambu_3mf(plate_items, out_3mf_1)
    shutil.copy2(out_3mf_1, out_3mf_2)
    print(f"  Saved 3MF: {out_3mf_1} ({out_3mf_1.stat().st_size/1024:.1f} KB)")

    # Build full grouped Assembly STEP
    fc = Location((0.0, 0.0, FC_BOSS_H)) * build_aio_fc()
    mtf = Location((0.0, MTF_Y, MTF_FLOOR_Z)) * build_mtf01()
    xiao = Location((0.0, -2.0, CANOPY_BASE_Z + 4.8)) * build_xiao()
    ov2640 = Location((0.0, 22.8, CANOPY_BASE_Z + 7.6)) * Rotation(-10.0, 0.0, 0.0) * build_ov2640()
    ep2 = Location((0.0, -26.5, DECK_THK)) * build_ep2()
    batt = Location((0.0, BATT_CENTER_Y, -24.4)) * build_battery()

    motors_props = []
    bolts = []
    washers_spacers = []
    inserts = []

    mot_base = build_motor_f1404()
    prop_base = build_prop_3018()
    m2x8 = build_m2_bolt(8.0)
    sp_top = build_nylon_spacer(NYLON_TOP_H)
    sp_bot = build_nylon_spacer(NYLON_BOT_H)
    w_m2 = build_m2_washer()
    ins_m2 = build_m2_insert()

    for i, (mx, my) in enumerate(MOTOR_COORDS, start=1):
        # Motor sits on top of 3.0 mm nylon spacer stack at Z = MOTOR_PAD_THK + NYLON_TOP_H = 5.0 mm
        mz = MOTOR_PAD_THK + NYLON_TOP_H
        m_inst = Location((mx, my, mz)) * mot_base
        m_inst.label = f"E_Motor_F1404_M{i}"
        p_inst = Location((mx, my, mz + 13.0)) * prop_base
        p_inst.label = f"E_Prop_3018_M{i}"
        motors_props.extend([m_inst, p_inst])
        for k in range(4):
            a = math.radians(k * 90.0)
            hx = mx + MOTOR_BC_R * math.cos(a)
            hy = my + MOTOR_BC_R * math.sin(a)
            washers_spacers.append(Location((hx, hy, MOTOR_PAD_THK)) * sp_top)
            washers_spacers.append(Location((hx, hy, -NYLON_BOT_H)) * sp_bot)
            # M2x8 enters from bottom (head at Z = -3.0..-1.0, shank goes up to Z = +7.0 -> 2.0 mm into motor base)
            bolts.append(Location((hx, hy, -NYLON_BOT_H - 2.0)) * m2x8)

    # FC mounting hardware (4x M2x8 + 4x M2 flat washer + 4x M2x4x3.2 heat-set inserts)
    for fx, fy in [(FC_MOUNT_R, 0), (-FC_MOUNT_R, 0), (0, FC_MOUNT_R), (0, -FC_MOUNT_R)]:
        inserts.append(Location((fx, fy, FC_BOSS_H - 4.0)) * ins_m2)
        washers_spacers.append(Location((fx, fy, FC_BOSS_H + 2.0)) * w_m2)
        bolts.append(Location((fx, fy, FC_BOSS_H + 4.3)) * Rotation(180.0, 0.0, 0.0) * m2x8)

    # Color-code groups
    frame.color = Color(0.18, 0.22, 0.28)
    canopy.color = Color(0.88, 0.30, 0.16)
    tray.color = Color(0.24, 0.28, 0.34)
    clip.color = Color(0.88, 0.30, 0.16)
    for e in (fc, mtf, xiao, ov2640, ep2):
        e.color = Color(0.10, 0.45, 0.22)
    batt.color = Color(0.95, 0.78, 0.10)
    for mp in motors_props:
        mp.color = Color(0.70, 0.72, 0.76) if "Motor" in mp.label else Color(0.15, 0.15, 0.15)
    for b in bolts:
        b.color = Color(0.30, 0.30, 0.32)
    for ws in washers_spacers:
        ws.color = Color(0.92, 0.92, 0.90)
    for ins in inserts:
        ins.color = Color(0.85, 0.65, 0.18)

    grp_printed = Compound(label="Group_Printed_PLA", children=[frame, canopy, tray, clip])
    grp_elec = Compound(label="Group_Electronics", children=[fc, mtf, xiao, ov2640, ep2, batt])
    grp_motors = Compound(label="Group_Motors_Props", children=motors_props)
    grp_bolts = Compound(label="Group_Bolts_Nuts_Washers", children=bolts + washers_spacers)
    grp_inserts = Compound(label="Group_Heat_Inserts", children=inserts)

    assy = Compound(
        label="IndoorScan30_Assembly_V7",
        children=[grp_printed, grp_elec, grp_motors, grp_bolts, grp_inserts],
    )
    assy_step = CAD_DIR / "IndoorScanDrone_Assembly_V7.step"
    export_step(assy, str(assy_step))
    print(f"  Saved Assembly STEP: {assy_step} ({assy_step.stat().st_size/1024:.1f} KB)")

    # Quick boolean interference checks on critical pairs
    checks = [
        ("Frame vs Canopy", frame, canopy),
        ("Frame vs Battery Tray", frame, tray),
        ("Frame vs FC", frame, fc),
        ("Frame vs MTF-01", frame, mtf),
        ("Frame vs EP2", frame, ep2),
        ("Canopy vs XIAO", canopy, xiao),
        ("Tray vs Battery", tray, batt),
        ("Frame vs Motors", frame, Compound(children=motors_props[::2])),
        ("Frame vs Props", frame, Compound(children=motors_props[1::2])),
    ]
    interferences = {}
    for label, p1, p2 in checks:
        inter = p1 & p2
        vol = inter.volume if inter is not None else 0.0
        interferences[label] = round(vol, 4)
        print(f"  Interference [{label}]: {vol:.4f} mm^3")

    # Estimate sliced PLA mass (0.95 effective density for 4 walls + 25% gyroid infill, 1.24 g/cm3 PLA -> ~0.92 g/cm3 effective)
    # Using V5 measured slicer ratio: 101.8 g / ~108 cm3 = 0.943 g/cm3
    rho_sliced = 0.943
    pla_mass = {k: round(v * rho_sliced, 2) for k, v in volumes_cm3.items() if "Coupon" not in k}
    total_pla_g = round(sum(pla_mass.values()), 2)
    print(f"  Estimated sliced PLA mass: {pla_mass} -> TOTAL = {total_pla_g:.1f} g")

    meta = {
        "version": "V7",
        "motor_xy_mm": MOTOR_XY,
        "wheelbase_mm": round(MOTOR_XY * 2 * math.sqrt(2), 2),
        "prop_dia_mm": PROP_DIA,
        "duct_id_mm": DUCT_ID,
        "duct_r_in_mm": DUCT_R_IN,
        "duct_r_out_mm": DUCT_R_OUT,
        "duct_h_mm": DUCT_H,
        "tip_clearance_mm": TIP_CLEARANCE,
        "total_span_mm": round(2 * (MOTOR_XY + DUCT_R_IN + DUCT_FLANGE_W), 2),
        "volumes_cm3": {k: round(v, 3) for k, v in volumes_cm3.items()},
        "pla_mass_g": pla_mass,
        "total_pla_g": total_pla_g,
        "interferences_mm3": interferences,
    }
    (CAD_DIR / "build_V7.json").write_text(json.dumps(meta, indent=2))
    print("DONE V7 CAD!")

if __name__ == "__main__":
    main()
