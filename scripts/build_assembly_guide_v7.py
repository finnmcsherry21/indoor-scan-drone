#!/usr/bin/env python3
"""Build IKEA-style docs/ASSEMBLY_GUIDE_V7.pdf modeled on /workspace/micro6-rl-arm/docs/ASSEMBLY_GUIDE.pdf."""
import shutil
from pathlib import Path
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import letter
from reportlab.lib.utils import ImageReader
from reportlab.lib.colors import HexColor

REPO = Path("/workspace/indoor-scan-drone")
DOCS = REPO / "docs"
CAD = REPO / "CAD"
OUT = DOCS / "ASSEMBLY_GUIDE_V7.pdf"
PW, PH = letter  # 612 x 792 pt

DARK = HexColor("#0f172a")
MUTED = HexColor("#475569")
ACCENT = HexColor("#e05a2b")
LIGHT = HexColor("#f1f5f9")
WARN_BG = HexColor("#fef2f2")
WARN_BD = HexColor("#dc2626")
OK_BG = HexColor("#ecfdf5")
OK_BD = HexColor("#059669")

c = canvas.Canvas(str(OUT), pagesize=letter)
c.setTitle("IndoorScan-30 V7 — IKEA-Style Assembly Guide")
page = [0]

def txt(x, y, s, size=11, bold=False, align="l", col=DARK):
    c.setFont("Helvetica-Bold" if bold else "Helvetica", size)
    c.setFillColor(col)
    if align == "c": c.drawCentredString(x, y, s)
    elif align == "r": c.drawRightString(x, y, s)
    else: c.drawString(x, y, s)

def box_rect(x, y, w, h, fill=LIGHT, stroke=None, r=6):
    c.setFillColor(fill)
    if stroke:
        c.setStrokeColor(stroke); c.setLineWidth(1.2)
        c.roundRect(x, y, w, h, r, fill=1, stroke=1)
    else:
        c.roundRect(x, y, w, h, r, fill=1, stroke=0)

def fit_img(path, x, y, max_w, max_h):
    ir = ImageReader(str(path))
    iw, ih = ir.getSize()
    scale = min(max_w / iw, max_h / ih)
    w, h = iw * scale, ih * scale
    c.drawImage(ir, x + (max_w - w)/2, y + (max_h - h)/2, w, h, mask="auto")

def end_page():
    page[0] += 1
    if page[0] > 1:
        txt(PW/2, 24, f"IndoorScan-30 V7  |  Page {page[0]}", 9, False, "c", MUTED)
    c.showPage()

def step_header(num, title, subtitle):
    txt(40, PH - 82, str(num), 52, True, "l", ACCENT)
    txt(92, PH - 56, title, 20, True, "l", DARK)
    txt(92, PH - 76, subtitle, 10.5, False, "l", MUTED)
    c.setStrokeColor(HexColor("#cbd5e1")); c.setLineWidth(1)
    c.line(40, PH - 90, PW - 40, PH - 90)

def bullets(x, y, items, size=10, lead=16):
    for it in items:
        c.setFillColor(ACCENT); c.circle(x + 4, y + 3.5, 2.3, fill=1, stroke=0)
        txt(x + 14, y, it, size, False, "l", DARK)
        y -= lead
    return y

# ---- PAGE 1: COVER ----
box_rect(36, PH - 135, PW - 72, 95, fill=DARK, r=10)
txt(56, PH - 78, "INDOORSCAN-30  V7", 28, True, "l", HexColor("#ffffff"))
txt(56, PH - 104, "3.0-Inch Hover-Assisted Indoor 3D-Scanning Drone — Assembly Guide", 12, False, "l", HexColor("#cbd5e1"))
txt(PW - 56, PH - 78, "258 g AUW", 14, True, "r", ACCENT)
txt(PW - 56, PH - 102, "7.6 min hover", 11, False, "r", HexColor("#94a3b8"))

fit_img(CAD / "Assembly_V7.png", 44, 290, PW - 88, 345)

# Info strip: Time, Tools, Difficulty
box_rect(40, 195, 168, 78, fill=LIGHT)
txt(54, 253, "BUILD TIME", 9, True, "l", MUTED)
txt(54, 232, "~2.5 hours", 16, True, "l", DARK)
txt(54, 212, "Print: ~4.5 h (1 P2S plate)", 9, False, "l", MUTED)

box_rect(222, 195, 174, 78, fill=LIGHT)
txt(236, 253, "TOOLS NEEDED", 9, True, "l", MUTED)
txt(236, 234, "1.5 mm hex key (M2)", 9.5, False, "l", DARK)
txt(236, 219, "Soldering iron + M2 insert tip", 9.5, False, "l", DARK)
txt(236, 204, "Multimeter + Blue Loctite 242", 9.5, False, "l", DARK)

box_rect(410, 195, 162, 78, fill=LIGHT)
txt(424, 253, "PRINT SPEC", 9, True, "l", MUTED)
txt(424, 234, "Bambu P2S, 0.4 mm nozzle", 9.5, False, "l", DARK)
txt(424, 219, "PLA only (~103 g), 0 supports", 9.5, False, "l", DARK)
txt(424, 204, "Single 256 x 256 mm plate", 9.5, False, "l", DARK)

# Safety warning box
box_rect(40, 62, PW - 80, 115, fill=WARN_BG, stroke=WARN_BD)
txt(56, 155, "CRITICAL SAFETY & THERMAL RULES", 11, True, "l", WARN_BD)
bullets(56, 134, [
    "KEEP PROPELLERS OFF during all bench wiring, flashing, sensor checks, and motor direction tests.",
    "NEVER mount F1404 motors directly onto PLA: always use the 3+1 Nylon 6/6 thermal-isolation washer stack.",
    "Never enable RTL indoors: all ArduPilot failsafes MUST stay set to LAND (FS_THR_ENABLE=3).",
    "Never leave the XIAO ESP32S3 streaming Wi-Fi inside the closed canopy on the bench.",
], size=9.5, lead=16)
end_page()

# ---- PAGE 2: PARTS & HARDWARE OVERVIEW ----
txt(40, PH - 60, "Parts & Hardware Overview", 22, True, "l", DARK)
txt(40, PH - 80, "Check every printed part, off-the-shelf module, and fastener before starting.", 10, False, "l", MUTED)

fit_img(CAD / "Assembly_Exploded_V7.png", 40, 390, PW - 80, 300)

parts_rows = [
    ("5x", "Printed PLA Parts (1 P2S Plate)", "Frame, Roof-down Canopy, Battery Tray, Camera Clip, Fit Coupon"),
    ("4x", "T-Motor F1404 3800KV", "3.0 in brushless motors (9x9 mm M2 mount, 1.5 mm T-mount)"),
    ("4x", "Gemfan Hurricane 3018-2 Props", "2 CW + 2 CCW (76.2 mm bi-blade, 1.5 mm T-mount; 4 spares in 8-pk)"),
    ("1x", "SpeedyBee F405 40A Bluejay AIO", "25.5x25.5 mm diamond FC + 40A 4-in-1 ESC + 5V 2A BEC"),
    ("1x", "MicoAir MTF-01 Flow + 8m LiDAR", "Downward hover-hold sensor (UART3, SH1.0-4P harness)"),
    ("1x", "Seeed XIAO ESP32S3 Sense + 32GB SD", "OV2640 camera + MAVLink pose logger (UART5)"),
    ("1x", "HappyModel EP2 TCXO ELRS RX", "2.4 GHz CRSF receiver (UART6, ceramic tower antenna)"),
    ("2x", "Tattu R-Line V5 3S 850mAh (XT30)", "58 x 30 x 22 mm, 76 g (~7.6 min hover per pack)"),
    ("20x", "M2x8 SHCS + 4x M2 Washers (HAVE)", "16x motors (with Nylon stack) + 4x SpeedyBee FC"),
    ("64x", "uxcell M2x5x1 mm Nylon Washers", "4 per motor screw: 3 above PLA (3.0 mm) + 1 below PLA (1.0 mm)"),
    ("4x", "M2x4x3.2 Brass Heat-Set Inserts (HAVE)", "SpeedyBee FC bosses ONLY (7.0 mm blind bores)"),
]

y = 365
for qty, name, desc in parts_rows:
    box_rect(40, y - 4, 38, 20, fill=ACCENT, r=4)
    txt(59, y + 2, qty, 9.5, True, "c", HexColor("#ffffff"))
    txt(88, y + 3, name, 9.5, True, "l", DARK)
    txt(290, y + 3, desc, 8.8, False, "l", MUTED)
    y -= 26
end_page()

# ---- PAGE 3: STEPS 1 & 2 ----
step_header(1, "Print & Fit-Check Coupon, Then Press 4x FC Inserts", "Verify XY hole compensation on P_Calibration_Coupon_V7 before assembling.")
y = bullets(44, PH - 115, [
    "Slice CAD/Print_3MF/IndoorScanDrone_Plate01_P2S_PLA_0.4_V7.3mf on Bambu P2S (PLA Basic, 0.4 mm nozzle, 0 supports).",
    "Test-fit one M2x4x3.2 brass insert into the coupon's 3.1 / 3.2 / 3.3 mm holes and check M2x8 air-gap clearance in the 2.6 mm hole.",
    "Set Q-Ming soldering iron with M2 heat-set tip to 225 C. Press 4x M2x4x3.2 brass inserts flush into the 4 diamond FC bosses (Z = 8.0 mm).",
    "Confirm the 7.0 mm blind bore is clear so the M2x8 FC screws never bottom out (+0.85 mm worst-case clearance).",
], size=10, lead=18)

# Step 2: Thermal-isolation motor mount (with crisp vector cross-section diagram!)
c.setStrokeColor(HexColor("#cbd5e1")); c.line(40, PH - 235, PW - 40, PH - 235)
txt(40, PH - 295, "2", 52, True, "l", ACCENT)
txt(92, PH - 268, "Install 4x F1404 Motors with Nylon Thermal Isolation", 16, True, "l", DARK)
txt(92, PH - 288, "Stack per M2x8 screw (repeat x16): 1 mm Nylon below + 2.0 mm PLA + 3 mm Nylon above -> 2.0 mm into motor.", 9.5, False, "l", MUTED)

# Draw clear cross-section diagram of the Nylon thermal-isolation stack
dx, dy = 110, 195
box_rect(dx - 20, dy - 35, 390, 235, fill=LIGHT, stroke=HexColor("#94a3b8"), r=8)
txt(dx + 175, dy + 182, "MOTOR THERMAL-ISOLATION STACK (CROSS-SECTION)", 10, True, "c", DARK)
# Motor base
box_rect(dx + 75, dy + 125, 190, 38, fill=HexColor("#94a3b8"), stroke=DARK, r=3)
txt(dx + 170, dy + 140, "T-Motor F1404 Al Base (2.0 mm thread eng.)", 9, True, "c", DARK)
# 3x Nylon spacers (3.0 mm air gap)
box_rect(dx + 135, dy + 90, 70, 35, fill=HexColor("#ffffff"), stroke=DARK, r=2)
txt(dx + 220, dy + 104, "3x 1.0 mm Nylon 6/6 Washers (3.0 mm air gap)", 8.5, True, "l", OK_BD)
# PLA pad with 2.6 mm air gap bore
box_rect(dx + 45, dy + 55, 108, 35, fill=HexColor("#334155"), stroke=DARK, r=2)
box_rect(dx + 187, dy + 55, 108, 35, fill=HexColor("#334155"), stroke=DARK, r=2)
txt(dx + 55, dy + 68, "2.0 mm PLA Pad", 8.5, True, "l", HexColor("#ffffff"))
txt(dx + 205, dy + 68, "Ø2.60 mm Air-Gap Bore", 8.5, True, "l", HexColor("#ffffff"))
# 1x Bottom Nylon washer
box_rect(dx + 135, dy + 35, 70, 20, fill=HexColor("#ffffff"), stroke=DARK, r=2)
txt(dx + 220, dy + 41, "1x 1.0 mm Nylon Washer (insulates screw head)", 8.5, True, "l", OK_BD)
# M2x8 screw shank + head
box_rect(dx + 162, dy + 25, 16, 118, fill=HexColor("#475569"), stroke=DARK, r=1)
box_rect(dx + 148, dy + 8, 44, 18, fill=HexColor("#334155"), stroke=DARK, r=2)
txt(dx + 170, dy + 13, "M2x8", 8, True, "c", HexColor("#ffffff"))

bullets(44, 130, [
    "Apply a tiny drop of Blue Loctite 242 to each M2x8 thread tip; tighten gently to ~0.06 N*m (snug, do not crush washers).",
    "Route the three 24 AWG motor leads neatly along the underside of each arm toward the FC (trim to 120 mm).",
    "Double-check that no screw tip touches the F1404 stator windings by spinning each bell freely by hand.",
], size=9.5, lead=16)
end_page()

# ---- PAGE 4: STEP 3 (WIRING DIAGRAM) ----
step_header(3, "Solder Electronics & Mount Flight Controller", "Follow docs/wiring_to_mcu_V8.png pad-for-pad. Props MUST stay OFF.")
fit_img(DOCS / "wiring_to_mcu_V8.png", 36, 155, PW - 72, 520)
bullets(44, 128, [
    "Mount SpeedyBee F405 40A AIO with 4x M2x8 screws + 4x M2 flat washers (USB-C port facing rear -Y).",
    "Snap MicoAir MTF-01 into the front nose cradle (align 2 locating pins, lens clear through nadir window); solder UART3 (T3/R3/5V/G).",
    "Slide HappyModel EP2 ELRS RX into the rear cradle; solder UART6 (T6/R6/4V5/G). Solder XIAO ESP32S3 to UART5 (T5/R5/5V/G).",
    "Solder XT30 battery lead to VBAT+/GND and all 12 motor phase wires (M1-M4). Smoke-check with multimeter before plugging battery!",
], size=9.5, lead=16)
end_page()

# ---- PAGE 5: STEPS 4, 5, 6 & BRING-UP ----
step_header(4, "Snap Canopy, Camera, Battery Tray & Flash Firmware", "Toolless snap-fit final assembly + safe first-flight bring-up.")

y = bullets(44, PH - 115, [
    "STEP 4 — XIAO & Canopy: Slide XIAO ESP32S3 Sense (with 32 GB FAT32 microSD) onto internal canopy rails. Seat OV2640 camera in the 10 deg nose hood and snap P_Camera_Clip_V7 behind it. Align canopy over the 4 frame latches and press straight down until all 4 barbs click.",
    "STEP 5 — Battery Tray: Align P_Battery_Tray_V7 under the belly and press upward until all 4 snap latches lock. Thread the 15 mm Kevlar strap through the deck slots and strap the Tattu R-Line V5 3S 850 mAh pack securely.",
    "STEP 6 — Flash & Configure (PROPS OFF): Flash firmware/ardupilot/arducopter-4.6.3-indoorscan25.apj to SpeedyBee F405 AIO, load firmware/ardupilot/indoorscan30_v7_hover.param TWICE with a reboot between. Flash firmware/drone_scanner/drone_scanner.ino to XIAO ESP32S3.",
    "STEP 7 — Motor Direction & Props: Verify M1=CW, M2=CCW, M3=CCW, M4=CW at 6% throttle (props OFF). Install 4x Gemfan Hurricane 3018-2 (1.5 mm T-mount) matching spin. Apply optional 5 mm self-adhesive foam bumper strip around outer duct rims.",
], size=9.8, lead=36)

box_rect(40, 210, PW - 80, 175, fill=OK_BG, stroke=OK_BD, r=8)
txt(56, 362, "FIRST 60-SECOND HOVER VALIDATION CHECKLIST", 11, True, "l", OK_BD)
bullets(56, 340, [
    "1. Weigh complete drone on a kitchen scale (expect ~258 g AUW).",
    "2. Confirm CH5 switches Stabilize -> AltHold -> Loiter, and transmitter-off triggers LAND.",
    "3. Hover 0.5 m above a textured floor in AltHold, then switch to Loiter for 60 seconds.",
    "4. Land, disarm, and touch-check: F1404 bells (~42-48 C warm), PLA pads below Nylon spacers (~32-35 C cool).",
    "5. Verify ~90-100 mAh used in 60 s (~7.6 min at 80% DoD) and confirm JPEGs + poses_mavlink.csv on microSD.",
], size=9.5, lead=22)

fit_img(DOCS / "analysis_v7_summary.png", 44, 42, PW - 88, 155)
end_page()

c.save()
shutil.copy2(OUT, DOCS / "assembly_guide.pdf")
print(f"Saved IKEA-style Assembly Guide PDF: {OUT} ({OUT.stat().st_size/1024:.1f} KB)")
