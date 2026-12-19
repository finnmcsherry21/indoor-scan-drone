#!/usr/bin/env python3
"""Generate clean, high-resolution electronics wiring schematic (SVG + PNG)."""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle, FancyArrowPatch

DOCS = Path("/workspace/indoor-scan-drone/docs")
DOCS.mkdir(exist_ok=True)

def box(ax, x, y, w, h, title, subtitle="", fc="#F8FAFC", ec="#1E293B", title_col="#0F172A", lw=1.8):
    p = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.3,rounding_size=1.2", facecolor=fc, edgecolor=ec, linewidth=lw, zorder=3)
    ax.add_patch(p)
    ax.text(x + w / 2, y + h - 2.3, title, ha="center", va="top", fontsize=10.5, fontweight="bold", color=title_col, zorder=4)
    if subtitle:
        ax.text(x + w / 2, y + h - 5.2, subtitle, ha="center", va="top", fontsize=7.8, color="#475467", zorder=4)

def wire(ax, pts, color, lw=2.2, ls="-", label=None, lpos=None, lcol=None):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    ax.plot(xs, ys, color=color, linewidth=lw, linestyle=ls, solid_capstyle="round", solid_joinstyle="round", zorder=2)
    if label and lpos:
        ax.text(lpos[0], lpos[1], label, fontsize=7.6, fontweight="bold", color=lcol or color,
                ha="center", va="center",
                bbox=dict(boxstyle="round,pad=0.18", facecolor="#FFFFFF", edgecolor="none", alpha=0.92), zorder=5)

def motor_node(ax, cx, cy, name, spin, corner):
    c = Circle((cx, cy), 6.2, facecolor="#F1F5F9", edgecolor="#334155", linewidth=1.8, zorder=3)
    ax.add_patch(c)
    ax.text(cx, cy + 2.3, name, ha="center", va="center", fontsize=9.2, fontweight="bold", color="#0F172A", zorder=4)
    ax.text(cx, cy - 0.5, corner, ha="center", va="center", fontsize=7.2, color="#475467", zorder=4)
    scol = "#0284C7" if spin == "CW" else "#EA580C"
    arrow = "↻ CW" if spin == "CW" else "↺ CCW"
    ax.text(cx, cy - 3.3, arrow, ha="center", va="center", fontsize=8.0, fontweight="bold", color=scol, zorder=4)

fig, ax = plt.subplots(figsize=(15, 9.2), dpi=180, facecolor="#FFFFFF")
ax.set_xlim(0, 150)
ax.set_ylim(0, 92)
ax.axis("off")

# Title
ax.text(3, 89, "IndoorScan-25 — Electronics & Wiring Schematic", fontsize=16, fontweight="bold", color="#0F172A")
ax.text(3, 85.8, "2S 7.6V LiHV (XT30)  →  BetaFPV F4 20A ELRS AIO FC/ESC  ↔  Seeed XIAO ESP32S3 Sense (UART MSP + 5V)  ↔  Adafruit VL53L1X ToF (I2C)",
        fontsize=9.2, color="#475467")

# 1. Battery block (Bottom-Left)
box(ax, 4, 14, 24, 18, "2S 650mAh LiHV", "7.6V nom (8.7V max)\nXT30 Connector", fc="#FEF2F2", ec="#DC2626", title_col="#991B1B")
ax.text(27.2, 22.8, "VBAT (+)", ha="right", va="center", fontsize=7.8, fontweight="bold", color="#DC2626", zorder=4)
ax.text(27.2, 17.2, "GND (-)", ha="right", va="center", fontsize=7.8, fontweight="bold", color="#1E293B", zorder=4)

# 2. AIO FC / 4-in-1 ESC / ELRS RX block (Center)
box(ax, 42, 24, 42, 42, "BetaFPV F4 20A V1 AIO", "F411 FC + 20A 4-in-1 ESC + ELRS 2.4G\n26×26 mm | 5V 3A + 9V 2A BEC | SH1.0 USB", fc="#ECFDF5", ec="#059669", title_col="#065F46", lw=2.2)

# FC left-side pins
fc_left = [
    (60, "M4 (FL)", "#334155"),
    (52, "M3 (RL)", "#334155"),
    (36, "VBAT (+)", "#DC2626"),
    (29, "GND (-)", "#1E293B"),
]
for y, txt, col in fc_left:
    ax.text(43.2, y, txt, ha="left", va="center", fontsize=7.8, fontweight="bold", color=col, zorder=4)

# FC right-side pins
fc_right = [
    (60, "M1 (RR)", "#334155"),
    (53, "M2 (FR)", "#334155"),
    (44, "5V (3A BEC)", "#DC2626"),
    (39, "GND", "#1E293B"),
    (34, "TX1 (MSP)", "#2563EB"),
    (29, "RX1 (MSP)", "#7C3AED"),
]
for y, txt, col in fc_right:
    ax.text(82.8, y, txt, ha="right", va="center", fontsize=7.8, fontweight="bold", color=col, zorder=4)

# ELRS Antenna note inside FC
ax.text(63, 27.5, "Built-in 2.4 GHz ELRS RX (UART3)\n↔ RadioMaster Pocket (AUX2 = Scan Trigger)",
        ha="center", va="center", fontsize=7.6, color="#065F46",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#D1FAE5", edgecolor="#34D399", lw=0.8), zorder=4)

# 3. 4 Motors (Props-Out Betaflight Quad-X numbering: M1=RR CCW, M2=FR CW, M3=RL CW, M4=FL CCW)
# Standard Betaflight Quad-X Props-In: M1(RR)=CW, M2(FR)=CCW, M3(RL)=CCW, M4(FL)=CW
motor_node(ax, 15, 73, "Motor 4", "CW",  "Front-Left (FL)")
motor_node(ax, 15, 51, "Motor 3", "CCW", "Rear-Left (RL)")
motor_node(ax, 96, 73, "Motor 2", "CCW", "Front-Right (FR)")
motor_node(ax, 96, 56, "Motor 1", "CW",  "Rear-Right (RR)")

# Update FC motor pad labels cleanly via clean motor wires (3-phase bundled lines)
wire(ax, [(21.2, 73), (35, 73), (35, 60), (42, 60)], "#475569", lw=2.4, label="3-Phase (M4)", lpos=(29.5, 73), lcol="#334155")
wire(ax, [(21.2, 51), (42, 51)], "#475569", lw=2.4, label="3-Phase (M3)", lpos=(31.5, 51), lcol="#334155")
wire(ax, [(84, 53), (88, 53), (88, 73), (89.8, 73)], "#475569", lw=2.4, label="3-Phase (M2)", lpos=(88, 66), lcol="#334155")
wire(ax, [(84, 60), (86, 60), (86, 56), (89.8, 56)], "#475569", lw=2.4)
ax.text(56, 77.5, "T-Motor M1103 8000KV (×4): JST-1.25 plugs or direct solder pads; reverse spin in BLHeli/ESC Configurator", ha="center", va="center", fontsize=8.0, color="#475467", bbox=dict(boxstyle="round,pad=0.35", facecolor="#F8FAFC", edgecolor="#CBD5E1", lw=0.8))

# Battery to FC heavy power wires (16 AWG XT30)
wire(ax, [(28, 22.8), (34, 22.8), (34, 36), (42, 36)], "#DC2626", lw=3.6, label="VBAT 7.6V (16AWG)", lpos=(34, 39.5), lcol="#DC2626")
wire(ax, [(28, 17.2), (31, 17.2), (31, 29), (42, 29)], "#1E293B", lw=3.6, label="GND (16AWG)", lpos=(34.5, 25.5), lcol="#1E293B")

# 4. XIAO ESP32S3 Sense (Right-Center)
box(ax, 108, 20, 38, 30, "Seeed XIAO ESP32S3 Sense", "240 MHz ESP32-S3 | 8MB PSRAM\nOV2640 Camera + microSD + Wi-Fi", fc="#EFF6FF", ec="#2563EB", title_col="#1E3A8A", lw=2.0)

xiao_left = [
    (44, "5V (VBUS)", "#DC2626"),
    (39, "GND", "#1E293B"),
    (34, "D7 / RX (GPIO44)", "#2563EB"),
    (29, "D6 / TX (GPIO43)", "#7C3AED"),
]
for y, txt, col in xiao_left:
    ax.text(109.2, y, txt, ha="left", va="center", fontsize=7.6, fontweight="bold", color=col, zorder=4)

# XIAO bottom I2C pins
ax.text(114, 21.5, "3V3", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#DC2626", zorder=4)
ax.text(122, 21.5, "GND", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#1E293B", zorder=4)
ax.text(130, 21.5, "D4/SDA\n(GPIO5)", ha="center", va="bottom", fontsize=7.2, fontweight="bold", color="#0D9488", zorder=4)
ax.text(140, 21.5, "D5/SCL\n(GPIO6)", ha="center", va="bottom", fontsize=7.2, fontweight="bold", color="#D97706", zorder=4)

# FC -> XIAO 4-wire harness (28 AWG)
wire(ax, [(84, 44), (108, 44)], "#DC2626", lw=2.2, label="5V (28AWG)", lpos=(96, 44), lcol="#DC2626")
wire(ax, [(84, 39), (108, 39)], "#1E293B", lw=2.2, label="GND", lpos=(96, 39), lcol="#1E293B")
wire(ax, [(84, 34), (108, 34)], "#2563EB", lw=2.0, label="FC TX1 → XIAO RX (115200 MSP)", lpos=(96, 34), lcol="#2563EB")
wire(ax, [(84, 29), (108, 29)], "#7C3AED", lw=2.0, label="FC RX1 ← XIAO TX", lpos=(96, 29), lcol="#7C3AED")

# 5. OV2640 Camera & microSD (Top-Right, connected to XIAO)
box(ax, 111, 59, 32, 14, "OV2640 2MP Camera + SD", "B2B Sense Shield (10° downward)\n32GB Class-10 microSD (SPI)", fc="#FFF7ED", ec="#EA580C", title_col="#9A3412")
wire(ax, [(127, 50), (127, 59)], "#EA580C", lw=2.8, ls="-", label="Sense B2B + FPC Ribbon", lpos=(127, 54.5), lcol="#9A3412")

# 6. Adafruit VL53L1X ToF Sensor (Bottom-Right)
box(ax, 108, 3, 38, 11, "Adafruit VL53L1X ToF", "I2C 0x29 | 30–4000 mm | Nadir\nMetric Scale Recovery", fc="#F5F3FF", ec="#7C3AED", title_col="#4C1D95")
wire(ax, [(114, 20), (114, 14)], "#DC2626", lw=1.8, label="3V3", lpos=(114, 17), lcol="#DC2626")
wire(ax, [(122, 20), (122, 14)], "#1E293B", lw=1.8, label="GND", lpos=(122, 17), lcol="#1E293B")
wire(ax, [(130, 20), (130, 14)], "#0D9488", lw=1.8, label="SDA", lpos=(130, 17), lcol="#0D9488")
wire(ax, [(140, 20), (140, 14)], "#D97706", lw=1.8, label="SCL", lpos=(140, 17), lcol="#D97706")

# 7. Notes box (Bottom-Center)
note_box = FancyBboxPatch((33, 2.5), 72, 15.5, boxstyle="round,pad=0.3,rounding_size=1.0", facecolor="#F8FAFC", edgecolor="#CBD5E1", linewidth=1.1, zorder=3)
ax.add_patch(note_box)
ax.text(34.5, 16.6, "CRITICAL WIRING & SAFETY NOTES", fontsize=8.4, fontweight="bold", color="#0F172A", zorder=4)
ax.text(34.5, 14.2,
    "1. Logic levels: Both BetaFPV F411 UART1 and XIAO ESP32S3 are 3.3V logic (direct TX↔RX connection, no level shifter).\n"
    "2. Power: NEVER plug USB into XIAO while 2S LiHV is connected to FC unless a Schottky diode is added — unplug battery to flash!\n"
    "3. Betaflight UART1: Enable MSP @ 115200 baud (Ports tab) so XIAO polls RC AUX2 channel + attitude (roll/pitch/yaw) at 20 Hz.\n"
    "4. Prop direction: Standard Betaflight Props-In (M1 RR=CW, M2 FR=CCW, M3 RL=CCW, M4 FL=CW); verify with props REMOVED first.",
    fontsize=6.9, color="#334155", va="top", linespacing=1.45, zorder=4)

plt.subplots_adjust(left=0.01, right=0.99, top=0.98, bottom=0.01)
fig.savefig(DOCS / "electronics_schematic.svg")
fig.savefig(DOCS / "electronics_schematic.png", dpi=180)
plt.close(fig)
print("Saved electronics_schematic.svg and .png")
