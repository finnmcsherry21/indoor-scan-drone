#!/usr/bin/env python3
"""Generate clean Rev 3 Hover-Assisted ArduPilot electronics & wiring schematic (SVG + PNG)."""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle

DOCS = Path("/workspace/indoor-scan-drone/docs")
DOCS.mkdir(exist_ok=True)

def box(ax, x, y, w, h, title, subtitle="", fc="#F8FAFC", ec="#1E293B", title_col="#0F172A", lw=1.8):
    p = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.3,rounding_size=1.2", facecolor=fc, edgecolor=ec, linewidth=lw, zorder=3)
    ax.add_patch(p)
    ax.text(x + w / 2, y + h - 2.0, title, ha="center", va="top", fontsize=10.2, fontweight="bold", color=title_col, zorder=4)
    if subtitle:
        ax.text(x + w / 2, y + h - 4.8, subtitle, ha="center", va="top", fontsize=7.5, color="#475467", zorder=4)

def wire(ax, pts, color, lw=2.1, label=None, lpos=None, lcol=None):
    ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, linewidth=lw, solid_capstyle="round", solid_joinstyle="round", zorder=2)
    if label and lpos:
        ax.text(lpos[0], lpos[1], label, fontsize=7.3, fontweight="bold", color=lcol or color, ha="center", va="center",
                bbox=dict(boxstyle="round,pad=0.18", facecolor="#FFFFFF", edgecolor="none", alpha=0.92), zorder=5)

def motor_node(ax, cx, cy, name, spin, corner):
    c = Circle((cx, cy), 6.0, facecolor="#F1F5F9", edgecolor="#334155", linewidth=1.8, zorder=3)
    ax.add_patch(c)
    ax.text(cx, cy + 2.2, name, ha="center", va="center", fontsize=8.8, fontweight="bold", color="#0F172A", zorder=4)
    ax.text(cx, cy - 0.5, corner, ha="center", va="center", fontsize=7.0, color="#475467", zorder=4)
    scol = "#0284C7" if spin == "CW" else "#EA580C"
    ax.text(cx, cy - 3.2, "↻ CW" if spin == "CW" else "↺ CCW", ha="center", va="center", fontsize=7.8, fontweight="bold", color=scol, zorder=4)

fig, ax = plt.subplots(figsize=(15.5, 9.5), dpi=180, facecolor="#FFFFFF")
ax.set_xlim(0, 155)
ax.set_ylim(0, 95)
ax.axis("off")

# Title
ax.text(3, 92, "IndoorScan-25 (Rev 3) — Hover-Assisted ArduPilot Wiring Schematic", fontsize=15.5, fontweight="bold", color="#0F172A")
ax.text(3, 88.8, "3S 550mAh LiHV (XT30) → SpeedyBee F405 AIO 40A (ArduPilot) ↔ MicoAir MTF-01 (UART4) + HappyModel EP2 ELRS (UART6) + XIAO ESP32S3 (UART5 MAVLink v2)",
        fontsize=8.6, color="#475467")

# 1. Battery (Bottom-Left)
box(ax, 3, 18, 25, 17, "Tattu 3S 550mAh LiHV", "11.4V nom (13.05V max)\nXT30 | 67.6×15.8×21.3 mm", fc="#FEF2F2", ec="#DC2626", title_col="#991B1B")
ax.text(27.2, 26.5, "VBAT (+)", ha="right", va="center", fontsize=7.5, fontweight="bold", color="#DC2626", zorder=4)
ax.text(27.2, 21.0, "GND (-)", ha="right", va="center", fontsize=7.5, fontweight="bold", color="#1E293B", zorder=4)

# 2. SpeedyBee F405 AIO 40A (Center)
box(ax, 42, 22, 46, 50, "SpeedyBee F405 AIO 40A", "ArduPilot Target: SpeedyBeeF405AIO | 3–6S\n25.5×25.5 mm | 5V 2A BEC (+ext BEC) | USB-C", fc="#ECFDF5", ec="#059669", title_col="#065F46", lw=2.2)

# Left pads of FC
for y, txt, col in [
    (62, "M3 (FL)", "#334155"),
    (52, "M2 (RL)", "#334155"),
    (40, "VBAT (+)", "#DC2626"),
    (34, "GND (-)", "#1E293B"),
    (26, "UART6 (T6/R6/5V/G)", "#B91C1C"),
]:
    ax.text(43.2, y, txt, ha="left", va="center", fontsize=7.6, fontweight="bold", color=col, zorder=4)

# Right pads of FC
for y, txt, col in [
    (62, "M1 (FR)", "#334155"),
    (54, "M4 (RR)", "#334155"),
    (46, "5V / GND (UART5)", "#DC2626"),
    (41, "T5 / R5 (MAVLink2)", "#2563EB"),
    (31, "5V / GND (UART4)", "#DC2626"),
    (26, "T4 / R4 (MAVLink1)", "#7C3AED"),
]:
    ax.text(86.8, y, txt, ha="right", va="center", fontsize=7.6, fontweight="bold", color=col, zorder=4)

# 3. Motors — ARDUPILOT QUAD-X NUMBERING (M1=FR CCW, M2=RL CCW, M3=FL CW, M4=RR CW!)
motor_node(ax, 14, 75, "Motor 3", "CW",  "Front-Left (FL)")
motor_node(ax, 14, 52, "Motor 2", "CCW", "Rear-Left (RL)")
motor_node(ax, 100, 75, "Motor 1", "CCW", "Front-Right (FR)")
motor_node(ax, 100, 58, "Motor 4", "CW",  "Rear-Right (RR)")

wire(ax, [(20, 75), (34, 75), (34, 62), (42, 62)], "#475569", lw=2.3, label="3-Phase (M3)", lpos=(28, 75), lcol="#334155")
wire(ax, [(20, 52), (42, 52)], "#475569", lw=2.3, label="3-Phase (M2)", lpos=(31, 52), lcol="#334155")
wire(ax, [(88, 62), (91, 62), (91, 75), (94, 75)], "#475569", lw=2.3, label="M1", lpos=(91, 69), lcol="#334155")
wire(ax, [(88, 54), (92, 54), (92, 58), (94, 58)], "#475569", lw=2.3)

ax.text(57, 79.5, "ArduPilot Quad-X Motor Order: M1 FR (CCW), M2 RL (CCW), M3 FL (CW), M4 RR (CW) — T-Motor M1103 8000KV (3-wire solder pads)",
        ha="center", va="center", fontsize=7.8, color="#334155",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#F8FAFC", edgecolor="#CBD5E1", lw=0.8))

# Battery -> FC
wire(ax, [(28, 26.5), (33, 26.5), (33, 40), (42, 40)], "#DC2626", lw=3.5, label="VBAT 3S (16AWG)", lpos=(33, 43.2), lcol="#DC2626")
wire(ax, [(28, 21.0), (36, 21.0), (36, 34), (42, 34)], "#1E293B", lw=3.5, label="GND", lpos=(36, 30.8), lcol="#1E293B")

# 4. HappyModel EP2 ELRS RX (Bottom-Left below Battery)
box(ax, 3, 2.5, 28, 12.5, "HappyModel EP2 ELRS", "2.4 GHz TCXO Ceramic Ant\n5V | CRSF @ SERIAL6 (Default)", fc="#FEF2F2", ec="#B91C1C", title_col="#991B1B")
wire(ax, [(31, 9.0), (39, 9.0), (39, 26), (42, 26)], "#B91C1C", lw=2.1, label="5V/G + TX↔R6, RX↔T6", lpos=(38.5, 16.5), lcol="#B91C1C")

# 5. XIAO ESP32S3 Sense (Right-Upper)
box(ax, 114, 34, 38, 26, "Seeed XIAO ESP32S3 Sense", "240 MHz ESP32-S3 | 8MB PSRAM\nOV2640 + microSD + Wi-Fi AP", fc="#EFF6FF", ec="#2563EB", title_col="#1E3A8A", lw=2.0)
for y, txt, col in [
    (46, "5V / GND", "#DC2626"),
    (41, "D7(RX)/D6(TX) [GPIO44/43]", "#2563EB"),
]:
    ax.text(115.2, y, txt, ha="left", va="center", fontsize=7.3, fontweight="bold", color=col, zorder=4)

wire(ax, [(88, 46), (114, 46)], "#DC2626", lw=2.1, label="5V + GND (28AWG)", lpos=(101, 46), lcol="#DC2626")
wire(ax, [(88, 41), (114, 41)], "#2563EB", lw=2.1, label="T5→RX, R5←TX (MAVLink2)", lpos=(101, 41), lcol="#2563EB")

# 6. OV2640 Camera + SD (Top-Right)
box(ax, 117, 68, 32, 14, "OV2640 2MP Camera + SD", "Sense B2B Shield (10° down)\n32GB Class-10 microSD (GPIO21)", fc="#FFF7ED", ec="#EA580C", title_col="#9A3412")
wire(ax, [(133, 60), (133, 68)], "#EA580C", lw=2.6, label="Sense B2B + FPC", lpos=(133, 64), lcol="#9A3412")

# 7. MicoAir MTF-01 Optical Flow + 8m LiDAR (Bottom-Right)
box(ax, 114, 15, 38, 15, "MicoAir MTF-01 Flow + LiDAR", "PMW3901 (42° FoV) + 8m ToF\nNadir | Connector FORWARD (+Y)", fc="#F5F3FF", ec="#7C3AED", title_col="#4C1D95", lw=2.0)
wire(ax, [(88, 31), (102, 31), (102, 24.5), (114, 24.5)], "#DC2626", lw=2.0, label="5V + GND", lpos=(102, 33.2), lcol="#DC2626")
wire(ax, [(88, 26), (98, 26), (98, 20.0), (114, 20.0)], "#7C3AED", lw=2.0, label="T4→RX, R4←TX (Mav_APM)", lpos=(101, 18.0), lcol="#7C3AED")

# 8. Critical Notes Box (Bottom-Center)
note_box = FancyBboxPatch((42, 2.5), 110, 10.5, boxstyle="round,pad=0.3,rounding_size=1.0", facecolor="#F8FAFC", edgecolor="#CBD5E1", linewidth=1.1, zorder=3)
ax.add_patch(note_box)
ax.text(43.5, 11.7, "CRITICAL REV 3 ARDUPILOT WIRING & SAFETY NOTES", fontsize=8.3, fontweight="bold", color="#0F172A", zorder=4)
ax.text(43.5, 9.6,
    "1. Zero UART Conflicts (SpeedyBeeF405AIO hwdef): SERIAL6 (UART6)=ELRS CRSF | SERIAL4 (UART4)=MTF-01 Flow+LiDAR | SERIAL5 (UART5)=XIAO MAVLink v2 | UART3=Free.\n"
    "2. MTF-01 Protocol: Configure MTF-01 to 'Mav_APM' via ArduPilot SERIAL_PASS2 passthrough (no USB-TTL adapter needed). Mount with 4-pin connector facing FORWARD (+Y).\n"
    "3. Power Safety: Unplug 3S LiHV before plugging USB-C into XIAO ESP32S3. Total 5V load (~0.6A) is well within SpeedyBee's 5V 2A BEC.",
    fontsize=6.9, color="#334155", va="top", linespacing=1.42, zorder=4)

plt.subplots_adjust(left=0.01, right=0.99, top=0.98, bottom=0.01)
fig.savefig(DOCS / "electronics_schematic.svg")
fig.savefig(DOCS / "electronics_schematic.png", dpi=180)
plt.close(fig)
print("Saved Rev 3 electronics_schematic.svg and .png")
