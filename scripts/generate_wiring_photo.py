#!/usr/bin/env python3
"""
Generate publication-grade photo-based pad-to-pad wiring diagram for IndoorScan-25 Rev 3.
Uses actual official board photos with exact verified solder-pad pixel coordinates.
"""
import os
from collections import deque
import numpy as np
from PIL import Image, ImageDraw, ImageFont

BASE = "/workspace/indoor-scan-drone"
PHOTOS = os.path.join(BASE, "scripts", "board_photos")
OUT_PNG = os.path.join(BASE, "docs", "electronics_wiring_photo.png")

W, H = 2400, 1520

def load_font(size, bold=False):
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    ]
    for p in candidates:
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()

F_TITLE = load_font(38, True)
F_SUB   = load_font(20, False)
F_H2    = load_font(23, True)
F_H3    = load_font(19, True)
F_BODY  = load_font(16, False)
F_BOLD  = load_font(16, True)
F_TINY  = load_font(15, True)
F_MONO  = load_font(16, True)

def clean_xiao_board():
    im = Image.open(os.path.join(PHOTOS, "clean_xiao.png")).convert("RGBA")
    arr = np.array(im)
    h, w = arr.shape[:2]
    for (x0, y0, x1, y1) in [
        (0, 0, 58, 72),
        (305, 0, w, 72),
        (0, 392, 62, h),
        (340, 80, w, 395),
        (0, 80, 14, 395),
    ]:
        sub = arr[y0:y1, x0:x1]
        is_bg = (sub[:,:,0] < 35) & (sub[:,:,1] < 35) & (sub[:,:,2] < 35)
        is_line = (np.abs(sub[:,:,0].astype(int) - sub[:,:,1].astype(int)) < 15) & \
                  (np.abs(sub[:,:,1].astype(int) - sub[:,:,2].astype(int)) < 15) & \
                  (sub[:,:,0] > 110) & (sub[:,:,0] < 235)
        sub[is_bg | is_line] = [255, 255, 255, 0]
        arr[y0:y1, x0:x1] = sub
    bg = (arr[:,:,0] < 12) & (arr[:,:,1] < 12) & (arr[:,:,2] < 12)
    visited = np.zeros((h, w), dtype=bool)
    q = deque()
    for x in range(w):
        for y in (0, h-1):
            if bg[y, x] and not visited[y, x]:
                visited[y, x] = True; q.append((x, y))
    for y in range(h):
        for x in (0, w-1):
            if bg[y, x] and not visited[y, x]:
                visited[y, x] = True; q.append((x, y))
    while q:
        cx, cy = q.popleft()
        for nx, ny in ((cx+1,cy),(cx-1,cy),(cx,cy+1),(cx,cy-1)):
            if 0 <= nx < w and 0 <= ny < h and not visited[ny, nx] and bg[ny, nx]:
                visited[ny, nx] = True; q.append((nx, ny))
    arr[visited] = [255, 255, 255, 0]
    return Image.fromarray(arr)

def make_white_transparent(im, thresh=242):
    im = im.convert("RGBA")
    arr = np.array(im)
    h, w = arr.shape[:2]
    is_w = (arr[:,:,0] > thresh) & (arr[:,:,1] > thresh) & (arr[:,:,2] > thresh)
    visited = np.zeros((h, w), dtype=bool)
    q = deque()
    for x in range(w):
        for y in (0, h-1):
            if is_w[y, x] and not visited[y, x]:
                visited[y, x] = True; q.append((x, y))
    for y in range(h):
        for x in (0, w-1):
            if is_w[y, x] and not visited[y, x]:
                visited[y, x] = True; q.append((x, y))
    while q:
        cx, cy = q.popleft()
        for nx, ny in ((cx+1,cy),(cx-1,cy),(cx,cy+1),(cx,cy-1)):
            if 0 <= nx < w and 0 <= ny < h and not visited[ny, nx] and is_w[ny, nx]:
                visited[ny, nx] = True; q.append((nx, ny))
    arr[visited, 3] = 0
    return Image.fromarray(arr)

def draw_rounded_card(draw, box, fill="#FFFFFF", outline="#CBD5E1", radius=18, width=2):
    draw.rounded_rectangle(box, radius=radius, fill=fill, outline=outline, width=width)

def draw_pill(draw, xy, text, bg, fg="#FFFFFF", font=F_TINY, pad_x=10, pad_y=4, border=None):
    bbox = draw.textbbox((0, 0), text, font=font)
    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
    x, y = xy
    rect = (x - tw/2 - pad_x, y - th/2 - pad_y, x + tw/2 + pad_x, y + th/2 + pad_y)
    draw.rounded_rectangle(rect, radius=9, fill=bg, outline=border or "#FFFFFF", width=2)
    draw.text((x - tw/2, y - th/2 - 1), text, fill=fg, font=font)
    return rect

def draw_wire(draw, pts, color, width=6, halo=11):
    draw.line(pts, fill="#FFFFFF", width=halo, joint="curve")
    for p in pts[1:-1]:
        r = halo / 2
        draw.ellipse((p[0]-r, p[1]-r, p[0]+r, p[1]+r), fill="#FFFFFF")
    draw.line(pts, fill=color, width=width, joint="curve")
    for p in pts[1:-1]:
        r = width / 2
        draw.ellipse((p[0]-r, p[1]-r, p[0]+r, p[1]+r), fill=color)
    for p in (pts[0], pts[-1]):
        r_out = 9
        r_in = 5.5
        draw.ellipse((p[0]-r_out, p[1]-r_out, p[0]+r_out, p[1]+r_out), fill="#FFFFFF", outline="#0F172A", width=2)
        draw.ellipse((p[0]-r_in, p[1]-r_in, p[0]+r_in, p[1]+r_in), fill=color)

canvas = Image.new("RGBA", (W, H), "#F8FAFC")
draw = ImageDraw.Draw(canvas)

for gx in range(40, W, 40):
    for gy in range(120, H, 40):
        draw.ellipse((gx-1, gy-1, gx+1, gy+1), fill="#E2E8F0")

# Header Banner
draw.rectangle((0, 0, W, 108), fill="#0F172A")
draw.text((48, 20), "INDOORSCAN-25 (REV 3)  —  PHOTO-BASED PAD-TO-PAD WIRING GUIDE", fill="#FFFFFF", font=F_TITLE)
draw.text((48, 69), "Actual Official Board Photos  •  SpeedyBee F405 AIO 40A (ArduPilot)  •  MicoAir MTF-01 (UART3)  •  XIAO ESP32S3 (UART5)  •  HappyModel EP2 ELRS (UART6)", fill="#94A3B8", font=F_SUB)

sb_img = make_white_transparent(Image.open(os.path.join(PHOTOS, "clean_sb.png")), thresh=236)
mtf_img = make_white_transparent(Image.open(os.path.join(PHOTOS, "clean_mtf.png")), thresh=238)
ep2_img = make_white_transparent(Image.open(os.path.join(PHOTOS, "clean_ep2.png")), thresh=235)
xiao_img = clean_xiao_board()
xiao_sense_inset = make_white_transparent(Image.open(os.path.join(PHOTOS, "xiao_sense.jpg")), thresh=240)
xiao_sense_inset.thumbnail((175, 135), Image.LANCZOS)

# 1. Centerpiece FC Card (clean left-aligned title ends at x=1090, zero wires cross text!)
FC_CARD = (630, 290, 1590, 1365)
draw_rounded_card(draw, FC_CARD, fill="#FFFFFF", outline="#94A3B8", radius=22, width=3)
draw.rounded_rectangle((630, 290, 1590, 344), radius=20, fill="#1E293B")
draw.rectangle((630, 324, 1590, 344), fill="#1E293B")
draw.text((654, 304), "SpeedyBee F405 AIO 40A (ArduPilot)", fill="#FFFFFF", font=F_H2)

SB_X, SB_Y = 730, 445
canvas.alpha_composite(sb_img, (SB_X, SB_Y))

# 2. Top-Left Card: MicoAir MTF-01
MTF_CARD = (45, 135, 565, 615)
draw_rounded_card(draw, MTF_CARD, fill="#FFFFFF", outline="#0284C7", radius=20, width=3)
draw.rounded_rectangle((45, 135, 565, 185), radius=18, fill="#0369A1")
draw.rectangle((45, 165, 565, 185), fill="#0369A1")
draw.text((66, 148), "MicoAir MTF-01 Flow + 8m LiDAR", fill="#FFFFFF", font=F_H2)
MTF_X, MTF_Y = 95, 200
canvas.alpha_composite(mtf_img, (MTF_X, MTF_Y))
draw.rounded_rectangle((64, 530, 546, 598), radius=10, fill="#E0F2FE", outline="#0284C7", width=2)
draw.text((78, 540), "ORIENTATION (ArduPilot): Optics straight DOWN", fill="#0C4A6E", font=F_BOLD)
draw.text((78, 566), "4-pin SH1.0 connector faces FORWARD (+Y) • UART3", fill="#0369A1", font=F_BODY)

# 3. Top-Right Card: Seeed XIAO ESP32S3 Sense
XIAO_CARD = (1690, 135, 2355, 765)
draw_rounded_card(draw, XIAO_CARD, fill="#FFFFFF", outline="#059669", radius=20, width=3)
draw.rounded_rectangle((1690, 135, 2355, 185), radius=18, fill="#047857")
draw.rectangle((1690, 165, 2355, 185), fill="#047857")
draw.text((1714, 148), "Seeed XIAO ESP32S3 Sense (MAVLink v2)", fill="#FFFFFF", font=F_H2)
XIAO_X, XIAO_Y = 1755, 215
canvas.alpha_composite(xiao_img, (XIAO_X, XIAO_Y))
draw.rounded_rectangle((2150, 235, 2338, 425), radius=12, fill="#F8FAFC", outline="#CBD5E1", width=2)
canvas.alpha_composite(xiao_sense_inset, (2156, 248))
draw.text((2164, 386), "Stacked OV2640", fill="#334155", font=F_TINY)
draw.text((2170, 404), "+ SD + U.FL", fill="#64748B", font=F_TINY)

draw.rounded_rectangle((1715, 675, 2330, 745), radius=10, fill="#FEF3C7", outline="#D97706", width=2)
draw.text((1730, 686), "POWER SAFETY: Unplug 3S LiHV before USB-C to XIAO", fill="#92400E", font=F_BOLD)
draw.text((1730, 712), "FC 5V BEC powers XIAO on battery only (no USB back-power)", fill="#B45309", font=F_BODY)

# 4. Bottom-Right Card: HappyModel EP2 TCXO ELRS RX
EP2_CARD = (1690, 825, 2355, 1365)
draw_rounded_card(draw, EP2_CARD, fill="#FFFFFF", outline="#EA580C", radius=20, width=3)
draw.rounded_rectangle((1690, 825, 2355, 875), radius=18, fill="#C2410C")
draw.rectangle((1690, 855, 2355, 875), fill="#C2410C")
draw.text((1714, 838), "HappyModel EP2 TCXO 2.4GHz ELRS RX", fill="#FFFFFF", font=F_H2)
EP2_X, EP2_Y = 1885, 920
canvas.alpha_composite(ep2_img, (EP2_X, EP2_Y))
draw.rounded_rectangle((1715, 1275, 2330, 1345), radius=10, fill="#FFEDD5", outline="#EA580C", width=2)
draw.text((1730, 1286), "CRSF on UART6 (SERIAL6_PROTOCOL = 23, default)", fill="#7C2D12", font=F_BOLD)
draw.text((1730, 1312), "Powered by FC 4V5 pad -> binds over USB-C without LiPo!", fill="#9A3412", font=F_BODY)

# 5. Bottom-Left Card: Quick-Reference Pad Table & Motor Legend
LEG_CARD = (45, 650, 565, 1365)
draw_rounded_card(draw, LEG_CARD, fill="#FFFFFF", outline="#475569", radius=20, width=3)
draw.rounded_rectangle((45, 650, 565, 700), radius=18, fill="#334155")
draw.rectangle((45, 680, 565, 700), fill="#334155")
draw.text((66, 663), "SOLDERING CHECKLIST & PIN TABLE", fill="#FFFFFF", font=F_H2)

y = 720
sections = [
    ("1. MicoAir MTF-01  →  FC UART3", "#0369A1", [
        ("GND (Blk)", "FC G   (top row)", "#1E293B"),
        ("5V  (Red)", "FC 5V  (top row)", "#DC2626"),
        ("RX  (Yel)", "FC T3  (top edge)", "#0284C7"),
        ("TX  (Grn)", "FC R3  (top edge)", "#0D9488"),
    ]),
    ("2. XIAO ESP32S3  →  FC UART5", "#047857", [
        ("5V (VBUS)", "FC 5V  (top row)", "#DC2626"),
        ("GND",       "FC G   (top row)", "#1E293B"),
        ("D7 (RX)",   "FC T5  (right inner)", "#16A34A"),
        ("D6 (TX)",   "FC R5  (right inner)", "#7C3AED"),
    ]),
    ("3. HappyModel EP2  →  FC UART6", "#C2410C", [
        ("GND (left)", "FC G   (right outer)", "#1E293B"),
        ("5V  (2nd)",  "FC 4V5 (right outer)", "#DC2626"),
        ("TX  (3rd)",  "FC R6  (right inner)", "#EA580C"),
        ("RX  (right)","FC T6  (right inner)", "#D97706"),
    ]),
]
for title, hdr_col, rows in sections:
    draw.rounded_rectangle((66, y, 544, y+30), radius=6, fill=hdr_col)
    draw.text((78, y+5), title, fill="#FFFFFF", font=F_BOLD)
    y += 38
    for left, right, dot_c in rows:
        draw.ellipse((74, y+5, 88, y+19), fill=dot_c, outline="#0F172A", width=1)
        draw.text((98, y+2), left, fill="#0F172A", font=F_MONO)
        draw.text((252, y+2), "→", fill="#64748B", font=F_BOLD)
        draw.text((282, y+2), right, fill="#334155", font=F_MONO)
        y += 28
    y += 14

draw.rounded_rectangle((66, y, 544, 1345), radius=10, fill="#F1F5F9", outline="#94A3B8", width=2)
draw.text((80, y+10), "MOTORS (ArduPilot FRAME_TYPE = 12 BetaflightX)", fill="#0F172A", font=F_TINY)
draw.text((80, y+35), "M1 (Bottom-Right): Rear-Right   [CW]", fill="#334155", font=F_MONO)
draw.text((80, y+58), "M2 (Mid-Right):    Front-Right  [CCW]", fill="#334155", font=F_MONO)
draw.text((80, y+81), "M3 (Mid-Left):     Rear-Left    [CCW]", fill="#334155", font=F_MONO)
draw.text((80, y+104), "M4 (Top-Left):     Front-Left   [CW]", fill="#334155", font=F_MONO)
draw.text((80, y+130), "3S LiHV XT30: Red -> (+)   Black -> (-)", fill="#B91C1C", font=F_BOLD)

# ==============================================================================
# EXACT PHYSICAL SOLDER PAD COORDINATES
# ==============================================================================
def sb_pt(px, py):   return (SB_X + px, SB_Y + py)
def mtf_pt(px, py):  return (MTF_X + px, MTF_Y + py)
def ep2_pt(px, py):  return (EP2_X + px, EP2_Y + py)
def xiao_pt(px, py): return (XIAO_X + px, XIAO_Y + py)

FC_R3   = sb_pt(402, 26)
FC_T3   = sb_pt(445, 26)
FC_G3   = sb_pt(425, 88)
FC_5V3  = sb_pt(469, 88)

FC_5V5  = sb_pt(560, 88)
FC_G5   = sb_pt(600, 88)
FC_T5   = sb_pt(668, 210)
FC_R5   = sb_pt(668, 250)

FC_G6   = sb_pt(725, 267)
FC_4V56 = sb_pt(725, 310)
FC_R6   = sb_pt(668, 294)
FC_T6   = sb_pt(668, 338)

FC_VBAT_M = sb_pt(182, 718)
FC_VBAT_P = sb_pt(278, 718)

# MTF-01 SH1.0-4P pins (nudged +6px down right onto connector housing)
MTF_TX  = mtf_pt(248, 266)
MTF_RX  = mtf_pt(264, 264)
MTF_5V  = mtf_pt(280, 261)
MTF_GND = mtf_pt(296, 258)

# XIAO ESP32S3 pads
XIAO_5V  = xiao_pt(326, 98)
XIAO_GND = xiao_pt(326, 146)
XIAO_D7  = xiao_pt(326, 380)
XIAO_D6  = xiao_pt(34,  380)

# HappyModel EP2 castellated gold scallops (verified dead-center)
EP2_GND = ep2_pt(30,  144)
EP2_5V  = ep2_pt(72,  168)
EP2_TX  = ep2_pt(122, 198)
EP2_RX  = ep2_pt(174, 230)

# ==============================================================================
# ROUTE WIRES
# ==============================================================================
# 1. MicoAir MTF-01 -> FC UART3
draw_wire(draw, [MTF_TX, (MTF_TX[0], 506), (590, 506), (590, 175), (FC_R3[0], 175), FC_R3], "#0D9488")
draw_wire(draw, [MTF_RX, (MTF_RX[0], 490), (605, 490), (605, 205), (FC_T3[0], 205), FC_T3], "#0284C7")
draw_wire(draw, [MTF_5V, (MTF_5V[0], 474), (620, 474), (620, 235), (FC_5V3[0], 235), FC_5V3], "#DC2626")
draw_wire(draw, [MTF_GND, (MTF_GND[0], 458), (575, 458), (575, 265), (FC_G3[0], 265), FC_G3], "#1E293B")

# 2. Seeed XIAO ESP32S3 -> FC UART5
draw_wire(draw, [FC_5V5, (FC_5V5[0], 392), (1615, 392), (1615, 195), (2120, 195), (2120, XIAO_5V[1]), XIAO_5V], "#DC2626")
draw_wire(draw, [FC_G5, (FC_G5[0], 412), (1633, 412), (1633, 215), (2136, 215), (2136, XIAO_GND[1]), XIAO_GND], "#1E293B")
draw_wire(draw, [FC_T5, (1615, FC_T5[1]), (1615, 650), (2120, 650), (2120, XIAO_D7[1]), XIAO_D7], "#16A34A")
draw_wire(draw, [FC_R5, (1648, FC_R5[1]), (1648, XIAO_D6[1]), XIAO_D6], "#7C3AED")

# 3. HappyModel EP2 ELRS -> FC UART6
draw_wire(draw, [FC_G6, (1665, FC_G6[1]), (1665, EP2_GND[1]), EP2_GND], "#1E293B")
draw_wire(draw, [FC_4V56, (1645, FC_4V56[1]), (1645, EP2_5V[1]), EP2_5V], "#DC2626")
draw_wire(draw, [FC_R6, (1625, FC_R6[1]), (1625, EP2_TX[1]), EP2_TX], "#EA580C")
draw_wire(draw, [FC_T6, (1605, FC_T6[1]), (1605, EP2_RX[1]), EP2_RX], "#D97706")

# 4. 3S LiHV XT30 Power leads below FC (widened red box for generous padding)
draw_wire(draw, [FC_VBAT_M, (FC_VBAT_M[0], 1255)], "#1E293B", width=10, halo=16)
draw_wire(draw, [FC_VBAT_P, (FC_VBAT_P[0], 1255)], "#DC2626", width=10, halo=16)
draw.rounded_rectangle((815, 1252, 1225, 1340), radius=12, fill="#FEF2F2", outline="#DC2626", width=3)
draw.text((840, 1264), "3S LiHV BATTERY (XT30)", fill="#991B1B", font=F_H3)
draw.text((840, 1294), "Tattu 550mAh 11.4V  •  (-) Blk  (+) Red", fill="#7F1D1D", font=F_BODY)

# ==============================================================================
# CRISP CALLOUT BADGES
# ==============================================================================
draw_pill(draw, (860, 412),  "M4: Front-Left (CW)",   "#1E293B")
draw_pill(draw, (715, 580),  "M3: Rear-Left (CCW)",   "#1E293B")
draw_pill(draw, (1475, 1088),"M2: Front-Right (CCW)", "#1E293B")
draw_pill(draw, (1390, 1235),"M1: Rear-Right (CW)",   "#1E293B")
draw_pill(draw, (692, 920),  "USB-C",                 "#475569")

# Wire Trace Pills
draw_pill(draw, (875, 175), "MTF TX → FC R3",        "#0D9488")
draw_pill(draw, (875, 205), "MTF RX → FC T3",        "#0284C7")
draw_pill(draw, (875, 235), "MTF 5V / GND",          "#DC2626")

draw_pill(draw, (1865, 195), "FC 5V → XIAO 5V",      "#DC2626")
draw_pill(draw, (1865, 650), "FC T5 → XIAO D7 (RX)", "#16A34A")
draw_pill(draw, (1648, 510), "FC R5 → D6 (TX)",      "#7C3AED")

draw_pill(draw, (1765, 1030), "EP2 GND",             "#1E293B")
draw_pill(draw, (1765, 1068), "EP2 5V (4V5)",        "#DC2626")
draw_pill(draw, (1765, 1106), "EP2 TX → FC R6",      "#EA580C")
draw_pill(draw, (1765, 1144), "EP2 RX → FC T6",      "#D97706")

# XIAO Pin Callouts placed neatly clear of the gold pads
draw_pill(draw, (2025, 312), "5V",    "#DC2626", pad_x=7, pad_y=2)
draw_pill(draw, (2025, 360), "GND",   "#1E293B", pad_x=7, pad_y=2)
draw_pill(draw, (2015, 595), "D7 RX", "#16A34A", pad_x=7, pad_y=2)
draw_pill(draw, (1735, 560), "D6 TX", "#7C3AED", pad_x=7, pad_y=2)

# Footer bar
draw.rectangle((0, H-44, W, H), fill="#0F172A")
draw.text((48, H-32), "IndoorScan-25 Rev 3  |  Verify continuity & polarity before plugging in 3S LiHV  |  github.com/finnmcsherry21/indoor-scan-drone", fill="#94A3B8", font=F_BODY)

canvas.convert("RGB").save(OUT_PNG, quality=95)
print("Saved polished:", OUT_PNG, canvas.size)
