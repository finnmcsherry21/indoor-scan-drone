#!/usr/bin/env python3
"""Indoor scan drone V7 2D wiring diagram (Finn's approved V5 style).
Single source of truth for the wire data: WIRES below. Cut lengths come from docs/wire_lengths_V6.json.
Outputs docs/wiring_to_mcu_V8.png/.pdf, wiring_to_mcu_V8_sources.json, wiring_to_mcu_V8_check.txt."""
import json, sys
sys.path.insert(0, "/workspace/indoor-scan-drone/scripts")
from w2d import *
from PIL import Image

ROOT = "/workspace/indoor-scan-drone"
PHOTOS = json.load(open(ROOT + "/docs/component_photos/sources.json"))
PH = ROOT + "/docs/component_photos"
DOCS = ROOT + "/docs"
L6 = {w["tag"]: w for w in json.load(open(DOCS + "/wire_lengths_V6.json"))}

W, H = 4200, 5600
S = Sheet(W, H, "IndoorScan-30 V7 electronics  -  wiring to MCU (V8, 2D)",
          "Each wire is labelled only with its ID. Length, gauge, end types and solder are in the table below. Red wires are power, black wires are ground.")

def img(n):
    return Image.open(f"{PH}/{n}.png")

# ---------------- parts ----------------
FCS = 1.7
FC = (1450, 820)
sb_pts = {
    "R3": (398, 12), "T3": (443, 12),
    "G": (423, 98), "5V": (467, 98), "5Vb": (555, 98), "Gb": (599, 98),
    "T5": (648, 212), "R5": (648, 255), "T6": (648, 300), "R6": (648, 343),
    "Gc": (748, 232), "4V5": (748, 278),
    "BATn": (174, 745), "BATp": (269, 745),
    "M4a": (175, 12), "M4b": (249, 12), "M4c": (322, 12),
    "M3a": (12, 191), "M3b": (12, 265), "M3c": (12, 340),
    "M2a": (748, 444), "M2b": (748, 518), "M2c": (748, 593),
    "M1a": (422, 745), "M1b": (499, 745), "M1c": (573, 745),
}
S.place("FC", img("speedybee"), FC, FCS, sb_pts)

MTFS = 1.5
MTF = (1700, 190)
S.place("MTF", img("mtf01"), MTF, MTFS, {"GND": (128, 272), "5V": (141, 270), "RX": (153, 268), "TX": (165, 266)})

# XIAO rotated 180 so its 5V/GND/D7 edge faces left toward the FC
XIOS = 1.6
XIO = (3260, 560)
def r180(x, y): return (359 - x, 436 - y)
S.place("XIO", img("xiao"), XIO, XIOS, {k: r180(*v) for k, v in
        {"D6": (32, 383), "5V": (328, 109), "GND": (326, 147), "D7": (326, 384)}.items()}, rot=180)

EP2S = 1.8
EP2 = (3300, 1700)
S.place("EP2", img("ep2"), EP2, EP2S, {"GND": (22, 146), "5V": (68, 172), "TX": (112, 198), "RX": (160, 226)})

BATS = 0.62
BAT = (150, 1150)
S.place("BAT", img("tattu").transpose(Image.FLIP_LEFT_RIGHT), BAT, BATS, {"P": (1043 - 150, 420), "N": (1043 - 95, 520)})

MS = 0.62
S.place("M4", img("m1103"), (150, 190), MS, {"A": (200, 470), "B": (270, 470), "C": (340, 470)})
S.place("M3", img("m1103"), (150, 2300), MS, {"A": (515, 200), "B": (515, 260), "C": (515, 320)})
S.place("M1", img("m1103"), (1700, 2500), MS, {"A": (200, 20), "B": (270, 20), "C": (340, 20)})
S.place("M2", img("m1103"), (3300, 2650), MS, {"A": (20, 200), "B": (20, 260), "C": (20, 320)})

# ---------------- captions ----------------
S.caption((1660, 2340), "SpeedyBee F405 AIO flight controller (top view)", 30, "mm")
S.caption((MTF[0] + 500, MTF[1] + 60), "MicoAir MTF-01 flow + LiDAR, SH1.0-4P", 28, "lm")
S.caption((XIO[0] + 290, XIO[1] - 30), "Seeed XIAO ESP32S3 Sense (bottom side)", 28, "mm")
S.caption((EP2[0] + 300, EP2[1] - 30), "HappyModel EP2 ELRS receiver", 28, "mm")
S.caption((BAT[0] + 320, BAT[1] - 30), "Tattu R-Line V5 3S 850 mAh, XT30 plug", 28, "mm")
for n, t in (("M4", "Motor M4 front-left, CW"), ("M3", "Motor M3 rear-left, CCW"),
             ("M1", "Motor M1 rear-right, CW"), ("M2", "Motor M2 front-right, CCW")):
    b = S.boxes[n]
    S.caption(((b[0] + b[2]) / 2, b[3] + 30 if n != "M4" else b[1] - 28), t, 26, "mm")

P = S.P
routes = {}
def R(wid, pts, color):
    routes[wid] = (pts, color)

# ---- MTF-01 harness (top) ----
for wid, a, b, col, y in (("W4", "MTF.GND", "FC.G", "black", 720),
                          ("W3", "MTF.5V", "FC.5V", "orange", 745),
                          ("W6", "MTF.TX", "FC.R3", "green", 770),
                          ("W5", "MTF.RX", "FC.T3", "yellow", 795)):
    pa, pb = P(a), P(b)
    R(wid, [pa, (pa[0], y), (pb[0], y), pb], col)

# ---- Motor M4 phases: FC top-left pads up and left to motor ----
for i, (wid, col, y) in enumerate((("W18A", "purple", 740), ("W18B", "cyan", 715), ("W18C", "brown", 690))):
    src = P("FC.M4" + "abc"[i]); dst = P("M4." + "ABC"[i])
    R(wid, [src, (src[0], y), (dst[0], y), dst], col)

# ---- Battery XT30 to FC bottom pads: left side, around below ----
bp, bn = P("BAT.P"), P("BAT.N")
fp, fn = P("FC.BATp"), P("FC.BATn")
R("W1", [bp, (1000, bp[1]), (1000, 2210), (fp[0], 2210), fp], "red")
R("W2", [bn, (1060, bn[1]), (1060, 2250), (fn[0], 2250), fn], "black")

# ---- Motor M1 phases: FC bottom pads down to motor top ----
for i, (wid, col, y) in enumerate((("W15A", "purple", 2420), ("W15B", "cyan", 2390), ("W15C", "brown", 2360))):
    src = P("FC.M1" + "abc"[i]); dst = P("M1." + "ABC"[i])
    # motor is left of the pads; go down, left, down
    R(wid, [src, (src[0], y), (dst[0], y), dst], col)

# ---- Motor M3 phases: FC left pads to motor right side ----
for i, (wid, col, x) in enumerate((("W17A", "purple", 1180), ("W17B", "cyan", 1140), ("W17C", "brown", 1100))):
    src = P("FC.M3" + "abc"[i]); dst = P("M3." + "ABC"[i])
    R(wid, [src, (x, src[1]), (x, dst[1]), dst], col)

# ---- XIAO harness ----
# FC 5Vb / Gb top pads -> up, right, to XIAO left edge
for wid, a, b, col, y, x in (("W7", "FC.5Vb", "XIO.5V", "orange", 690, 3060),
                             ("W8", "FC.Gb", "XIO.GND", "black", 660, 3100)):
    pa, pb = P(a), P(b)
    R(wid, [pa, (pa[0], y), (x, y), (x, pb[1]), pb], col)
# FC T5 -> XIAO D7 (RX): right, up, right
pa, pb = P("FC.T5"), P("XIO.D7")
R("W9", [pa, (2900, pa[1]), (2900, pb[1]), pb], "green")
# FC R5 -> XIAO D6 (TX): D6 is on the far (right) side of the XIAO; go right, down around EP2? route above XIAO
pa, pb = P("FC.R5"), P("XIO.D6")
R("W10", [pa, (2820, pa[1]), (2820, 480), (3960, 480), (3960, pb[1]), pb], "yellow")

# ---- EP2 harness ----
for wid, a, b, col, x in (("W12", "FC.Gc", "EP2.GND", "black", 3000),
                          ("W11", "FC.4V5", "EP2.5V", "orange", 3040),
                          ("W13", "FC.R6", "EP2.TX", "green", 3080),
                          ("W14", "FC.T6", "EP2.RX", "yellow", 3120)):
    pa, pb = P(a), P(b)
    R(wid, [pa, (x, pa[1]), (x, pb[1]), pb], col)

# ---- Motor M2 phases ----
for i, (wid, col, x) in enumerate((("W16A", "purple", 3160), ("W16B", "cyan", 3200), ("W16C", "brown", 3240))):
    src = P("FC.M2" + "abc"[i]); dst = P("M2." + "ABC"[i])
    R(wid, [src, (x, src[1]), (x, dst[1]), dst], col)

for wid, (pts, col) in routes.items():
    S.wire(wid, pts, col)




# ---------------- pin names printed on the parts ----------------
def lab_at(key, text, dx, dy, anchor="mm", size=24):
    p = P(key); S.pinlab(p, text, anchor, size, dx, dy)

lab_at("XIO.D7", "D7 RX", 34, 0, "lm")
lab_at("XIO.GND", "GND", 34, 0, "lm")
lab_at("XIO.5V", "5V", 34, 0, "lm")
lab_at("XIO.D6", "D6 TX", -34, 0, "rm")
for k, t in (("EP2.GND", "GND"), ("EP2.5V", "5V"), ("EP2.TX", "TX"), ("EP2.RX", "RX")):
    lab_at(k, t, 26, -34, "lm", 24)
for k, t, dx, dy in (("MTF.GND", "GND", -70, -30), ("MTF.5V", "5V", -30, -75), ("MTF.RX", "RX", 30, -75), ("MTF.TX", "TX", 70, -30)):
    lab_at(k, t, dx, dy, "mm", 22)
    q = P(k); S.d.line([(q[0], q[1] - 14), (q[0] + dx * 0.8, q[1] + dy + 14)], fill=(90, 90, 100), width=2)
lab_at("BAT.P", "+", 40, -30, "mm", 30)
lab_at("BAT.N", "-", 40, 30, "mm", 30)
for m in ("M1", "M2", "M3", "M4"):
    for ph in "ABC":
        p = P(f"{m}.{ph}")
        if m == "M4": S.pinlab(p, ph, "mm", 24, 0, 26)
        elif m == "M1": S.pinlab(p, ph, "mm", 24, 0, -26)
        elif m == "M3": S.pinlab(p, ph, "mm", 24, -26, 0)
        else: S.pinlab(p, ph, "mm", 24, 26, 0)

LAB = {
 "W1": (1000, 1900), "W2": (1060, 2000),
 "W4": (1640, 720), "W3": (1760, 745), "W6": (1880, 770), "W5": (1990, 795),
 "W7": (3060, 960), "W8": (3100, 790), "W9": (2900, 900), "W10": (3960, 560),
 "W11": (3220, 2210), "W12": (3170, 2163), "W13": (3250, 2256), "W14": (3230, 2307),
 "W15A": (1850, 2420), "W15B": (2148, 2300), "W15C": (2274, 2270),
 "W16A": (2960, 1515), "W16B": (2900, 1641), "W16C": (2840, 1768),
 "W17A": (1180, 1085), "W17B": (1140, 1210), "W17C": (1100, 1338),
 "W18A": (900, 740), "W18B": (1050, 715), "W18C": (1200, 690),
}
auto_labels(S, 26, fixed=LAB)

def cut(tag): return L6[tag]["cut"]
HDR = ["ID", "From (part, pin)", "To (part, pin)", "Length mm", "AWG", "End A", "End B", "Solder A", "Solder B", "DuPont jumper"]
rows = [HDR]
def row(wid, a, b, ln, awg, ea, eb, sa, sb, j="-"):
    rows.append([wid, a, b, ln, awg, ea, eb, sa, sb, j])
row("W1", "Tattu 3S battery, XT30 + (red lead)", "SpeedyBee F405 AIO, VBAT + pad", cut("W1"), "16", "XT30 plug (as supplied)", "Solder", "No", "Yes")
row("W2", "Tattu 3S battery, XT30 - (black lead)", "SpeedyBee F405 AIO, GND - pad", cut("W2"), "16", "XT30 plug (as supplied)", "Solder", "No", "Yes")
row("W3", "SpeedyBee F405 AIO, 5V pad (top inner)", "MTF-01, 5V", cut("W3"), "28", "Solder", "SH1.0-4P plug", "Yes", "No")
row("W4", "SpeedyBee F405 AIO, G pad (top inner)", "MTF-01, GND", cut("W4"), "28", "Solder", "SH1.0-4P plug", "Yes", "No")
row("W5", "SpeedyBee F405 AIO, T3 pad", "MTF-01, RX", cut("W5"), "28", "Solder", "SH1.0-4P plug", "Yes", "No")
row("W6", "SpeedyBee F405 AIO, R3 pad", "MTF-01, TX", cut("W6"), "28", "Solder", "SH1.0-4P plug", "Yes", "No")
row("W7", "SpeedyBee F405 AIO, 5V pad (top inner, 2nd)", "XIAO ESP32S3 Sense, 5V", cut("W7"), "28", "Solder", "Solder", "Yes", "Yes")
row("W8", "SpeedyBee F405 AIO, G pad (top inner, 2nd)", "XIAO ESP32S3 Sense, GND", cut("W8"), "28", "Solder", "Solder", "Yes", "Yes")
row("W9", "SpeedyBee F405 AIO, T5 pad", "XIAO ESP32S3 Sense, D7 (RX)", cut("W9"), "28", "Solder", "Solder", "Yes", "Yes")
row("W10", "SpeedyBee F405 AIO, R5 pad", "XIAO ESP32S3 Sense, D6 (TX)", cut("W10"), "28", "Solder", "Solder", "Yes", "Yes")
row("W11", "SpeedyBee F405 AIO, 4V5 pad (right outer)", "EP2 ELRS, 5V (VCC)", cut("W11"), "28", "Solder", "Solder", "Yes", "Yes")
row("W12", "SpeedyBee F405 AIO, G pad (right outer)", "EP2 ELRS, GND", cut("W12"), "28", "Solder", "Solder", "Yes", "Yes")
row("W13", "SpeedyBee F405 AIO, R6 pad", "EP2 ELRS, TX", cut("W13"), "28", "Solder", "Solder", "Yes", "Yes")
row("W14", "SpeedyBee F405 AIO, T6 pad", "EP2 ELRS, RX", cut("W14"), "28", "Solder", "Solder", "Yes", "Yes")
motors = [("W15", "M1", "rear-right, CW"), ("W16", "M2", "front-right, CCW"), ("W17", "M3", "rear-left, CCW"), ("W18", "M4", "front-left, CW")]
for tag, m, pos in motors:
    for i, ph in enumerate("ABC"):
        row(f"{tag}{ph}", f"SpeedyBee F405 AIO, {m} phase pad {i+1}", f"T-Motor F1404 3800KV {m} ({pos}), phase {ph} lead", cut(tag), "24", "Solder", "Solder", "Yes", "Yes")

notes = [
 "Lengths are the V6 CAD-routed cut lengths in mm (static runs, +5 % + 10 mm). All runs are fixed to the airframe, so no moving-run slack applies.",
 "No DuPont jumpers are used: every board connection is soldered, the MTF-01 uses its SH1.0-4P plug, and the battery uses its XT30 plug. No lever connectors are used.",
 "Each motor has 3 phase leads (A, B, C). The V6 list grouped them as one bundle per motor (W15-W18); here each lead is its own wire. Swapping any two phases reverses that motor.",
 "Colours: red = power, black = ground only. Secondary power (5 V / 4V5) is orange. Motor phases are purple / cyan / brown.",
 "Pin assignments are unchanged from docs/wire_list_V6.csv and docs/WIRING.md.",
]
bottom = S.table(3060, "Wire table  -  lengths in mm", notes, rows,
                 xs=[60, 230, 1130, 2030, 2260, 2400, 2900, 3400, 3600, 3800], rh=56, fsize=25)
size = S.save(DOCS + "/wiring_to_mcu_V8.png", bottom)
ids = [r[0] for r in rows[1:]]
res = S.check(table_ids=ids, lever_ports={})
colok = all((w["color"] != "red" or w["id"] == "W1") and (w["color"] != "black" or w["id"] in ("W2", "W4", "W8", "W12")) for w in S.wires)
extra = ["Lever connectors: none in this design.", "Colour rule (red = power only, black = ground only): " + ("OK" if colok else "FAIL"), f"sheet size px: {size}"]
json.dump({
 "diagram": DOCS + "/wiring_to_mcu_V8.png",
 "wire_data_source": ROOT + "/scripts/wiring_2d_V7.py",
 "length_source": DOCS + "/wire_lengths_V6.json",
 "pin_source": [DOCS + "/wire_list_V6.csv", DOCS + "/WIRING.md"],
 "parts": {
  "SpeedyBee F405 AIO flight controller": {"kind": "real product photo, top-down", "file": "docs/component_photos/speedybee.png", "source": PHOTOS.get("speedybee")},
  "MicoAir MTF-01 optical flow + LiDAR": {"kind": "real product photo", "file": "docs/component_photos/mtf01.png", "source": PHOTOS.get("mtf01")},
  "Seeed XIAO ESP32S3 Sense": {"kind": "real product photo, bottom side (rotated 180)", "file": "docs/component_photos/xiao.png", "source": PHOTOS.get("xiao")},
  "HappyModel EP2 ELRS receiver": {"kind": "real product photo", "file": "docs/component_photos/ep2.png", "source": PHOTOS.get("ep2")},
  "Tattu 3S 550 mAh LiHV battery": {"kind": "real product photo (mirrored so the XT30 leads face the FC)", "file": "docs/component_photos/tattu.png", "source": PHOTOS.get("tattu")},
  "T-Motor F1404 3800KV (x4)": {"kind": "real product photo", "file": "docs/component_photos/m1103.png", "source": PHOTOS.get("m1103")},
 },
 "notes": "Pin names are printed on/next to each pad. Motor phase leads A/B/C are labelled at the motor base.",
}, open(DOCS + "/wiring_to_mcu_V8_sources.json", "w"), indent=1)
print(write_check(DOCS + "/wiring_to_mcu_V8_check.txt", "Indoor scan drone wiring_to_mcu_V8 automated check", res, extra))
