# Assembly, Printing & Flashing Guide — IndoorScan-25 (Rev 3)

![4-Step Visual Assembly Sequence](assembly_steps.png)

## 1. 3D Printing (Bambu Lab P2S — Zero Supports)

Open `CAD/IndoorScanDrone_P2S_PLA_0.4.3mf` in **Bambu Studio**. All 4 parts are verified watertight, laid flat on `Z = 0` inside `256 × 256 mm`, with **zero supports needed**.

| Setting | Exact Value |
|---|---|
| Material | Bambu PLA Basic |
| Nozzle / Layer Height | 0.4 mm nozzle / **0.20 mm** layer height |
| Wall Loops | **4** (ducts = 2.25 mm = 5 perimeters) |
| Top / Bottom Shells | **4** top / **4** bottom |
| Sparse Infill | **25% Gyroid** |
| Supports | **OFF (None)** |
| Brim | **Outer brim (5 mm)** or painted mouse ears on `P_Frame_Main` |
| Hole Fit | Nominal CAD holes (`Ø2.00`, `Ø3.00`, `Ø3.20`, `Ø4.20 mm`). Use calibrated **XY hole compensation** in Bambu Studio. |

---

## 2. Heat-Set Insert Installation (Step 1 — 225 °C)

Use Q-Ming soldering iron + **INCLY M2/M3 tips** at **225 °C** (PLA). Press straight until flush, hold flat 2 s.

| Qty | Insert (Inventory) | CAD Hole (Nominal) | Part & Exact Location |
|---:|---|---|---|
| 4 | `M2×4×3.2` Brass | Ø3.20 × 5.0 mm | `P_Frame_Main` — 4× FC bosses at `(±18.03, 0)`, `(0, ±18.03)` (25.5×25.5 mm, from **top**) |
| 4 | `M2×4×3.2` Brass | Ø3.20 × 5.0 mm | `P_Frame_Main` — 4× Canopy pillars at `(±17.2, ±17.2)` (from **top**) |
| 4 | `M2×4×3.2` Brass | Ø3.20 × 5.0 mm | `P_Frame_Main` — Front nose MTF-01 bay at `(±6.0, 44.0±12.15)` (from **bottom**) |
| 4 | `M3×4×4.2` Brass | Ø4.20 × 5.0 mm | `P_Frame_Main` — Belly battery bosses at `(±12.5, +14.0)`, `(±12.5, -28.0)` (from **bottom**) |
| 2 | `M2×4×3.2` Brass | Ø3.20 × 5.0 mm | `P_Top_Canopy` — Front camera deck at `(±8.0, +23.5)` (from **top**) |

**Total: 14× `M2×4×3.2` + 4× `M3×4×4.2` = 18 inserts (all in inventory).**

---

## 3. Mechanical Assembly (Steps 2–4)

Refer to `CAD/Assembly_Exploded.png` callouts `[1]–[10]`.

| Step | Subassembly | Exact Fasteners (All in Inventory) | Critical Notes |
|---:|---|---|---|
| **2a** | 4× `T-Motor M1103 8000KV` → `P_Frame_Main` | **16× `M2×4` SHCS** (4/motor, Ø9 mm) | Insert from **bottom** of 2.2 mm pad (1.5 mm hex). Never exceed M2×4. |
| **2b** | `SpeedyBee F405 AIO 40A` → `P_Frame_Main` | **4× `M2×8` SHCS** + **4× `M2` flat washers** | FC arrow pointing `+Y` front; USB-C accessible through side canopy window. |
| **2c** | `MicoAir MTF-01` → `P_Frame_Main` nose | **4× `M2×6` SHCS** + **4× `M2` flat washers** | **CRITICAL:** Mount optics straight **DOWN** with 4-pin connector facing **FORWARD (`+Y`)** for ArduPilot! |
| **3a** | `P_Battery_Tray` → `P_Frame_Main` belly | **4× `M3×8` SHCS** + **4× `M3` flat washers** | Bolt from bottom (2.5 mm hex). Offset `-7.0 mm` Y balances CG at `(0,0)`. |
| **3b** | `XIAO ESP32S3 Sense` + `EP2 ELRS` → Canopy | Press-fit XIAO in rails; double-side tape EP2 in rear bay | XIAO USB-C, microSD, and U.FL exit rear `-Y` cutout; OV2640 ribbon exits front `+Y`. |
| **3c** | `P_Top_Canopy` → `P_Frame_Main` pillars | **4× `M2×8` SHCS** (1.5 mm hex) | Drop screws down corner access bores into pillar inserts. |
| **4a** | `P_Camera_Mount` + OV2640 → `P_Top_Canopy` | **2× `M2×6` SHCS** + **2× `M2` flat washers** | Seat OV2640 in 10° downward pocket; bolt bracket to front canopy deck. |
| **4b** | 4× `Gemfan 2512` Props + `Tattu 3S 550mAh` | Press-fit 1.5 mm shafts; 15 mm Velcro strap | Verify ArduPilot Quad-X props: `M1 FR=CCW`, `M2 RL=CCW`, `M3 FL=CW`, `M4 RR=CW`. |

**Total Fasteners: 16× `M2×4`, 6× `M2×6`, 8× `M2×8`, 4× `M3×8` SHCS + 10× `M2` flat washers + 4× `M3` flat washers (all in inventory).**

---

## 4. Flashing XIAO ESP32S3 Sense (Arduino IDE — Exact Settings)

1. **Unplug 3S LiHV battery.** Plug USB-C into XIAO ESP32S3 Sense.
2. Add ESP32 Board URL: `https://espressif.github.io/arduino-esp32/package_esp32_index.json` and install **esp32 by Espressif Systems** (`>= 2.0.14` / `3.x`). *(No external MAVLink library needed — parser is built into the sketch.)*
3. Open `firmware/drone_scanner/drone_scanner.ino` and set **Tools**:
   - **Board:** `XIAO_ESP32S3`
   - **USB CDC On Boot:** `Enabled`
   - **PSRAM:** `OPI PSRAM`
   - **Partition Scheme:** `Default 4MB with spiffs` (or `8M with spiffs`)
4. Click **Upload**. Serial Monitor @ `115200` confirms `[OK] microSD mounted` and `[OK] OV2640 camera ready (UXGA)`.

---

## 5. Hover-Assisted Room Scan & 3D Mesh Reconstruction

1. Set `CH5` to **Loiter** (hover-hold) or **AltHold**, plug in 3S LiHV on a textured floor, wait 5 s for EKF3 Optical Flow + LiDAR init.
2. Arm, take off to ~1.0–1.5 m (release sticks — drone holds X/Y/Z hover automatically!), flip `CH6` high to start 2 Hz UXGA JPEG + MAVLink pose logging.
3. Steer smoothly around each room (~0.3–0.5 m/s), keeping walls 1.0–2.5 m ahead.
4. Land, disarm, pull microSD (or join Wi-Fi AP `IndoorScan-25` / `scan1234` @ `http://192.168.4.1`), and run on your RTX 4060 laptop:
   ```bash
   pip install -r pipeline/requirements.txt
   python pipeline/reconstruct_walls.py --scan_dir ./scan_0001 --out_dir ./out_room
   ```
