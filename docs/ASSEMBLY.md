# Assembly, Printing & Flashing Guide — IndoorScan-25

![4-Step Visual Assembly Sequence](assembly_steps.png)

## 1. 3D Printing (Bambu Lab P2S — Zero Supports)

Open `CAD/IndoorScanDrone_P2S_PLA_0.4.3mf` in **Bambu Studio**. All 4 parts are already oriented flat on `Z = 0` inside the 256×256 mm bed with **zero unsupported overhangs** (all cooling windows and battery slots are ≤ 20 mm straight bridges, well under PLA's 30 mm limit).

| Setting | Exact Value |
|---|---|
| Material | Bambu PLA Basic |
| Nozzle / Layer Height | 0.4 mm nozzle / **0.20 mm** layer height |
| Wall Loops | **4** (1.8 mm structural walls; ducts = 2.25 mm = 5 perimeters) |
| Top / Bottom Shell Layers | **4** top / **4** bottom |
| Sparse Infill | **25% Gyroid** |
| Supports | **OFF (None)** |
| Brim | **Outer brim only (5 mm)** or painted mouse ears on `P_Frame_Main` |
| Hole Fit | All CAD holes are nominal (`Ø2.00`, `Ø3.00`, `Ø3.20`, `Ø4.20 mm`). Use your calibrated **XY hole compensation** in Bambu Studio. |

---

## 2. Heat-Set Insert Installation (Step 1)

Use the Q-Ming soldering iron + **INCLY M2 and M3 tips** set to **225 °C** (PLA). Press straight down under light weight until flush, then hold 2 seconds with a flat metal tool.

| Qty | Insert (Inventory) | CAD Hole (Nominal) | Part & Exact Location |
|---:|---|---|---|
| 4 | `M2×4×3.2` Brass | Ø3.20 × 5.0 mm | `P_Frame_Main` — 4× FC bosses at `(±18.385, 0)`, `(0, ±18.385)` (26×26 mm) (from **top**) |
| 4 | `M2×4×3.2` Brass | Ø3.20 × 5.0 mm | `P_Frame_Main` — 4× Canopy pillars at `(±15.8, ±15.8)` (from **top**) |
| 2 | `M2×4×3.2` Brass | Ø3.20 × 5.0 mm | `P_Frame_Main` — Front nose ToF bay at `(±10.16, +37.0)` (from **bottom**) |
| 4 | `M3×4×4.2` Brass | Ø4.20 × 5.0 mm | `P_Frame_Main` — Belly battery bosses at `(±13.0, ±24.0)` (from **bottom**) |
| 2 | `M2×4×3.2` Brass | Ø3.20 × 5.0 mm | `P_Top_Canopy` — Front camera deck at `(±8.0, +22.0)` (from **top**) |

**Total: 12× `M2×4×3.2` + 4× `M3×4×4.2` = 16 inserts.**

---

## 3. Mechanical Assembly (Steps 2–4)

Refer to `CAD/Assembly_Exploded.png` for callout numbers `[1]–[10]`. Do not overtighten bolts into PLA.

| Step | Subassembly | Exact Fasteners (All in Inventory) | Notes |
|---:|---|---|---|
| **2a** | 4× `1103 8000KV` Motors → `P_Frame_Main` | **16× `M2×4` SHCS** (4/motor, Ø9 mm pattern, 1.5 mm hex) | Insert from **bottom** of 2.2 mm motor pads. Do not use longer than M2×4 (hits stator). |
| **2b** | `BetaFPV F4 20A AIO` → `P_Frame_Main` | **4× `M2×8` SHCS** + **4× `M2` flat washers** | Diamond orientation (arrow pointing `+Y` front). Washers under heads to protect PCB. |
| **2c** | `Adafruit VL53L1X` → `P_Frame_Main` nose | **2× `M2×6` SHCS** + **2× `M2` flat washers** | **Peel off the yellow/clear protective film on the VL53L1X lens!** Sensor faces straight down through 12×8 mm nose window (unobstructed 27° FoV). |
| **3a** | `P_Battery_Tray` → `P_Frame_Main` belly | **4× `M3×8` SHCS** + **4× `M3` flat washers** | Bolt from bottom (2.5 mm hex). Thread 15 mm Velcro strap through side slots. |
| **3b** | `XIAO ESP32S3 Sense` → `P_Top_Canopy` | Press-fit between internal canopy rails | USB-C, microSD slot, and U.FL Wi-Fi antenna exit **rear (`-Y`)** through the 18×11.5 mm cutout (accessible without removing canopy); camera ribbon exits front (`+Y`). |
| **3c** | `P_Top_Canopy` → `P_Frame_Main` pillars | **4× `M2×8` SHCS** (1.5 mm hex) | Drop screws down corner access bores into pillar inserts. |
| **4a** | `P_Camera_Mount` + OV2640 → `P_Top_Canopy` | **2× `M2×6` SHCS** + **2× `M2` flat washers** | Seat OV2640 module into 10° downward pocket; bolt bracket to canopy front deck. |
| **4b** | 4× `Gemfan 2512` Props + `2S 650mAh` LiHV | Press-fit 1.5 mm shafts; strap battery | Verify CW on M1/M4 and CCW on M2/M3. Slide battery to center CG on X/Y origin. |

**Total Fasteners: 16× `M2×4`, 4× `M2×6`, 8× `M2×8`, 4× `M3×8` SHCS + 8× `M2` flat washers + 4× `M3` flat washers.**

---

## 4. Flashing XIAO ESP32S3 Sense (Arduino IDE — Exact Settings)

1. Unplug the 2S LiHV battery. Connect USB-C directly to the **XIAO ESP32S3 Sense**.
2. In **Arduino IDE** (`File → Preferences`), add Board Manager URL:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. Install board package **esp32 by Espressif Systems** (`>= 2.0.14` or `3.x`).
4. Install library via Library Manager: **Adafruit VL53L1X** (accept dependencies).
5. Open `firmware/drone_scanner/drone_scanner.ino` and set **Tools** to these **exact** values:
   - **Board:** `XIAO_ESP32S3`
   - **USB CDC On Boot:** `Enabled`
   - **PSRAM:** `OPI PSRAM` *(required for UXGA JPEG buffer)*
   - **Partition Scheme:** `Default 4MB with spiffs` (or `8M with spiffs`)
   - **Port:** Select the XIAO COM port
6. Click **Upload**. Open Serial Monitor @ `115200 baud` and confirm:
   `[OK] VL53L1X ToF initialized`, `[OK] microSD mounted`, `[OK] OV2640 camera ready (UXGA)`.

---

## 5. Pre-Flight & Room Scan Procedure

1. Power on **RadioMaster Pocket** (throttle at 0, `AUX1` disarmed, `AUX2` off).
2. Plug in 2S LiHV battery on a flat floor (keep still 2 s for gyro calibration).
3. Flip `AUX1` to arm, hover 0.8–1.5 m off the floor, and flip `AUX2` high to start 2 Hz JPEG + ToF capture.
4. Fly slowly around the room perimeter (~0.3–0.5 m/s) keeping walls 1.0–2.5 m ahead with 70%+ frame overlap.
5. Land, flip `AUX2` off, disarm `AUX1`, and either:
   - Pull the microSD card into your laptop, **or**
   - Connect to Wi-Fi AP `IndoorScan-25` (pass `scan1234`) and browse `http://192.168.4.1`.
6. Run the 3D wall reconstruction pipeline on your RTX 4060 laptop:
   ```bash
   pip install -r pipeline/requirements.txt
   python pipeline/reconstruct_walls.py --scan_dir ./scan_0001 --out_dir ./out_room
   ```
