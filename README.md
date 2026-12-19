# IndoorScan-25 (Rev 3) — Hover-Assisted ArduPilot 3D-Scanning Drone

An all-PLA, zero-support 2.5" ducted indoor scanning quadcopter powered by **ArduPilot Copter** (**SpeedyBee F405 AIO 40A**) and a **MicoAir MTF-01** optical-flow + 8 m LiDAR module for rock-solid GPS-denied indoor hover/Loiter hold, paired with a **Seeed Studio XIAO ESP32S3 Sense** (Arduino IDE) camera companion streaming MAVLink v2 poses for metric 3D wall and room mesh reconstruction—and ready for future autonomous room-sweeping without rebuilding the airframe.

![IndoorScan-25 Rev 3 Isometric CAD](docs/assembly_iso.png)

## Key Specifications (Verified Against Primary Official Docs)

| Parameter | Value |
|---|---|
| Class / Wheelbase | 2.5" Ducted Cinewhoop — **128 mm** diagonal wheelbase (162.5 × 162.5 × 67 mm) |
| Flight Controller / ESC | **SpeedyBee F405 AIO 40A** (ArduPilot `SpeedyBeeF405AIO`, 25.5×25.5 mm, 3–6S, USB-C, 5V 2A BEC) |
| Indoor Hover-Hold Sensor | **MicoAir MTF-01** (PMW3901 42° Optical Flow + 8 m ToF LiDAR, UART3 `SERIAL3`, connector forward) |
| RC Receiver | **HappyModel EP2 TCXO 2.4 GHz ELRS** (CRSF on UART6 `SERIAL6`) |
| Companion & Camera | **Seeed XIAO ESP32S3 Sense** (OV2640 2 MP @ 10° down tilt + microSD + Wi-Fi AP, MAVLink v2 on UART5 `SERIAL5`) |
| Propulsion & Power | 4× T-Motor M1103 8000KV (4-hole Ø9 mm) + Gemfan 2512 2.5" props + Tattu 3S 550mAh LiHV (XT30) |
| Airframe & Weight | **100% PLA** (~56 g, Bambu P2S 0.4 mm, **0 supports**), **~158 g AUW** (~4.0:1 T/W on 3S) |

---

## Photo-Based Pad-to-Pad Wiring Guide

![Rev 3 Photo-Based Wiring Guide](docs/electronics_wiring_photo.png)

---

## Exploded Assembly & Hardware Callouts

![Exploded Assembly](CAD/Assembly_Exploded.png)

### Explicit Bolts, Washers & Heat-Set Inserts (100% Already in Finn's Inventory)

| Type | Part | Qty | CAD Hole (Nominal) | Exact Location |
|---|---|---:|---|---|
| **Bolt** | `M2×4` SHCS (DIN912) | 16 | Ø2.00 mm | 4× T-Motor M1103 motors (4/motor, Ø9.0 mm pattern) |
| **Bolt** | `M2×6` SHCS (DIN912) | 6 | Ø2.00 mm | MicoAir MTF-01 (4×) + `P_Camera_Mount` (2×) |
| **Bolt** | `M2×8` SHCS (DIN912) | 8 | Ø2.00 mm | SpeedyBee F405 AIO FC (4×) + `P_Top_Canopy` pillars (4×) |
| **Bolt** | `M3×8` SHCS (DIN912) | 4 | Ø3.00 mm | `P_Battery_Tray` / landing skids to frame belly (4×) |
| **Washer** | `M2` Flat Washer | 10 | — | Under FC (4×), MTF-01 (4×), and Camera Mount (2×) heads |
| **Washer** | `M3` Flat Washer | 4 | — | Under Battery Tray (4×) heads |
| **Heat Insert** | `M2×4×3.2` Brass | 14 | **Ø3.20 × 5.0 mm** | FC (4×), Canopy pillars (4×), MTF-01 nose (4×), Cam deck (2×) |
| **Heat Insert** | `M3×4×4.2` Brass | 4 | **Ø4.20 × 5.0 mm** | Battery Tray belly mounts on `P_Frame_Main` (4×) |

---

## Bill of Materials Summary

Full line-item BOM with verified live links: [`CAD/BOM.csv`](CAD/BOM.csv) (cross-checked against `finnmcsherry21/hardware-tracker`).

| Category | Status | Est. Cost (USD) | Items |
|---|---|---:|---|
| **Drone Electronics, Propulsion, 2× 3S Batteries, microSD, Solder** | **Buy** | **$239.58** | SpeedyBee F405 AIO 40A ($55.99), MicoAir MTF-01 ($22.90), HappyModel EP2 ELRS ($21.99), 4× T-Motor M1103 8000KV ($71.96), Gemfan 2512 8-pk ($3.99), XIAO ESP32S3 Sense ($19.99), 2× Tattu 3S 550mAh LiHV ($26.78), 32 GB microSD ($7.99), Solder + Strap ($7.99) |
| **Ground Support (skip if owned)** | **Buy (Optional)** | **$87.48** | RadioMaster Pocket ELRS M2 ($71.50) + ISDT PD60 2–4S USB-C Charger & XT30 Adapter ($15.98) |
| **PLA Parts, All 34 Bolts, 14 Washers, 18 Heat Inserts, Wires, Tools** | **Have** | **$0.00** | 4× PLA parts on Bambu P2S, all M2/M3 SHCS + washers + INCLY inserts, Dupont leads, USB-C cable, Q-Ming iron + tips |

---

## Repository Structure (SolidWorks-Compatible CAD Layout)

```text
indoor-scan-drone/
├── CAD/
│   ├── IndoorScanDrone_Assembly.step       # Full hierarchical STEP (Printed Parts, Electronics, Bolts-Nuts-Washers, Heat Inserts)
│   ├── IndoorScanDrone_P2S_PLA_0.4.3mf     # Ready-to-print Bambu P2S PLA plate (0 supports, all 4 parts flat)
│   ├── Assembly_Exploded.png               # Labeled exploded view with hardware callouts
│   ├── BOM.csv                             # Complete Have/Buy BOM with verified live URLs
│   └── Parts/                              # All 20 individual metric STEP part files (P_*, E_*, H_*)
├── docs/
│   ├── electronics_wiring_photo.png        # High-res photo-based pad-to-pad wiring guide (real boards)
│   ├── ASSEMBLY.md                         # Concise P2S print, 225 °C insert, bolt & Arduino IDE guide
│   ├── WIRING.md                           # Zero-conflict UART map, pinout & ArduPilot/MTF-01 setup
│   ├── electronics_schematic.png / .svg    # High-res Rev 3 wiring schematic
│   ├── assembly_iso.png                    # Isometric CAD hero render
│   └── assembly_steps.png                  # 4-step visual assembly guide
├── firmware/
│   ├── ardupilot/indoorscan25_hover.param  # Ready-to-load ArduPilot Copter GPS-denied Loiter/OpticalFlow params
│   └── drone_scanner/drone_scanner.ino     # XIAO ESP32S3 Sense MAVLink v2 + UXGA JPEG + SD + Wi-Fi AP
├── pipeline/
│   ├── reconstruct_walls.py                # COLMAP SfM/MVS + MTF-01 metric scaling + Open3D RANSAC wall/mesh export
│   └── requirements.txt
└── scripts/
    ├── generate_cad.py                     # Parametric build123d CAD & 3MF generator
    ├── render_cad.py                       # Depth-sorted 3D CAD renderer
    └── generate_schematic.py               # Wiring schematic generator
```

---

## Quickstart

1. **Print:** Open [`CAD/IndoorScanDrone_P2S_PLA_0.4.3mf`](CAD/IndoorScanDrone_P2S_PLA_0.4.3mf) in Bambu Studio (PLA, 0.20 mm, 4 walls, 25% gyroid, **supports OFF**).
2. **Assemble & Wire:** Follow [`docs/ASSEMBLY.md`](docs/ASSEMBLY.md) and [`docs/WIRING.md`](docs/WIRING.md).
3. **Flash:** Load ArduCopter `SpeedyBeeF405AIO` + [`firmware/ardupilot/indoorscan25_hover.param`](firmware/ardupilot/indoorscan25_hover.param) in Mission Planner, set MTF-01 to `Mav_APM` via `SERIAL_PASS2 = 3`, and upload `firmware/drone_scanner/drone_scanner.ino` via Arduino IDE.
4. **Reconstruct Walls & Meshes:**
   ```bash
   pip install -r pipeline/requirements.txt
   python pipeline/reconstruct_walls.py --scan_dir ./scan_0001 --out_dir ./out_room
   ```
