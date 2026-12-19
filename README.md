# IndoorScan-25 — 2.5" Ducted Indoor 3D-Scanning Quadcopter

A lightweight, all-PLA 3D-printable 2.5" ducted cinewhoop built around a standard off-the-shelf Betaflight AIO flight controller, a **Seeed Studio XIAO ESP32S3 Sense** (Arduino IDE) camera companion, and a nadir **Adafruit VL53L1X** Time-of-Flight sensor to capture metric-scaled 3D wall and room meshes indoors.

![IndoorScan-25 Isometric CAD](docs/assembly_iso.png)

## Key Specifications

| Parameter | Value |
|---|---|
| Class / Wheelbase | 2.5" Ducted Cinewhoop — **128 mm** diagonal wheelbase (162.5 × 162.5 × 52 mm) |
| Propellers / Ducts | Gemfan 2512 2.5" tri-blade (Ø63.5 mm), Ø67.5 mm duct ID (**2.0 mm** radial tip clearance) |
| Flight Controller | BetaFPV F4 20A V1 2–3S AIO (F411 FC + 20A 4-in-1 ESC + Serial ELRS 2.4 GHz + 5V 3A + 9V 2A BEC, 26×26 mm, SH1.0 USB) |
| Companion & Camera | Seeed Studio XIAO ESP32S3 Sense (OV2640 2 MP @ 10° down tilt + microSD + Wi-Fi AP) |
| Metric Scale Sensor | Adafruit VL53L1X ToF (nadir, 30–4000 mm, I2C `0x29`) |
| Airframe Material | **100% PLA** (~54 g printed on Bambu Lab P2S, 0.4 mm nozzle, **zero supports**) |
| Estimated AUW / Thrust | **~135 g** AUW with 2S 650mAh LiHV (~3.1:1 thrust-to-weight, ~5–6 min indoor scan) |

---

## Exploded Assembly & Hardware Callouts

![Exploded Assembly](CAD/Assembly_Exploded.png)

### Explicit Bolts, Washers & Heat-Set Inserts (100% Already in Inventory)

| Type | Part | Qty | CAD Hole (Nominal) | Exact Location |
|---|---|---:|---|---|
| **Bolt** | `M2×4` SHCS (DIN912) | 16 | Ø2.00 mm | 4× T-Motor M1103 motors (4 per motor, Ø9.0 mm pattern, from bottom of 2.2 mm pad) |
| **Bolt** | `M2×6` SHCS (DIN912) | 4 | Ø2.00 mm | `P_Camera_Mount` (2×) + `VL53L1X` nadir ToF (2×) |
| **Bolt** | `M2×8` SHCS (DIN912) | 8 | Ø2.00 mm | `BetaFPV F4 20A AIO` FC (4×) + `P_Top_Canopy` pillars (4×) |
| **Bolt** | `M3×8` SHCS (DIN912) | 4 | Ø3.00 mm | `P_Battery_Tray` / landing skids to frame belly (4×) |
| **Washer** | `M2` Flat Washer | 8 | — | Under FC (4×), Camera Mount (2×), and ToF (2×) screw heads |
| **Washer** | `M3` Flat Washer | 4 | — | Under Battery Tray (4×) screw heads |
| **Heat Insert** | `M2×4×3.2` Brass | 12 | **Ø3.20 × 5.0 mm** | FC bosses (4×), Canopy pillars (4×), ToF bay (2×), Cam deck (2×) |
| **Heat Insert** | `M3×4×4.2` Brass | 4 | **Ø4.20 × 5.0 mm** | Battery Tray belly mounts on `P_Frame_Main` (4×) |

---

## Bill of Materials Summary

Full line-item BOM with verified live links: [`CAD/BOM.csv`](CAD/BOM.csv) (cross-checked against `finnmcsherry21/hardware-tracker`).

| Category | Status | Est. Cost (USD) | Items |
|---|---|---:|---|
| **Drone Electronics, Propulsion, 2× Batteries, microSD, Solder** | **Buy** | **$212.84** | BetaFPV F4 20A AIO ($65.99), 4× T-Motor M1103 8000KV ($71.96; *alt: BetaFPV 1103 4-pk ~$50*), Gemfan 2512 8-pk ($3.99), XIAO ESP32S3 Sense ($19.99), Adafruit VL53L1X ($14.95), 2× RDQ 2S 650mAh LiHV ($19.98), 32 GB microSD ($7.99), 63/37 Solder + Strap ($7.99) |
| **Ground Support (skip if owned)** | **Buy (Optional)** | **$112.49** | RadioMaster Pocket ELRS M2 ($71.50) + VIFLY ToothStor 2S USB-C Charger ($40.99) |
| **Printed Parts, All Bolts, Washers, Heat Inserts, Dupont Wires, Tools** | **Have** | **$0.00** | 4× PLA parts on Bambu P2S, 32× M2/M3 SHCS, 12× flat washers, 16× INCLY brass inserts, Dupont signal wires, USB-C cable, Q-Ming iron + INCLY tips |

---

## Repository Structure (SolidWorks-Compatible CAD Layout)

```text
indoor-scan-drone/
├── CAD/
│   ├── IndoorScanDrone_Assembly.step       # Full hierarchical STEP (Printed Parts, Electronics, Bolts-Nuts-Washers, Heat Inserts)
│   ├── IndoorScanDrone_P2S_PLA_0.4.3mf     # Ready-to-print Bambu P2S PLA plate (0 supports, all 4 parts flat)
│   ├── Assembly_Exploded.png               # Labeled exploded view with hardware callouts
│   ├── BOM.csv                             # Complete Have/Buy BOM with verified URLs
│   └── Parts/                              # All 19 individual metric STEP part files (P_*, E_*, H_*)
├── docs/
│   ├── ASSEMBLY.md                         # Concise P2S print, insert, bolt, and Arduino flashing guide
│   ├── WIRING.md                           # Pin-to-pin wiring table + Betaflight CLI paste block
│   ├── electronics_schematic.png / .svg    # High-res wiring schematic
│   ├── assembly_iso.png                    # Isometric CAD hero render
│   └── assembly_steps.png                  # 4-step visual assembly guide
├── firmware/
│   └── drone_scanner/drone_scanner.ino     # XIAO ESP32S3 Sense Arduino IDE sketch (MSP + VL53L1X + SD + Wi-Fi)
├── pipeline/
│   ├── reconstruct_walls.py                # COLMAP SfM/MVS + ToF metric scaling + Open3D RANSAC wall/mesh export
│   └── requirements.txt
└── scripts/
    ├── generate_cad.py                     # Parametric build123d CAD & 3MF generator
    ├── render_cad.py                       # 3D CAD renderer
    └── generate_schematic.py               # Wiring schematic generator
```

---

## Quickstart

1. **Print:** Open [`CAD/IndoorScanDrone_P2S_PLA_0.4.3mf`](CAD/IndoorScanDrone_P2S_PLA_0.4.3mf) in Bambu Studio (PLA, 0.20 mm, 4 walls, 25% gyroid, **supports OFF**).
2. **Assemble & Wire:** Follow [`docs/ASSEMBLY.md`](docs/ASSEMBLY.md) and [`docs/WIRING.md`](docs/WIRING.md).
3. **Flash:** Paste the Betaflight CLI block from `docs/WIRING.md` and upload `firmware/drone_scanner/drone_scanner.ino` via Arduino IDE.
4. **Reconstruct Walls & Meshes:**
   ```bash
   pip install -r pipeline/requirements.txt
   python pipeline/reconstruct_walls.py --scan_dir ./scan_0001 --out_dir ./out_room
   ```
   Outputs `room_metric_pointcloud.ply`, `walls_extracted.ply`, `walls_mesh.obj`, `walls_mesh.glb`, and `wall_plan_summary.json`.
