# IndoorScan-25 (Rev 5) — Generative Organic Hover-Assisted Indoor 3D-Scanning Drone

A 2.5" ducted, all-PLA, **SIMP topology-optimized** indoor 3D-scanning quadcopter powered by **ArduPilot** (`SpeedyBee F405 AIO 40A`) + **MicoAir MTF-01** optical-flow/8m-LiDAR hover-hold and a **Seeed XIAO ESP32S3 Sense** camera/MAVLink logger.

![IndoorScan-25 Rev 5 render](docs/assembly_iso.png)

---

## What's New in Rev 5
Full numbers: [docs/ENGINEERING_ANALYSIS.md](docs/ENGINEERING_ANALYSIS.md).
- **17 g lighter.** New I-section duct walls, deeper spokes and an open battery tray. Take-off mass is about 204 g, down from 221 g.
- **Stronger where it broke.** A 20 g corner drop peaked above PLA strength on Rev 4 (SF 0.93). Rev 5 is at SF 1.07, and belly drops went from SF 5.4 to 11.6.
- **Less vibration.** Gyro noise at hover rpm falls about 3x in simulation.
- **Hover-hold can work now.** The stock ArduPilot download for this board has optical flow removed. Use the build in [firmware/ardupilot](firmware/ardupilot).
- **Scans get pose and range.** The old telemetry settings never sent range to the camera board.
- **2-blade 65 mm props.** About 2.9 min of hover per pack. The 2512 3-blade gives about 2.1 min. The old 5 to 6 min figure was wrong.
- **Failsafes land** instead of climbing (RTL).

## Design
- All-PLA, four printed parts on one 256 x 256 mm plate, no supports, about 102 g and about 3 h 45 min.
- Snap-fit canopy, camera clip, flow sensor, battery tray and receiver. Only the motors and flight controller are bolted: 20 bolts, 4 inserts, 4 washers.
- 14/14 CAD interference checks pass with 0.000 mm3 overlap.
- Layout started from a SIMP topology study (scripts/run_topopt.py, run on Rev 4).

---

## SIMP Topology Optimization & Exploded Assembly

| SIMP Topology Optimization (DTU 88-Line Multi-Load) | Exploded Assembly (5 Snap-Fits + 20 Bolts / 4 Inserts) |
|---|---|
| ![SIMP Topology Optimization](docs/topology_optimization.png) | ![Exploded Assembly](CAD/Assembly_Exploded.png) |

---

## Photo-Based Pad-to-Pad Wiring Schematic

![Photo-Based Pad-to-Pad Wiring](docs/electronics_wiring_photo.png)

Full UART map (`UART3` MTF-01, `UART5` XIAO ESP32S3 MAVLink v2, `UART6` HappyModel EP2 CRSF), ArduPilot `indoorscan25_hover.param` setup, and `SERIAL_PASS2` MTF-01 configuration are in [`docs/WIRING.md`](docs/WIRING.md).

---

## Consolidated BOM & Shipping Summary (prices checked Dec 20, 2026; props Dec 27)

Full line-item table in [`CAD/BOM.csv`](CAD/BOM.csv). Reputable US/official vendors only (no AliExpress/Banggood/Temu).

| Vendor | Items | Subtotal | Est. Shipping | Notes |
|---|---|---:|---:|---|
| **Pyrodrone** | SpeedyBee F405 40A AIO ($71.99) + 2× Tattu 3S 550mAh LiHV XT30 ($26.78) | $98.77 | $6.99 | US flagship FPV store (CA) |
| **RaceDayQuads** | 4× T-Motor M1103 8000KV ($71.96) + HappyModel EP2 TCXO ($21.99) + Gemfan 65mm 2-blade 8-pk ($2.99) + RDQ 180mm Kevlar Straps 3-pk ($6.99) | $103.93 | $5.99 | US flagship FPV store (FL); **free >$199** |
| **Amazon (Seeed Official)** | Seeed XIAO ESP32S3 Sense ($29.99) + Patriot 32GB microSDHC ($10.99) + 63/37 0.8mm Solder ($8.99) | $49.97 | $0.00 | Free shipping >$35 / Prime |
| **MicoAir Official Store** | MicoAir MTF-01 Optical Flow + 8m LiDAR ($22.90) | $22.90 | $6.00 | Official manufacturer store |
| **Finn's Inventory (Owned)** | 4× PLA parts, 16× M2×4, 4× M2×8, 4× M2 washers, 4× M2×4×3.2 inserts, Dupont wires, Q-Ming iron + M2 tip | $0.00 | $0.00 | Verified vs `hardware-tracker` |
| **Core Drone All-In Total** | **All core drone parts + shipping (pre-tax)** | **$275.57** | **$18.98** | **All-In: $294.55** |

*Optional Ground Support (skip if already owned):* RadioMaster Pocket ELRS Mode 2 ($71.50) + ISDT PD60 60W USB-C Charger & XT60→XT30 adapter ($15.98) = **$87.48** (consolidating with RaceDayQuads brings RDQ to $191.41 — add about $8 to cross $199 and drop RDQ shipping to $0.00).

---

## Repository Structure (SolidWorks-Ready Layout)

```
indoor-scan-drone/
├── CAD/
│   ├── IndoorScanDrone_Assembly.step      # Top-level assembly (Printed Parts, Electronics, Bolts-Nuts-Washers, Heat Inserts)
│   ├── IndoorScanDrone_P2S_PLA_0.4.3mf    # Single-plate Bambu P2S PLA print plate (4 parts, 0 supports)
│   ├── Assembly_Exploded.png              # Exploded snap-fit + hardware callout diagram
│   ├── BOM.csv                            # Consolidated vendor BOM with shipping
│   └── Parts/                             # 16 individual metric STEP files
├── docs/
│   ├── ENGINEERING_ANALYSIS.md            # Loads, vibration, power, heat, what changed and why
│   ├── ASSEMBLY.md                        # Concise print & 6-step snap-fit assembly guide
│   ├── WIRING.md                          # Pad-to-pad wiring, UART map & ArduPilot flashing
│   ├── assembly_iso.png                   # 3/4 studio hero + SIMP bionic core render
│   ├── assembly_steps.png                 # 6-step snap-fit flow + single-plate P2S layout
│   ├── topology_optimization.png          # 4-panel SIMP optimization & stiffness/mass trade
│   └── electronics_wiring_photo.png       # Real-board photo pad-to-pad schematic
├── firmware/
│   ├── ardupilot/                         # ArduCopter build with optical flow, params, flash steps
│   ├── test/                              # Host test for the MAVLink parser
│   └── drone_scanner/drone_scanner.ino    # XIAO ESP32S3 Sense JPEG + MAVLink v2 logger
├── pipeline/
│   └── reconstruct_walls.py               # Photogrammetry + metric LiDAR wall/mesh pipeline
├── analysis/                              # FEA and performance scripts, results
└── scripts/
    ├── run_topopt.py                      # Reproducible 120x120 DTU SIMP topology optimizer
    ├── generate_cad.py                    # Parametric Rev 5 build123d CAD + 3MF generator
    └── render_cad.py                      # Studio STL renderer
```
