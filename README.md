# IndoorScan-25 (Rev 4) — Generative Organic Hover-Assisted Indoor 3D-Scanning Drone

A 2.5" ducted, all-PLA, **SIMP topology-optimized** indoor 3D-scanning quadcopter powered by **ArduPilot** (`SpeedyBee F405 AIO 40A`) + **MicoAir MTF-01** optical-flow/8m-LiDAR hover-hold and a **Seeed XIAO ESP32S3 Sense** camera/MAVLink logger.

![IndoorScan-25 Rev 4 Hero Render](docs/assembly_iso.png)

---

## What's New in Rev 4
- **Real Python SIMP Topology Optimization (`scripts/run_topopt.py`):** 120×120 Q4 plane-stress DTU SIMP multi-load solver (4G motor thrust, 15 N drywall duct bump, yaw/pitch shear) in Bambu PLA Basic (`E = 2750 MPa`). Cut **-64.0% active-domain mass** (-31.6% overall frame area) while retaining **77.4% stiffness** (**1.13× specific stiffness gain**), directly driving the curved bionic side arches, rear parabolic arch, tapered X-truss arms, and organic lightening pockets.
- **Sleek Organic Aesthetics + Zero-Support FDM Printability:** Sculpted DJI-Avata/Cinebot-inspired aerodynamic ducts, lofted 45°-compliant teardrop canopy with chevron cooling louvers, integrated 10°-downward camera nose fairing, and contoured belly landing skids — **all 4 parts print flat at `Z = 0` on ONE single 256 × 256 mm Bambu P2S plate with supports OFF** (~77.4 g PLA).
- **Toolless Snap-Fit Architecture (-41% Bolts, -78% Inserts):** Cut hardware from **34 bolts / 18 heat-set inserts / 14 washers** down to **20 bolts / 4 inserts / 4 washers** (only the 4 motors and FC stay bolted; canopy, camera clip, armored MTF-01 bay, battery tray + strap, and EP2 RX are 100% toolless snap-fits).
- **14/14 Solid Interference Checks:** `0.000 mm³` overlap across every printed part, snap-fit joint, and electronics envelope.
- **Consolidated Legit US/Official Vendor BOM:** All "Buy" parts verified live from **Pyrodrone**, **RaceDayQuads**, **Amazon (Seeed Official)**, and **MicoAir Official Store** with shipping factored in.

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

## Consolidated BOM & Shipping Summary (Verified Live Dec 20, 2026)

Full line-item table in [`CAD/BOM.csv`](CAD/BOM.csv). Reputable US/official vendors only (no AliExpress/Banggood/Temu).

| Vendor | Items | Subtotal | Est. Shipping | Notes |
|---|---|---:|---:|---|
| **Pyrodrone** | SpeedyBee F405 40A AIO ($71.99) + 2× Tattu 3S 550mAh LiHV XT30 ($26.78) | $98.77 | $6.99 | US flagship FPV store (CA) |
| **RaceDayQuads** | 4× T-Motor M1103 8000KV ($71.96) + HappyModel EP2 TCXO ($21.99) + Gemfan 2512 8-pk ($4.49) + RDQ 180mm Kevlar Straps 3-pk ($6.99) | $105.43 | $5.99 | US flagship FPV store (FL); **free >$199** |
| **Amazon (Seeed Official)** | Seeed XIAO ESP32S3 Sense ($29.99) + Patriot 32GB microSDHC ($10.99) + 63/37 0.8mm Solder ($8.99) | $49.97 | $0.00 | Free shipping >$35 / Prime |
| **MicoAir Official Store** | MicoAir MTF-01 Optical Flow + 8m LiDAR ($22.90) | $22.90 | $6.00 | Official manufacturer store |
| **Finn's Inventory (Owned)** | 4× PLA parts, 16× M2×4, 4× M2×8, 4× M2 washers, 4× M2×4×3.2 inserts, Dupont wires, Q-Ming iron + M2 tip | $0.00 | $0.00 | Verified vs `hardware-tracker` |
| **Core Drone All-In Total** | **All core drone parts + shipping (pre-tax)** | **$277.07** | **$18.98** | **All-In: $296.05** |

*Optional Ground Support (skip if already owned):* RadioMaster Pocket ELRS Mode 2 ($71.50) + ISDT PD60 60W USB-C Charger & XT60→XT30 adapter ($15.98) = **$87.48** (consolidating with RaceDayQuads brings RDQ to $192.91 — add one $7 spare pack to cross $199 and drop RDQ shipping to $0.00).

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
│   ├── ASSEMBLY.md                        # Concise print & 6-step snap-fit assembly guide
│   ├── WIRING.md                          # Pad-to-pad wiring, UART map & ArduPilot flashing
│   ├── assembly_iso.png                   # 3/4 studio hero + SIMP bionic core render
│   ├── assembly_steps.png                 # 6-step snap-fit flow + single-plate P2S layout
│   ├── topology_optimization.png          # 4-panel SIMP optimization & stiffness/mass trade
│   └── electronics_wiring_photo.png       # Real-board photo pad-to-pad schematic
├── firmware/
│   ├── ardupilot/indoorscan25_hover.param # Ready-to-load ArduPilot hover-hold params
│   └── drone_scanner/drone_scanner.ino    # XIAO ESP32S3 Sense JPEG + MAVLink v2 logger
├── pipeline/
│   └── reconstruct_walls.py               # Photogrammetry + metric LiDAR wall/mesh pipeline
└── scripts/
    ├── run_topopt.py                      # Reproducible 120x120 DTU SIMP topology optimizer
    ├── generate_cad.py                    # Parametric Rev 4 build123d CAD + 3MF generator
    └── render_cad.py                      # Studio STL renderer
```
