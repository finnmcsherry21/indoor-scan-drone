# IndoorScan-30 — V7 (Confidence Pass Complete)

Current passing version: **V7** (previous V5 & V6 files preserved untouched).
**Confidence:** 45% (V6) → **88%** (V7).

![Assembly V7](CAD/Assembly_V7.png)

## Key V7 Upgrades
- **Propulsion & Hover Time:** 4× T-Motor F1404 3800KV + Gemfan Hurricane 3018-2 (3.0" bi-blade) + Tattu R-Line V5 3S 850 mAh LiPo. Cuts hover power from 104 W to **59.9 W** and raises 80% DoD hover time from **2.9 min to 7.6 min** (2.6×; 15+ min across 2 packs) with **3.96× T/W**.
- **Thermal-Isolation Motor Mounts:** 3.0 mm Nylon 6/6 spacer stack above PLA + 1.0 mm Nylon 6/6 washer below + `Ø2.60 mm` air-gap bores around M2×8 screws (zero metal-to-PLA contact). PLA motor pad stays at **32.5 °C** in hover (+17.5 K margin below 50 °C) and **40.7 °C** even at a 70 °C worst-case motor case (+9.3 K margin).
- **Structural & Tolerance Fixes:** Reinforced 6.6 mm front tie-arch cuts 20 g corner-drop stress from 32.7 MPa (SF 1.07) to **15.8 MPa (SF 2.21×)**. Radial prop tip clearance increased to **2.50 mm** (3.8× margin over 20 g deflection). FC blind insert hole deepened 6.0 → 7.0 mm (fixing -0.15 mm WC bottoming to +0.85 mm WC clearance).
- **Single-Plate Bambu P2S Print:** All 5 parts (including fit-calibration coupon) fit on ONE 256×256 mm P2S PLA plate with **0 supports** and **0.0000 mm³** assembly interference.

## V7 Deliverables
| Deliverable | Path |
|---|---|
| Grouped Assembly STEP | [CAD/IndoorScanDrone_Assembly_V7.step](CAD/IndoorScanDrone_Assembly_V7.step) |
| Individual Printed Parts | `CAD/Parts/P_*_V7.step` (5 parts) |
| Single-Plate P2S PLA .3mf | [CAD/Print_3MF/IndoorScanDrone_Plate01_P2S_PLA_0.4_V7.3mf](CAD/Print_3MF/IndoorScanDrone_Plate01_P2S_PLA_0.4_V7.3mf) |
| Assembly & Exploded Renders | [CAD/Assembly_V7.png](CAD/Assembly_V7.png), [CAD/Assembly_Exploded_V7.png](CAD/Assembly_Exploded_V7.png) |
| BOM (Buy-sorted, inventory-checked) | [CAD/BOM_V7.csv](CAD/BOM_V7.csv) (Core Buy: $324.86; 5 Have lines) |
| Full Mechanical Review & FEA | [docs/ANALYSIS_v7.md](docs/ANALYSIS_v7.md), [docs/analysis_v7_summary.png](docs/analysis_v7_summary.png) |
| Photo-Based 2D Wiring Diagram | [docs/wiring_to_mcu_V8.png](docs/wiring_to_mcu_V8.png), [docs/wiring_to_mcu_V8.pdf](docs/wiring_to_mcu_V8.pdf) |
| IKEA-Style Assembly Guide PDF | [docs/ASSEMBLY_GUIDE_V7.pdf](docs/ASSEMBLY_GUIDE_V7.pdf) |
| Print Guide & Bring-Up Checklist | [docs/PRINT_GUIDE_V7.md](docs/PRINT_GUIDE_V7.md), [docs/BRINGUP_CHECKLIST_V7.md](docs/BRINGUP_CHECKLIST_V7.md) |
| ArduPilot V7 Parameters | [firmware/ardupilot/indoorscan30_v7_hover.param](firmware/ardupilot/indoorscan30_v7_hover.param) |
| XIAO ESP32S3 Companion Firmware | [firmware/drone_scanner/drone_scanner.ino](firmware/drone_scanner/drone_scanner.ino) (compiled cleanly) |
