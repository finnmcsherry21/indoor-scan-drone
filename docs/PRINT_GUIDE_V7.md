# IndoorScan-30 V7 — Bambu Lab P2S Print Guide (PLA Only)

## Print Plate
- **File:** `CAD/Print_3MF/IndoorScanDrone_Plate01_P2S_PLA_0.4_V7.3mf` (also copied at `CAD/IndoorScanDrone_Plate01_P2S_PLA_0.4_V7.3mf`)
- **Printer / Bed:** Bambu Lab P2S (256 × 256 mm), 0.4 mm nozzle, Textured PEI plate
- **Material:** Bambu PLA Basic (dried at 50 °C if humid; ~103.2 g total sliced mass, ~106 g with coupon)
- **Supports:** **NONE (0 supports)** — every part sits flat on Z = 0, overhangs ≤ 45°, bridges ≤ 18 mm.

## Per-Part Settings & Orientation

| Part | Orientation | Walls | Infill | Layer H | Notes |
|---|---|---:|---:|---:|---|
| `P_Frame_Main_V7` | Flat on Z=0 (bottom down) | 4 | 25% Gyroid | 0.20 mm | 1.35 mm duct walls print solid (3×0.45 mm). Add painted mouse-ears on outer duct base if room <20 °C. |
| `P_Top_Canopy_V7` | **Roof-down** (inverted 180°) | 3 | 15% Gyroid | 0.20 mm | Eliminates interior ceiling overhang; 45° louvers & rear arch print support-free. |
| `P_Battery_Tray_V7` | Flat belly skid on Z=0 | 4 | 25% Gyroid | 0.20 mm | 4 snap latches grow vertically; 45° diamond side windows print clean. |
| `P_Camera_Clip_V7` | Flat U-profile on Z=0 | 3 | 100% | 0.20 mm | Flexible XY-plane compliant arms. |
| `P_Calibration_Coupon_V7` | Flat on Z=0 | 4 | 25% Gyroid | 0.20 mm | **Print FIRST!** Test M2×4×3.2 brass insert in 3.1/3.2/3.3 mm holes and M2×8 air-gap clearance in 2.6 mm hole; tune XY hole compensation in Bambu Studio if needed. |

## Slicer Notes
- **Seam position:** Aligned / Back (keep seams off FC M2 insert bores and snap-latch faces).
- **Cooling:** 0% fan for first 3 layers, then 100% PLA cooling.
- **No FDM shrinkage baked into CAD:** All holes are modeled at nominal hardware size (`Ø3.20 mm` for M2×4×3.2 heat-set inserts, `Ø2.60 mm` air-gap for M2 motor screws).
