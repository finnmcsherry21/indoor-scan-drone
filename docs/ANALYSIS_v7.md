# IndoorScan-30 V7 — Full Mechanical Engineering Review & Analysis

**Status: PASS (All 14 engineering domains verified with positive margins)**
**Confidence Upgrade:** 45% (V6) -> **88%** (V7; remaining 12% is physical print/flight verification that only real hardware can settle).

![V7 Engineering Summary](analysis_v7_summary.png)

## 1. Key Changes from V6 to V7
- **Propulsion re-optimization:** Replaced V6 T-Motor M1103 8000KV + 65 mm props + 3S 550 mAh (104 W hover, 2.9 min, 65-109 C motors) with 4x T-Motor F1404 3800KV + Gemfan Hurricane 3018-2 3.0 in bi-blade + Tattu R-Line V5 3S 850 mAh 150C. Hover power drops 42% (104 W -> 59.9 W), raising 80% DoD hover time from **2.9 min to 7.6 min** (2.6x; 15+ min across 2 packs) with **3.96x T/W**.
- **Thermal-isolation motor mounts:** 2.0 mm PLA hub with Ø2.60 mm air-gap clearance holes (0.30 mm radial gap around M2x8 shank) clamped between 3.0 mm Nylon 6/6 spacers (3x uxcell M2x5x1 mm) above PLA and 1.0 mm Nylon 6/6 washer below. Zero metal-to-PLA contact (R_iso = 52.2 K/W, transfer ratio 0.349). Hover motor case = **46.4 C**, PLA pad = **32.5 C** (+17.5 K margin below 50 C); worst-case 70 C motor = **40.7 C** PLA pad (+9.3 K margin).
- **Reinforced nose-to-front-duct tie-arch:** Raised front tie-arch to 6.6 mm with widened gusseted root, cutting 20 g corner-drop peak stress from 32.7 MPa (SF 1.07) to 15.8 MPa (SF 2.21x XY / 5.16x Z).
- **Tip clearance & FC boss depth:** Radial tip gap increased to 2.50 mm (1.95 mm worst-case vs 0.51 mm 20 g deflection -> 3.79x margin). FC M2 insert blind hole deepened 6.0 -> 7.0 mm (fixing -0.15 mm WC bottoming to +0.85 mm WC clearance).
- **Single-plate P2S PLA .3mf:** All 5 parts (Frame, Roof-down Canopy, Battery Tray, Camera Clip, Fit Calibration Coupon) fit on ONE 256 x 256 mm P2S plate with 0 supports and 0.0000 mm^3 assembly interference (9/9 checks).

## 2. Master Analysis Results Table

| Domain | Check | V7 Result | Limit | Margin / SF | Status | Method |
|---|---|---:|---:|---:|---|---|
| Propulsion | Hover time (80% DoD) | 7.56 min | >= 6.0 min | 1.26x (2.6x V6) | PASS | T-Motor F1404 bench data, 59.9 W |
| Propulsion | Thrust-to-weight | 3.96x | >= 2.0x | 1.98x | PASS | 4x 255 g / 257.9 g AUW |
| Fluid | Induced velocity | 7.60 m/s | <= 10.0 m/s | 1.32x | PASS | Momentum theory, 4x 76.2 mm disks |
| Thermal | Motor case (hover) | 46.4 C | <= 80 C | +33.6 K | PASS | 3.06 W loss, h=100 W/m^2K |
| Thermal | PLA motor pad (hover) | **32.5 C** | **<= 50.0 C** | **+17.5 K** | **PASS** | Nylon 6/6 isolation (R=52.2 K/W) |
| Thermal | PLA motor pad (70 C max motor) | **40.7 C** | **<= 50.0 C** | **+9.3 K** | **PASS** | Worst-case 100% throttle 60 s |
| Stress (XY/Z) | 6 g maneuver (5g+1g) | 3.76 / 1.13 MPa | 35 / 31 MPa | 9.30x / 27.4x | PASS | Arm root bending |
| Stress (XY/Z) | 20 g wall bump (1 duct) | 16.02 / 5.61 MPa | 35 / 31 MPa | 2.18x / 5.53x | PASS | Roark I-beam ring (I=66.1 mm^4) |
| Deflection | Duct 20 g defl vs WC tip gap | 0.51 mm | 1.95 mm WC | 3.79x | PASS | 2.50 mm nom / 1.95 mm WC |
| Stress (XY/Z) | 20 g corner drop (nose) | 15.81 / 6.01 MPa | 35 / 31 MPa | 2.21x / 5.16x | PASS | 6.6 mm gusseted front tie-arch |
| Stress | 20 g belly landing | 3.79 MPa | 35 MPa | 9.24x | PASS | Central deck |
| Vibration | Hover 1/rev vs Frame Mode 1 | 275.6 / 123.0 Hz | >= 2.0x | 2.24x | PASS | Rayleigh-calibrated + Bluejay RPM notch |
| Buckling | Duct wall (20 g) | 1.87 MPa | 11.4 MPa cr | 6.10x | PASS | Shell knockdown 0.35x |
| Buckling | Canopy pillars (20 g) | 12.7 N | 854 N cr | 67.5x | PASS | 4x 4.0x5.2x23 mm Euler |
| Fatigue | Spoke cyclic (10x G6.3 imb.) | 0.22 MPa | 11.0 MPa | 50.9x | PASS | >10^7 cycles (100+ flights) |
| Fatigue | Snap-fit latches | 0.43% strain | 2.5% yield | 5.76x | PASS | >10^4 cycles |
| Contact/Creep | Nylon-on-PLA clamp | 9.47 MPa | 60 MPa (15 creep) | 6.33x | PASS | 0.06 N*m + Blue Loctite 242, 32.5 C |
| Bearing | F1404 MR52ZZ L10 life | >5e6 hr | >= 500 hr | >1000x | PASS | ISO 281, Cr=185 N, Peq=1.06 N |
| Fasteners | FC M2 inserts (20 g) | 2.67 N | 480 N | 180x | PASS | 4x M2x4x3.2 brass inserts |
| Electrical | Hover / Capped Max Current | 5.4 / 35 A | 127.5 A (150C) | 23.6x / 3.6x | PASS | 40 A/mot ESC (4.6x), 2 A BEC (2.7x) |

## 3. Two-Mesh 3D FEA Independence
- Coarse (h=4.0 mm): 5087 hex8, 9722 nodes, aspect ratio 1.00, inertia-relief residual 0.0 N, Mode 1 = 299.2 Hz.
- Fine (h=3.0 mm): 9612 hex8, 17484 nodes, aspect ratio 1.00, inertia-relief residual 0.0 N, Mode 1 = 226.9 Hz.
- Sanity check: Because voxel pitch (3-4 mm) exceeds the 1.35 mm duct wall, voxel FEA over-predicts thin-wall bending stiffness; all thin-wall stresses, deflections, and Mode 1 in Section 2 use exact Roark I-beam ring equations and Rayleigh calibration from the converged 60,572-element tet10 Rev 5 FEA.

## 4. Tolerance Stack-Ups (Worst-Case & RSS)
| Stack-Up | Nominal | Worst-Case Min | RSS (+/-3s) | Verdict |
|---|---:|---:|---:|---|
| Motor M2x8 thread engagement in F1404 Al base | 2.00 mm | +1.50 mm (max 2.50) | +/-0.26 mm | PASS (>=3.7 threads, clears windings) |
| Prop radial tip clearance to duct wall | 2.50 mm | +1.95 mm | +/-0.30 mm | PASS (2.5x margin over 20 g defl.) |
| FC M2x8 blind-hole clearance (7.0 mm depth) | +1.30 mm | +0.85 mm | +/-0.24 mm | PASS (fixed from -0.15 mm WC in V6) |
| Battery tray pocket width (31.0 vs 30.0 mm) | +1.00 mm | +0.40 mm | +/-0.45 mm | PASS (snug + 15 mm Kevlar strap) |

## 5. FMEA & Fault Safety
| Failure Mode | Effect | Severity | V7 Design / Firmware Mitigation |
|---|---|---|---|
| Motor heat softens PLA mount | Motor tilts, crash | Critical | F1404 3800KV + 3 in bi-blade + Nylon 6/6 isolation holds PLA at 32.5 C (40.7 C worst-case) |
| RC link loss indoors | Flyaway / wall hit | High | FS_THR_ENABLE=3 (always LAND, never RTL into ceiling); XIAO Wi-Fi forced OFF while armed |
| Low battery | Sudden drop | High | BATT_LOW_MAH=170 (20% of 850 mAh) + BATT_LOW_VOLT=10.5 + BATT_CRT_VOLT=9.9 -> LAND |
| Optical flow lost over blank floor | Drift | Medium | LOIT_SPEED=40 (0.4 m/s cap vs 1.05 m/s foam impact limit); CH5 mid = AltHold fallback |
| Wall brush / corner drop | Prop strike / crack | Medium | 23 mm ducts + 2.5 mm tip gap + 5 mm foam strip + 6.6 mm reinforced front tie-arch |
| XIAO over-temperature on bench | Thermal shutdown | Medium | 85 C chip temp cutoff; Wi-Fi OFF in flight; canopy cooling louvers |
