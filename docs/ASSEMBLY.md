# IndoorScan-25 (Rev 5) — Technical Assembly & Print Guide

**Rev 5:** same assembly as Rev 4. The frame and battery tray are new parts, so print those two again if you already printed Rev 4.

![6-Step Toolless Snap-Fit Assembly & Single-Plate P2S Layout](assembly_steps.png)

---

## 1. Single-Plate Bambu P2S Print Settings (`CAD/IndoorScanDrone_P2S_PLA_0.4.3mf`)

All 4 parts (`P_Frame_Main`, `P_Top_Canopy`, `P_Battery_Tray`, `P_Camera_Clip`) are watertight, oriented flat on `Z = 0`, and occupy `X = 15.4–237.2 mm`, `Y = 27.6–223.8 mm` on one `256 × 256 mm` plate.

| Setting | Value | Notes |
|---|---|---|
| Material | Bambu PLA Basic | ~102 g total, about 3 h 45 min (sliced) |
| Nozzle / Layer Height | 0.40 mm / 0.20 mm | 0.45 mm line width |
| Wall Loops (Perimeters) | **4 walls** | Structural stiffness comes from walls, not infill |
| Infill | **25% Gyroid** | Balanced stiffness & low warp |
| Supports | **OFF (0 supports)** | All overhangs ≤ 45° + short ≤ 18 mm flat bridges |
| Brim | **OFF** (or painted mouse ears if bed is cold) | Flat bed faces with 45° entry chamfers |
| XY Hole Compensation | Use your tuned PLA value (typ. +0.05 to +0.10 mm) | All CAD bores are exact nominal (`Ø2.00`, `Ø3.20`) |

---

## 2. Hardware Reduction Summary (Rev 3 to Rev 4, unchanged in Rev 5)

| Joint | Rev 3 | Rev 4 | Notes |
|---|---|---|---|
| 4× T-Motor M1103 8000KV | 16× M2×4 SHCS | **16× M2×4 SHCS** | Kept bolted (vibration/thrust critical) |
| SpeedyBee F405 AIO 40A FC | 4× M2×8 + 4× M2W + 4× M2 Ins | **4× M2×8 + 4× M2W + 4× M2 Ins** | Kept bolted (IMU vibration isolation) |
| `P_Top_Canopy` | 4× M2×8 + 4× M2 Ins | **4× Toolless Snap Latches** | Squeeze & lift in 2 s; 45° rear arch |
| OV2640 10° Camera Mount | 2× M2×6 + 2× M2W + 2× M2 Ins | **Integrated Hood + `P_Camera_Clip`** | XY-plane flex U-clip (0 bolts) |
| MicoAir MTF-01 Flow/LiDAR | 4× M2×6 + 4× M2W + 4× M2 Ins | **Armored Nose Cradle + 2 Clips** | 2 locating pins + 2 compliant clips |
| `P_Battery_Tray` + Skids | 4× M3×8 + 4× M3W + 4× M3 Ins | **4× Snap Tabs + 15 mm Strap** | Kevlar/Velcro strap backs up landing loads |
| HappyModel EP2 ELRS RX | Tape / zip-tie | **Built-in Rear Slide-In Slot** | Ceramic antenna upright, 0 tape |
| **TOTALS** | **34 bolts / 18 inserts / 14 washers** | **20 bolts / 4 inserts / 4 washers** | **-41% bolts, -78% inserts, -71% washers** |

---

## 3. Concise Technical Assembly Sequence

1. **Press 4× Brass Heat-Set Inserts (ONLY 4 on the whole drone!):**
   - Set Q-Ming iron to **225 °C** with M2 tip.
   - Press `4× M2×4×3.2` inserts flush into the 4 diamond FC bosses on `P_Frame_Main` (`25.5 × 25.5 mm`, `R = 18.031 mm`, `Ø3.20 × 6.0 mm` blind holes). Let cool 60 s.
2. **Bolt Motors (16× M2×4 SHCS):**
   - Mount 4× T-Motor M1103 8000KV from underside using `4× M2×4` per motor (`Ø9.0 mm` 4-hole pattern, `Ø4.80 mm` circlip clearance). Tighten to about 0.06 N·m, two fingers on the short end of the key: more crushes the PLA. Recheck all 16 after each of the first five flights, because PLA creeps when the motors are hot. Route motor leads along the diagonal X-truss arms toward the center FC bay.
3. **Wire & Bolt SpeedyBee F405 AIO 40A (4× M2×8 SHCS + 4× M2 Washers):**
   - Solder all UART/power harnesses per [`docs/WIRING.md`](WIRING.md) (MTF-01 → `UART3 T3/R3`, XIAO ESP32S3 → `UART5 T5/R5`, HappyModel EP2 → `UART6 R6/T6 + 4V5`, motors → `M1–M4`).
   - Mount FC with USB-C facing rear (`-Y`) using `4× M2×8` + `4× M2` flat washers into the 4 brass inserts. Snug gently (do not crush silicone grommets).
4. **Snap-In MicoAir MTF-01 & Slide-In HappyModel EP2 (0 Bolts):**
   - Drop MTF-01 into the armored front nose bay with its **4-pin connector facing forward (`+Y`)**, aligning its `Ø2.5 mm` holes onto the 2 floor locating pins until the front/rear compliant clips click over the top housing. Confirm the nadir optical/LiDAR window is unobstructed.
   - Slide HappyModel EP2 into the rear center retention slot (`Y = -25.5 mm`) with the ceramic tower antenna facing straight up (`+Z`).
5. **Snap-On `P_Battery_Tray` & Thread 15 mm Strap (0 Bolts):**
   - Align the 4 upward snap tabs on `P_Battery_Tray` with the 4 belly slots on `P_Frame_Main` (centered at `Y = -7.0 mm` for `(0, 0)` CG) and press firmly until all 4 barbs click onto the deck ledges.
   - Thread the 15 mm Kevlar/Velcro battery strap through the twin frame slots and belly recess channel around the tray + 3S 550mAh LiHV pack.
6. **Snap-In Camera, XIAO, Canopy & Props (0 Bolts):**
   - Seat OV2640 into the 10°-downward canopy nose hood and snap `P_Camera_Clip` behind it.
   - Slide Seeed XIAO ESP32S3 Sense onto the internal canopy rails (USB-C & microSD facing rear `-Y` arch) and connect the camera ribbon.
   - Press `P_Top_Canopy` straight down onto `P_Frame_Main` until all 4 side latches click into the skirt catch windows.
   - Press-fit the Gemfan 65 mm 2-blade props (**Props-In** matching ArduPilot `FRAME_TYPE = 12` BetaflightX): **M1/M4 CW, M2/M3 CCW** (same as WIRING.md). Check the 1.25 mm tip gap all the way round.

---

## 4. Flashing & Hover-Hold Verification
Follow [`docs/WIRING.md`](WIRING.md):
1. Flash the ArduCopter build in [firmware/ardupilot](../firmware/ardupilot) (not the stock download) and load `firmware/ardupilot/indoorscan25_hover.param`.
2. Configure MicoAir MTF-01 to `Mav_APM` via `SERIAL_PASS2 = 3` (no USB-TTL adapter needed).
3. Flash `firmware/drone_scanner/drone_scanner.ino` to Seeed XIAO ESP32S3 Sense in Arduino IDE (`PSRAM: OPI PSRAM`).
4. Verify `Loiter` / `AltHold` indoor hover lock and run `pipeline/reconstruct_walls.py` on the microSD capture folder.

## 5. First flights
1. Props off: motor test each motor, check direction against the table in WIRING.md. Check that rangefinder1 and opt_qua change in Mission Planner's Status tab when you move the drone over a textured floor.
2. Put 5 mm self-adhesive foam strips on the outer duct faces. A bare duct hitting a wall square at 0.53 m/s reaches PLA strength.
3. Stabilize first, then AltHold, then Loiter, over a textured, lit floor. If it buzzes, halve the three D gains. If it wobbles slowly, raise P by 20 %.
4. Land after 60 s and touch a motor. If you cannot keep a finger on it (about 55 °C), the PLA mount is getting soft: fly shorter hops.
5. Land at 2 min 20 s until you have measured mAh used per flight.
