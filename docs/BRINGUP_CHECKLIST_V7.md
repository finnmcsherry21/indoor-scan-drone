# IndoorScan-30 V7 — First Power-On & Bring-Up Checklist

> **SAFETY:** Keep **ALL PROPELLERS OFF** for Steps 1 through 6. Never arm with props on indoors during bench configuration.

## 1. Mechanical & Thermal-Isolation Pre-Check
- [ ] Print `P_Calibration_Coupon_V7` first and verify M2×4×3.2 insert fit and M2×8 air-gap clearance (`Ø2.60 mm`).
- [ ] Press 4× M2×4×3.2 brass inserts into FC bosses at 225 °C (flush with Z = 8.0 mm top face, 7.0 mm blind bore).
- [ ] Install 4× T-Motor F1404 3800KV using the **Nylon 6/6 thermal-isolation stack** on every M2×8 screw:
      **Bottom:** M2×8 head → 1× 1.0 mm Nylon washer → 2.0 mm PLA pad (`Ø2.60 mm` air-gap bore, NO metal-to-PLA contact) → **Top:** 3× 1.0 mm Nylon washers (3.0 mm air gap) → F1404 motor base (2.0 mm thread engagement) with a small drop of **Blue Loctite 242**. Torque gently to ~0.06 N·m.
- [ ] Verify by eye and multimeter continuity that NO M2 screw shank touches the PLA bore wall and no screw touches the F1404 stator windings.

## 2. Electrical Smoke-Check (Props OFF)
- [ ] Inspect all solder joints against `docs/wiring_to_mcu_V8.png` (especially VBAT+/GND, 5V, 4V5, UART3/5/6).
- [ ] Multimeter continuity check: VBAT+ to GND must NOT be shorted; 5V to GND must NOT be shorted.
- [ ] First plug-in through a current-limited bench supply (11.5 V, 1.0 A limit) or smoke stopper.
- [ ] Verify test points: `VBAT` = 11.1–12.6 V, `5V` = 5.0 ± 0.1 V, `4V5` = 4.5 ± 0.2 V.

## 3. Firmware Flash & Parameters (Props OFF)
- [ ] Flash `firmware/ardupilot/arducopter-4.6.3-indoorscan25.apj` to SpeedyBee F405 AIO via Mission Planner / QGroundControl.
- [ ] Load `firmware/ardupilot/indoorscan30_v7_hover.param`, **reboot**, then **load a second time** so dependent `FLOW_*` and `RNGFND1_*` parameters write cleanly.
- [ ] Verify Bluejay bidirectional DShot300 telemetry (RPM readout live on all 4 ESCs).
- [ ] Flash `firmware/drone_scanner/drone_scanner.ino` to Seeed XIAO ESP32S3 Sense (`PSRAM=opi`) with FAT32 32 GB microSD installed.

## 4. Sensor & Link Verification (Props OFF)
- [ ] Calibrate accelerometer (6-axis) and level horizon in Mission Planner.
- [ ] Verify `RNGFND1` (MicoAir MTF-01 LiDAR) reads 0.05–2.0 m accurately as you lift the drone above the desk.
- [ ] Verify `OPTFLOW` X/Y rates respond smoothly when moving over a textured floor.
- [ ] Bind HappyModel EP2 ELRS RX; verify CH1–CH4 direction, CH5 modes (Low=Stabilize, Mid=AltHold, High=Loiter), and CH6 capture trigger (>1700 µs).
- [ ] Test RC failsafe: turn off transmitter → verify FC enters **LAND** (never RTL!).
- [ ] Verify XIAO Wi-Fi SoftAP (`IndoorScan-25`) turns **OFF automatically** when armed or recording, and `poses_mavlink.csv` + JPEGs log to microSD.

## 5. Motor Direction & Prop Installation
- [ ] Run Motor Test at 6% throttle (Props OFF): M1 (rear-right) = CW, M2 (front-right) = CCW, M3 (rear-left) = CCW, M4 (front-left) = CW. Reverse any wrong motor in Bluejay or swap two phase wires.
- [ ] Install 4× Gemfan Hurricane 3018-2 (1.5 mm T-mount) matching exact CW/CCW spin. Verify ≥ 2.0 mm radial tip clearance around every duct.

## 6. First 60-Second Hover Validation (Measure These!)
- [ ] Weigh complete drone on kitchen scale (target ~258 g).
- [ ] Hover 0.5 m above a textured floor in **AltHold**, then switch to **Loiter** for 60 seconds.
- [ ] Land, disarm, and immediately touch-check:
      1. Motor bell temperature (expect ~42–48 °C, comfortably warm).
      2. PLA motor-mount pad beneath the 3 mm Nylon spacers (expect ~32–35 °C, cool to the touch).
      3. mAh consumed in 60 s (expect ~90–100 mAh → ~7.6 min at 80% DoD).
      4. Check DataFlash log for hover RPM (~16,500 RPM) and gyro noise after RPM notch.
