# IndoorScan-25 engineering analysis (Rev 4 vs Rev 5)

Calculated, not flown. Items marked **[A]** are assumptions to replace with measurements. Scripts and raw results: [analysis/](../analysis).

## Summary

| | Rev 4 | Rev 5 | Note |
|---|---:|---:|---|
| Printed PLA (sliced) | 118.5 g | 101.8 g | the old docs said 77.4 g |
| Take-off mass | 220.9 g | 204.2 g | printed parts sliced, electronics from datasheets, wiring about 6 g [A] |
| Hover time, 80 % of 550 mAh | 1.9 min (2512) | **2.9 min** (65 mm 2-blade) | the old docs said 5 to 6 min |
| Thrust to weight | 2.5 to 3.5 | **3.8** | 194.6 g per motor on the 65MMS-2 |
| 5 g manoeuvre, peak stress / SF | 2.75 MPa / 12.7 | 1.52 MPa / **23** | |
| 20 g belly landing | 6.5 MPa / 5.4 | 3.0 MPa / **11.6** | |
| 20 g wall bump on one duct | 18.9 MPa / 1.85 | 18.4 MPa / **1.90** | duct moves 0.84 mm toward the prop |
| 20 g corner drop | 37.6 MPa / **0.93** | 32.7 MPa / **1.07** | will still crack in a bad drop |
| Gyro noise at hover rpm, G6.3 imbalance | 21 deg/s | **3 to 7 deg/s** | |
| First bending mode | 163 Hz | 161 Hz | |

SF is against 35 MPa, PLA tensile strength along the layers. Across the layers use about 60 % of these factors.

**Three things would have stopped Rev 4 from working at all:** optical flow was missing from the firmware, the camera board never received range data, and one document had every prop direction reversed. All three are fixed.

## 1. Mass, thrust and flight time
![Mass, hover time and motor data](analysis_mass_power.png)

- Thrust and power come from T-Motor's M1103 KV8000 [bench table](https://www.ligpower.com/product/m1103-fpv-motor.html). The 2512 3-blade is not in it, so its power is scaled from the GF 63MM-3, T = k P^(2/3) with k = 5.1 (4.5 to 5.4). The 65 mm figures are for the Gemfan 65MMS-2; the BOM's Gemfan 65 mm 2-blade is the same size but a different blade, so check it in flight.
- Each motor makes 54 g in hover, including 6 % for downwash on the frame **[A]**. Hover power is 104 W with 2-blade props and 143 W (133 to 169 W) with the 2512, including 4.3 W for electronics.
- Disk loading is 158 N/m2 and induced velocity 8.1 m/s, high for a 200 g drone, which is why the pack drains fast.
- The duct is a prop guard, not a thrust gain. Tip gap is 1.25 mm (3.8 % of radius) with 65 mm props and 2.0 mm (6.3 %) with the 2512. Ducts help below about 1 %. Going tighter is not safe because a 20 g bump moves the wall 0.84 mm.

## 2. Structure
![Stress maps](analysis_stress.png)

**Model.** Free-flying frame with point masses for the motors, flight controller, battery, canopy and sensor. Ten-node tetrahedra, E = 2600 MPa, Poisson 0.35, density set so the model weighs what the slicer says. Loads are balanced by inertia, so there are no artificial supports; net reaction is below 1e-6 N. The 5 g case includes the 1 g of gravity. Solver check on a cantilever: deflection within 1.1 %, frequency 0.7 %, stress 0.1 %.

**Mesh check, 3.5 mm then 2.6 mm elements**

| Peak stress (MPa) | Rev 4 | change | Rev 5 | change |
|---|---:|---:|---:|---:|
| 5 g manoeuvre | 2.52 to 2.75 | +9 % | 1.36 to 1.52 | +12 % |
| Wall bump 20 g | 17.2 to 18.9 | +10 % | 17.8 to 18.4 | +3 % |
| Belly 20 g | 4.5 to 6.5 | +44 % | 2.8 to 3.0 | +8 % |
| Corner drop 20 g | 45.6 to 37.6 | -18 % | 27.9 to 32.7 | +17 % |
| First mode (Hz) | 164.2 to 162.9 | -0.8 % | 162 to 160.9 | -0.7 % |

Displacements and modes are converged. The belly (Rev 4) and corner-drop peaks sit in sharp inside corners at the nose and are **not** converged, so read those SFs as "about 1", not to two decimals. Rev 5 used 120,898 nodes and 60,572 elements, mean quality 0.75, 0.2 % of elements below 0.1.

- **Weakest point:** the inside corner between the nose bay and the front duct, x 14, y 62, z 5 mm.
- **Wall hits:** hitting a rigid wall square on one duct at 0.5 m/s is about 36 g. PLA strength is reached at 0.53 m/s and the duct touches a 65 mm prop near 30 g. A real wall gives a little and the drone rotates, so expect somewhat better. Loiter speed is now capped at 0.4 m/s, and 5 mm foam strips on the ducts are in the BOM as an option.
- **Motor screws:** full thrust puts only 0.06 MPa under the four screw heads. Over-tightening is the risk: 0.15 N·m on an M2 squeezes PLA at about 50 MPa. Use about 0.06 N·m.
- **Flight controller screws:** 13.6 g at 20 g is 2.7 N across four inserts, negligible. The Rev 4 holes were 0.7 mm too shallow, so the M2x8 screws bottomed before clamping. The holes are now 6 mm deep.

## 3. Vibration
![Frequency response](analysis_vibration.png)

| | 1/rev at hover | Blade pass at hover |
|---|---:|---:|
| 65 mm 2-blade | 564 Hz | 1127 Hz |
| 2512 3-blade (thrust coefficient 0.11 to 0.16 **[A]**) | 412 to 497 Hz | 1237 to 1492 Hz |

- Every frame mode from 161 to 400 Hz is crossed during spool-up only, and hover sits above them. Rev 4 had a cluster of modes right at hover (507 to 550 Hz). Rev 5 moved it away.
- A new cluster sits at 800 to 950 Hz, near full throttle with 65 mm props (841 Hz). Expect a buzz in full punches; keep them short.
- The camera sees about 1.1 g at hover (3.4 g on Rev 4), a movement under 1 um at that frequency, so vibration does not blur pictures. Motion does.
- Filters: rpm-tracking notch on each motor (the ESC runs Bluejay, which reports rpm), gyro low-pass at 80 Hz.

**Rate loop.** Roll inertia 3.0e-4 kg m2, 0.17 N·m per unit output, 20 ms motor lag and 4 ms delay **[A]**.

| Gains | Crossover | Phase margin | Gain margin |
|---|---:|---:|---:|
| ArduPilot defaults (P 0.135, D 0.0036, 20 Hz filters) | 97 rad/s | **-29° (oscillates)** | -3 dB |
| New file (P 0.055, D 0.0012, 40/80 Hz filters) | 39 rad/s | 72° | 12 dB |

These are starting gains. The defaults suit a much larger drone.

## 4. Pictures
Focal length is 1386 px at 1600 px wide with a 60° field of view **[A]**.

| At 1.5 m from the wall | Blur in 30 ms | Skew over a 67 ms readout **[A]** |
|---|---:|---:|
| 1.5 m/s (old limit) | 42 px | 92 px |
| 0.3 m/s (new capture limit) | 8 px | 18 px |
| Turning at 90 deg/s / 12 deg/s | 65 / 9 px | |

The camera firmware now waits for a moment below 0.3 m/s and 12 deg/s (up to 1.5 s, then it saves the frame marked not sharp). Bright rooms help most: a 10 ms exposure cuts blur to 3 px.

## 5. Electrical
| Item | Load | Limit | Margin |
|---|---:|---:|---:|
| Battery, hover | 9.3 A (17 C) | 52 A (95 C label) | 5.6x |
| Battery, full throttle | 38.8 A; firmware cap 35 A | 52 A | 1.5x |
| Same with 2512 props | about 62 A uncapped | 52 A | **over**, needs the cap |
| ESC, per motor | 9.7 A | 40 A | 4x |
| 5 V regulator | 0.75 A peak **[A]** | 2.0 A | 2.7x |
| Motor lead drop, 75 mm 24 AWG | 0.03 V hover | | negligible |

Pack sag is about 0.3 V in hover and 1.1 V at 35 A, for 30 mOhm total **[A]**, so the 10.5 V low-battery warning will not trip early. A used-capacity failsafe at 110 mAh left is added, because voltage is a poor gauge on a 3 minute flight.

## 6. Heat
25 °C room. Bambu PLA softens from about 55 to 60 °C.

| Part | On the bench | In flight | Limit |
|---|---:|---:|---|
| Motor case | cold | **65 to 109 °C** (2512: 80 to 142 °C) | PLA pad 55 °C |
| Camera board, Wi-Fi on | 81 to 125 °C | n/a | firmware stops at 85 °C chip temperature |
| Camera board, Wi-Fi off | 53 to 75 °C | cooler, sits in moving air | same |

- **Motor heat into the PLA mount is the largest open risk.** The estimate assumes 27 % of input power becomes heat and 80 to 200 W/m2K cooling **[A]**, so it is wide. A 4.6 g motor warms in about 30 s, so even short flights reach it. The mount stress is tiny, so failure would be slow: screws loosen, then motors tilt. Check by touch after 60 s and retighten.
- Bench is the worst case for the camera board: no prop wash. Wi-Fi is now off while armed. Do not leave it streaming in the canopy.

## 7. Failure modes, worst first
| Failure | Effect | What now covers it |
|---|---|---|
| Stock firmware has no optical flow | Loiter drifts into a wall | custom build in firmware/ardupilot |
| Prop directions reversed in ASSEMBLY.md | flips at take-off | corrected; motor test step |
| Motor heat softens the PLA mount | loose motor, crash | lighter frame, efficient props, 60 s touch check |
| Low battery triggered RTL | climbs into the ceiling | all failsafes land |
| Flow lost over plain or dark floor | drift | AltHold on the switch, 0.4 m/s cap |
| Default gains oscillate | hot motors, flyaway | scaled gains |
| Corner drop | cracked nose or arm | SF about 1.07; keep a spare frame printed |
| Range never logged | scan has no scale | telemetry fixed, requested by the camera board too |

## 8. What changed in Rev 5
- **CAD:** 1.35 mm duct wall with a flange and lip bead, 5.4 mm deep flared spokes, stepped arms, front tie arch, 6 mm insert holes, open battery tray. 14/14 interference checks pass; parts are watertight and need no supports.
- **Flight firmware:** working ArduCopter build; wrong or removed parameter names fixed; notch, gains, current cap, speed and failsafes set.
- **Camera firmware:** checksum-verified MAVLink parser with a host test, telemetry in its own task, pose matched to exposure time, blur gate, Wi-Fi off in flight, write-error and over-temperature stops. Compiles for the XIAO ESP32S3; not run on hardware.
- **BOM:** 65 mm 2-blade props, foam strip, true weights and flight time.

## 9. Measure these first
1. Take-off mass on a kitchen scale (expect about 204 g).
2. mAh used in a 60 s hover (expect about 155 mAh).
3. Motor temperature after that hover.
4. Flight log: rpm at hover and gyro noise around it.
