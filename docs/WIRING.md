# Electronics & Wiring Specification — IndoorScan-25 (Rev 3: Hover-Assisted ArduPilot)

![Rev 3 Electronics & Wiring Schematic](electronics_schematic.png)

## 1. Zero-Conflict UART Map (`SpeedyBeeF405AIO/hwdef.dat`)

| ArduPilot Port | FC Pads | Connected Device | Protocol & Baud |
|---|---|---|---|
| `SERIAL6` (UART6) | `T6`, `R6`, `5V`, `G` | **HappyModel EP2 TCXO ELRS RX** | CRSF (`SERIAL6_PROTOCOL = 23`, default) |
| `SERIAL4` (UART4) | `T4`, `R4`, `5V`, `G` | **MicoAir MTF-01 Flow + 8 m LiDAR** | MAVLink 1 (`SERIAL4_PROTOCOL = 1`, `115200`, `OPTIONS = 1024`) |
| `SERIAL5` (UART5) | `T5`, `R5`, `5V`, `G` | **Seeed XIAO ESP32S3 Sense** | MAVLink 2 (`SERIAL5_PROTOCOL = 2`, `115200`) |
| `SERIAL3` (UART3) | `T3`, `R3` | *Free* | Reserved for future forward LiDAR / autonomy |

---

## 2. Exact Pin-to-Pin Wiring

### A. Power & ArduPilot Quad-X Motors
*Note: ArduPilot Quad-X motor numbering differs from Betaflight — verify positions carefully!*

| Component | Wire / Pin | SpeedyBee F405 AIO Pad | Spin Direction (Props-In) |
|---|---|---|---|
| Tattu 3S 550mAh LiHV | XT30 Red (+) / Black (-) | `VBAT (+)` / `GND (-)` | 16 AWG XT30 pigtail |
| **Motor 1** (Front-Right, FR) | 3-phase (24 AWG, 75 mm) | `M1` (3 pads) | **CCW** |
| **Motor 2** (Rear-Left, RL) | 3-phase (24 AWG, 75 mm) | `M2` (3 pads) | **CCW** |
| **Motor 3** (Front-Left, FL) | 3-phase (24 AWG, 75 mm) | `M3` (3 pads) | **CW** |
| **Motor 4** (Rear-Right, RR) | 3-phase (24 AWG, 75 mm) | `M4` (3 pads) | **CW** |

### B. Peripheral Harnesses (28 AWG, ~45–65 mm)
| Device | Device Pin | SpeedyBee F405 AIO Pad | Notes |
|---|---|---|---|
| **HappyModel EP2 ELRS** | `5V` / `GND` / `TX` / `RX` | `5V` / `G` / `R6` / `T6` | Cross TX↔RX |
| **MicoAir MTF-01** | `5V` / `GND` / `TX` / `RX` | `5V` / `G` / `R4` / `T4` | Cross TX↔RX; 3.3 V LVTTL |
| **XIAO ESP32S3 Sense** | `5V` / `GND` / `D7(RX,GPIO44)` / `D6(TX,GPIO43)` | `5V` / `G` / `T5` / `R5` | Cross TX↔RX; unplug 3S LiHV before USB-C |

---

## 3. ArduPilot Flashing & MTF-01 Setup (Exact Steps)

1. **Remove all propellers.** Connect USB-C directly to the **SpeedyBee F405 AIO**.
2. Open **Mission Planner** (Windows):
   - `Setup → Install Firmware → Load custom firmware` or select **ArduCopter** for target **`SpeedyBeeF405AIO`** (v4.5.x+).
   - Connect at `115200`, go to `Config → Full Parameter List → Load from file`, select `firmware/ardupilot/indoorscan25_hover.param`, click **Write Params**, and **Reboot**.
3. **Configure MicoAir MTF-01 to `Mav_APM` (no USB-TTL adapter needed!):**
   - In Mission Planner `Full Parameter List`, set `SERIAL_PASS2 = 4` (routes UART4 to USB) and `SERIAL_PASSTIMO = 30`, click **Write Params** (do **not** reboot), disconnect Mission Planner.
   - Open **MicoAssistant**, connect to the SpeedyBee COM port @ `115200`, select protocol **`Mav_APM`**, click **WRITE**, then power-cycle the drone.
4. **Calibrate & Verify (Props OFF):**
   - Run `Accel Calibration` and `Radio Calibration` in Mission Planner.
   - Verify `CH5` (3-pos switch): Low = **Stabilize**, Mid = **AltHold**, High = **Loiter** (hover-hold).
   - Verify `CH6` (2-pos switch): High (>1700 µs) triggers XIAO ESP32S3 capture.
   - Check `Data → Status`: `sonarrange` reads floor distance in meters (`0.02–8.00 m`) and `opt_m_x`/`opt_m_y` respond when moving the drone over textured floor.
   - Run `Setup → Optional Hardware → Motor Test` (5% throttle, 2 s) to verify ArduPilot Quad-X order (`M1 FR=CCW, M2 RL=CCW, M3 FL=CW, M4 RR=CW`).
