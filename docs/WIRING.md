# Electronics & Wiring Specification — IndoorScan-25 (Rev 5: hover-assisted ArduPilot)

![Rev 3 Photo-Based Pad-to-Pad Wiring Guide](electronics_wiring_photo.png)

## 1. Zero-Conflict UART Map (Verified Against Real SpeedyBee F405 AIO PCB & `hwdef.dat`)

| ArduPilot Port | Physical FC Pads | Connected Device | Protocol & Baud |
|---|---|---|---|
| `SERIAL3` (UART3) | `T3`, `R3`, `5V`, `G` (top edge) | **MicoAir MTF-01 Flow + 8 m LiDAR** | MAVLink 1 (`SERIAL3_PROTOCOL = 1`, `115200`, `OPTIONS = 1024`) |
| `SERIAL5` (UART5) | `T5`, `R5` (right inner), `5V`, `G` (top) | **Seeed XIAO ESP32S3 Sense** | MAVLink 2 (`SERIAL5_PROTOCOL = 2`, `115200`) |
| `SERIAL6` (UART6) | `T6`, `R6` (right inner), `4V5`, `G` (right outer) | **HappyModel EP2 TCXO ELRS RX** | CRSF (`SERIAL6_PROTOCOL = 23`, default) |

*(Note: On the physical SpeedyBee F405 AIO PCB, UART4 only breaks out `R4` for ESC telemetry with no `T4` pad; placing MTF-01 on `UART3` (`T3/R3`) gives a full bidirectional UART right at the front-top edge for `SERIAL_PASS2` configuration.)*

---

## 2. Exact Pad-to-Pad Wiring

### A. Power & Motors (`FRAME_TYPE = 12` BetaflightX — matches SpeedyBee silkscreen `M1–M4`)

| Component | Wire / Pin | SpeedyBee F405 AIO Pad | Spin Direction (Props-In) |
|---|---|---|---|
| Tattu 3S 550mAh LiHV | XT30 Red (+) / Black (-) | `VBAT (+)` / `GND (-)` | 16 AWG XT30 pigtail |
| **Motor 1** (Rear-Right, RR) | 3-phase (24 AWG, 75 mm) | `M1` (bottom-right) | **CW** |
| **Motor 2** (Front-Right, FR) | 3-phase (24 AWG, 75 mm) | `M2` (mid-right) | **CCW** |
| **Motor 3** (Rear-Left, RL) | 3-phase (24 AWG, 75 mm) | `M3` (mid-left) | **CCW** |
| **Motor 4** (Front-Left, FL) | 3-phase (24 AWG, 75 mm) | `M4` (top-left) | **CW** |

### B. Peripheral Harnesses (28 AWG, ~45–65 mm)

| Device | Device Pin | SpeedyBee F405 AIO Pad | Notes |
|---|---|---|---|
| **MicoAir MTF-01** | `GND` (Blk) / `5V` (Red) / `RX` (Yel) / `TX` (Grn) | `G` / `5V` / `T3` / `R3` (top edge) | Cross TX↔RX; optics **DOWN**, connector **FORWARD (+Y)** |
| **XIAO ESP32S3 Sense** | `5V` / `GND` / `D7 (RX,GPIO44)` / `D6 (TX,GPIO43)` | `5V` / `G` (top) / `T5` / `R5` (right inner) | Cross TX↔RX; **unplug 3S LiHV before USB-C to XIAO** |
| **HappyModel EP2 ELRS** | `GND` (left) / `5V` (2nd) / `TX` (3rd) / `RX` (right) | `G` / `4V5` (right outer) / `R6` / `T6` (right inner) | Cross TX↔RX; `4V5` powers RX over USB-C for easy binding |

---

## 3. ArduPilot Flashing & MTF-01 Setup (Exact Steps)

1. **Remove all propellers.** Connect USB-C directly to the **SpeedyBee F405 AIO**.
2. Open **Mission Planner**:
   - Flash **ArduCopter** target **`SpeedyBeeF405AIO`** **from [firmware/ardupilot](../firmware/ardupilot/README.md)** (custom 4.6.3; the stock download has no optical flow).
   - Connect @ `115200`, `Config → Full Parameter List → Load from file`, select `firmware/ardupilot/indoorscan25_hover.param`, click **Write Params**, **Reboot**, load and write once more, then **Reboot** (some names appear only after the first load).
3. **Configure MicoAir MTF-01 to `Mav_APM` (no USB-TTL adapter needed!):**
   - In Mission Planner `Full Parameter List`, set `SERIAL_PASS2 = 3` (routes UART3 to USB) and `SERIAL_PASSTIMO = 30`, click **Write Params** (do **not** reboot), disconnect Mission Planner.
   - Open **MicoAssistant**, connect to SpeedyBee COM port @ `115200`, select **`Mav_APM`**, click **WRITE**, then power-cycle.
4. **Calibrate & Verify (Props OFF):**
   - Run `Accel Calibration` and `Radio Calibration`.
   - Verify `CH5` (3-pos): Low = **Stabilize**, Mid = **AltHold**, High = **Loiter** (hover-hold). `CH6` High (>1700 µs) triggers XIAO capture.
   - Check `Data → Status`: `sonarrange` (`0.02–8.00 m`) and `opt_m_x`/`opt_m_y` respond over textured floor.
   - Run `Motor Test` (5% throttle, 2 s): verify `M1 RR=CW`, `M2 FR=CCW`, `M3 RL=CCW`, `M4 FL=CW`.
