# Electronics & Wiring Specification — IndoorScan-25

![Electronics & Wiring Schematic](electronics_schematic.png)

## 1. Pin-to-Pin Wiring Table

### A. Power & Motors (16 AWG XT30 + 28 AWG Motor Leads)
| From | Pad / Pin | To | Pad / Pin | Wire / Notes |
|---|---|---|---|---|
| 2S 650mAh LiHV | XT30 Red (+) | BetaFPV F4 20A AIO | `VBAT (+)` | Pre-soldered 16 AWG XT30 pigtail |
| 2S 650mAh LiHV | XT30 Black (-) | BetaFPV F4 20A AIO | `GND (-)` | Pre-soldered 16 AWG XT30 pigtail |
| Motor 1 (Rear-Right) | 3-phase (24AWG, 75mm) | BetaFPV F4 20A AIO | `M1` (solder or JST-1.25) | Spin **CW** (swap any 2 wires or reverse in BLHeli) |
| Motor 2 (Front-Right) | 3-phase wires | BetaFPV F4 20A AIO | `M2` (3 pads) | Spin **CCW** |
| Motor 3 (Rear-Left) | 3-phase wires | BetaFPV F4 20A AIO | `M3` (3 pads) | Spin **CCW** |
| Motor 4 (Front-Left) | 3-phase wires | BetaFPV F4 20A AIO | `M4` (3 pads) | Spin **CW** |

### B. Flight Controller ↔ Seeed XIAO ESP32S3 Sense (4-Wire Harness, 28 AWG)
*Cut 4 Dupont leads to ~45 mm and solder directly to FC pads & XIAO pins.*

| BetaFPV F4 20A AIO | XIAO ESP32S3 Sense | GPIO | Function |
|---|---|---|---|
| `5V` (3A BEC) | `5V` (VBUS) | — | 5 V regulated power |
| `GND` | `GND` | — | Common ground |
| `TX1` | `D7` (RX) | `GPIO44` | MSP v1 telemetry (115200 baud, 3.3 V logic) |
| `RX1` | `D6` (TX) | `GPIO43` | MSP v1 requests (115200 baud, 3.3 V logic) |

> **Power Safety Rule:** Unplug the 2S LiHV battery before connecting USB-C to either the AIO FC or the XIAO ESP32S3. Never power `5V` from the FC BEC and USB-C simultaneously.

### C. Seeed XIAO ESP32S3 Sense ↔ Adafruit VL53L1X ToF (4-Wire I2C, 28 AWG, ~65 mm)
| XIAO ESP32S3 Sense | GPIO | Adafruit VL53L1X | Function |
|---|---|---|---|
| `3V3` | — | `VIN` | 3.3 V sensor power |
| `GND` | — | `GND` | Ground |
| `D4` (SDA) | `GPIO5` | `SDA` | I2C Data (addr `0x29`) |
| `D5` (SCL) | `GPIO6` | `SCL` | I2C Clock |

### D. Camera & Storage (Built into XIAO Sense Shield)
- Snap the **XIAO ESP32S3 Sense** B2B expansion board onto the XIAO main board.
- Insert the OV2640 FPC ribbon into the Sense board connector (blue stiffener facing up) and route out the front slot of `P_Top_Canopy` into `P_Camera_Mount`.
- Insert a **FAT32-formatted 32 GB Class 10 microSD** card into the Sense slot before flight.

---

## 2. Betaflight Configuration (Exact CLI Paste Block)

1. Remove all propellers. Plug the included **SH1.0 4-pin to USB-C adapter** into the **BetaFPV F4 20A AIO** side port and open **Betaflight Configurator**.
2. Bind your ELRS 2.4 GHz radio (RadioMaster Pocket) using your ELRS binding phrase in the **Receiver** tab (`Serial (via UART)` → `CRSF`).
3. Verify transmitter channels in the **Receiver** tab:
   - `AUX1` (CH5): 2-position Arm switch
   - `AUX2` (CH6): 2-position Scan Capture switch (>1700 µs = recording)
4. Open the **CLI** tab, paste the exact block below, and press Enter:

```text
# Enable MSP on UART1 @ 115200 for XIAO ESP32S3 companion
serial 0 1 115200 57600 0 115200

# Indoor-safe Angle mode + 75% throttle cap for smooth scanning
set small_angle = 180
set angle_limit = 30
set throttle_limit_type = SCALE
set throttle_limit_percent = 75
set motor_pwm_protocol = DSHOT300
set dshot_bidir = OFF
set dyn_notch_count = 3
set dyn_notch_min_hz = 100

# Modes: AUX1 (CH5) = ARM (1700-2100), ANGLE always on (900-2100)
aux 0 0 0 1700 2100 0 0
aux 1 1 0 900 2100 0 0

save
```

5. Open the **Motors** tab (props **OFF**), plug in a 2S battery, enable motor test, and verify spin directions match **Props-In Quad-X**:
   - `M1` (RR) = **CW**, `M2` (FR) = **CCW**, `M3` (RL) = **CCW**, `M4` (FL) = **CW**.
