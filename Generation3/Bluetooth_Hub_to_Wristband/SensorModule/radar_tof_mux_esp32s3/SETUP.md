# Sensor module → wristband (BLE) setup

```
 LAPTOP A (sensor side)                    LAPTOP B (this laptop)
 ┌──────────────────────┐                  ┌──────────────────────────┐
 │ radar_view.html      │                  │ lift_view.html           │
 │ (full radar + ToF)   │                  │ (closest distance only)  │
 └─────────▲────────────┘                  └────────────▲─────────────┘
           │ USB                                        │ USB
 ┌─────────┴────────────┐   BLE, 10 packets/s  ┌───────┴──────────────┐
 │ ESP32-S3 sensor hub  │ ───────────────────▶ │ XIAO nRF52840 wristband│
 │ radar + 4 ToF + mux  │   6-byte HazardPacket│ OLED + haptics        │
 └──────────────────────┘                      └───────────────────────┘
```

The ESP32-S3 still streams the full radar/ToF data over USB to Laptop A, exactly as before.
It also works out which object is closest to the **lift** and writes only that to the wristband over BLE.
The module sits at the centre of the lift's front edge, on top, and the lift is 3 ft wide (1.5 ft each
side of the module). "Distance" is the horizontal distance from the object to the nearest edge of the
lift, not to the module. It uses each ToF zone's own angle and the radar's 50° tilt.
The wristband is the receiver. Laptop B reads the wristband's USB debug lines.

## What goes in the packet

| Field | Value |
|---|---|
| `distance_cm` | closest object's horizontal distance to the nearest edge of the lift, cm (255 = nothing, or farther than 2.54 m) |
| `sector` | direction of that object: 0 FRONT, 1 FRONT-RIGHT, 2 RIGHT … 7 FRONT-LEFT (255 = clear). FRONT = the way the module faces |
| `urgency` | 3 DANGER < 1 ft, 2 WARNING < 2 ft, 1 CAUTION < 3 ft, 0 CLEAR |
| `flags` | bit0 MULTIPLE: 2+ sensors see something inside 3 ft. bit1 SENSOR FAULT: an expected sensor failed or went silent for 300 ms |

## Wiring

**Sensor module:** ESP32-S3 → radar on GPIO43/44, TCA9548A on SDA 9 / SCL 8. ToFs on the mux:

| Mux channel (SDx/SCx) | ToF | Position | Boresight |
|---|---|---|---|
| 0 | ToF1 | top-right | 45° right, level |
| 1 | ToF2 | bottom-right | 45° right, 45° down |
| 2 | ToF3 | top-left | 45° left, level |
| 3 | ToF4 | bottom-left | 45° left, 45° down |

With each sensor's 45° field of view, that covers out to 67.5° each side and from 22.5° above to 67.5° below horizontal.
Zone orientation (bench-confirmed, same for all four): zone row = left/right (row 0 = right), zone column = up/down (column 0 = top).

**Receiver (wristband v3.4 or Demo v4.0, unchanged):**

| XIAO nRF52840 Sense | Connects to |
|---|---|
| USB-C | Laptop B (power + serial for the page) |
| 3V3 | OLED VCC, DRV2605L VIN |
| GND | OLED GND, DRV2605L GND |
| D4 (SDA) | OLED SDA, DRV2605L SDA |
| D5 (SCL) | OLED SCL, DRV2605L SCL |
| — | LRA motor → DRV2605L OUT+ / OUT− |

No wires between the two boards. The link is BLE only.

## Step by step

### Laptop A: sensor module

1. Copy the whole `radar_tof_mux_esp32s3` folder (it has **two** files: `radar_tof_mux_esp32s3.ino` and `lift_geom.h`) plus the `vl53l8cx` library into that laptop's Arduino folder.
2. In Arduino IDE, install the "esp32 by Espressif" board package (built and tested with 3.3.12).
3. Open `radar_tof_mux_esp32s3.ino` and edit the settings at the top:
   - `LIFT`: lift half-width (set to 1.5 ft = 0.4572 m) and depth behind the module (0; the sensors face forward and sideways).
   - `TOF_MOUNT` / `RADAR_MOUNT`: where each sensor sits relative to the module centre, in metres (+x right, +y forward). All are 0, which treats each sensor as sitting at the module centre. That's close enough unless the ToFs sit several cm out to the sides.
   - `heightM` in each mount: the sensor's height above the floor. Leave it at 0 to turn floor rejection off. With it at 0, a ToF that sees the floor can report the floor as the closest object.
   - `TOF_EXPECTED`: all four are `true`. Set any ToF that isn't plugged in to `false`, or the wristband shows SENSOR FAULT.
   - `DANGER_M` / `WARNING_M` / `CAUTION_M` if you want different thresholds.
4. Tools menu:
   - Board: **ESP32S3 Dev Module**
   - USB CDC On Boot: **Enabled**
   - Partition Scheme: default is fine (the sketch is about 750 KB)
5. Upload. Open Serial Monitor at 115200. You should see the ToF and radar bring-up lines as before, then:
   ```
   # BLE hub started, scanning for SafeLifts-Wristband
   # --- streaming ---
   ```
6. Close Serial Monitor, then use `radar_view.html` on Laptop A as before. It ignores the new `{"near":…}` lines.

### Laptop B: wristband + page

7. Flash the wristband with v3.4 or Demo v4.0 (no changes to the packet). The page reads the wristband's `RX …` lines: on v3.4 keep `DEBUG_STATUS = true`; on **v4.0 set `DEBUG_RX = true`** (it is false by default). Board: Seeed XIAO nRF52840 Sense from the Seeed nRF52 package (the Bluefruit one, not mbed).
8. Plug the wristband into Laptop B over USB-C. Close the Arduino Serial Monitor if it is open, because it holds the port.
9. Start the page server:
   ```
   cd path/to/radar_viewer && python3 -m http.server 8000
   ```
10. In **Chrome**, open `http://localhost:8000/lift_view.html`, click **Connect wristband**, and pick the XIAO's port (`usbmodem…`).
11. Power the sensor module (order doesn't matter). Within a few seconds:
    - Laptop A's stream prints `# BLE: wristband found at …` and then `# BLE: connected to wristband, streaming hazard packets`.
    - The wristband's OLED goes SEARCHING → CONNECTED → CLEAR or a hazard screen.
    - `lift_view.html` shows the distance in ft, the direction, and "wristband: receiving" at about 10 Hz.

## Checks

- Move a hand toward a ToF. The distance falls, and the urgency steps from CAUTION to WARNING to DANGER under 3, 2 and 1 ft.
- Unplug the sensor module. Within 400 ms the wristband shows LOST SIGNAL and buzzes, and the page shows LOST SIGNAL.
- Unplug ToF2 while running. The wristband shows SENSOR FAULT within 300 ms.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| Hub never prints "wristband found" | Wristband not advertising (OLED should say SEARCHING), or it is already connected to something else such as nRF Connect on a phone |
| Connects, then LOST SIGNAL every few seconds | Weak link or brownout. The sensor ESP powers the radar, 4 ToFs and BLE from one 3V3 rail, so try a powered USB hub |
| Wristband shows SENSOR FAULT constantly | `TOF_EXPECTED` says a ToF should be there but it isn't, or the radar config failed (look for `[ERR]` in the boot log) |
| Distance always tiny (about 6 cm) | ToF1 sees its own enclosure or a cable. This showed up earlier too |
| Page says "waiting for wristband output" or "prints no RX lines" | v4.0: `DEBUG_RX` is false. v3.4: `DEBUG_STATUS` is false. Or the wrong port was picked |

## How this relates to the Hub design

The repo's main design is **module → Hub → wristband**: modules send per-sector reports to the Hub, which
merges the front and back modules and writes to the wristband. This sketch skips the Hub and writes to the
wristband directly, which is the quickest way to bench-test one real sensor module with the real wristband.

- Don't run this sketch and the Hub at the same time. Both would try to connect to the wristband and
  write to it.
- The urgency thresholds here (1 / 2 / 3 ft) differ from the Hub's placeholders (40 / 80 / 150 cm).
- To feed the Hub instead, the same closest-to-lift math in `lift_geom.h` can fill the 15-byte module
  report (`safelifts_module_packet.h`) per sector.
