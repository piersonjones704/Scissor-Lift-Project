# Sensor module firmware (ESP32-S3)

| Folder | What | State |
|---|---|---|
| `radar_tof_mux_esp32s3/` | **Current.** IWRL6432 radar + 4x VL53L8CX (4x4 zones) on a TCA9548A mux (ch0 top-right, ch1 bottom-right, ch2 top-left, ch3 bottom-left, angles from MultiSensorAngleCalibration). Streams full radar/ToF JSON over USB, and works out the object closest to the lift (3 ft wide, module at the centre of the front edge, on top). Writes the wristband's 6-byte HazardPacket over BLE every 100 ms. | Compiles (esp32 core 3.3.12). Radar + ToF1/2 run on hardware. BLE link to the wristband not yet run on hardware. |
| `radar_tof_esp32s3/` | Earlier version: radar + 2x VL53L8CX (8x8) on a shared bus with LPn address assignment. USB only. | Superseded |

Setup, wiring and checks: [`radar_tof_mux_esp32s3/SETUP.md`](radar_tof_mux_esp32s3/SETUP.md).

Viewers are in [`../radar_viewer/`](../radar_viewer/) (serve the folder with `python3 -m http.server 8000`, open in Chrome):

- `radar_view.html`: full radar + ToF scope. Connect it to the sensor module's USB.
- `lift_view.html`: closest-to-lift distance, direction and urgency, read from the wristband's USB debug lines (wristband v4.0: set `DEBUG_RX = true`).
- `npm test` (or `node --test`) runs the parser and geometry tests.

`lift_geom.h` (C++) and `radar_core.js` (viewer) use the same lift-distance math. If you change one, change the other.
