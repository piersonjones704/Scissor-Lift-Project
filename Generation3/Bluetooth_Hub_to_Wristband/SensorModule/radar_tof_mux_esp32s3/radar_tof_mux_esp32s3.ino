// IWRL6432FSPEVM + 4x VL53L8CX behind a TCA9548A I2C mux -> ESP32-S3 (streams JSON lines over USB)
// Board: "ESP32S3 Dev Module", Tools > USB CDC On Boot: Enabled
// Serial Monitor: 115200
//
// Wiring:  ESP 3V3 -> EVM 3V3      ESP GND -> EVM GND
//          ESP TX pin (GPIO43) -> EVM UART RX
//          ESP RX pin (GPIO44) <- EVM UART TX
//          EVM SOP0 -> EVM 3V3 (run mode)   EVM SOP1 -> EVM GND
//          I2C: SDA=GPIO9, SCL=GPIO8 -> TCA9548A (0x70). ToF n on mux channel TOF_CH[n]. VIN=3V3, SPI/I2C pin -> GND.
//          Every ToF keeps the default 0x29 (the mux isolates them) so no LPn pins are used.
//          TCA RESET -> 3V3, A0/A1/A2 -> GND.
// Power-cycle the EVM after changing SOP jumpers.
//
// Output lines (everything else starts with '#'):
//   {"f":N,"p":[[x,y,z,v,snr],...]}                 radar frame
//   {"tof":1..4,"d":[16 ints (4x4), mm, row-major, -1 = invalid]}
//   {"near":m|null,"src":"tof1".."tof4"|"radar"|null,"seq":N,"sector":S,"urg":U,"flags":F,"ble":0|1}
//        closest object to the LIFT = exactly what is written to the wristband (the viewer ignores this line)
//
// BLE hub: this board connects to the SafeLifts wristband (XIAO nRF52840, BLE peripheral) and every
// SEND_PERIOD_MS writes one 6-byte HazardPacket describing the object closest to the lift
// (horizontal distance to the lift's 3 ft footprint, via the trig in lift_geom.h). BLE runs in its own task on core 0, so scanning
// and connecting never stall the radar/ToF loop. The USB stream is unchanged.

#include <Arduino.h>
#include <Wire.h>
#include <vl53l8cx.h>
#include <BLEDevice.h>
#include "lift_geom.h"

// ---------- Lift geometry ----------
// The module sits at the centre of the lift's front edge, on top. Distances sent to the wristband are
// measured to the nearest point of the lift (3 ft wide: 1.5 ft each side of the module), not to the module.
static const LiftShape LIFT = {0.4572f, 0.0f};                // half-width 1.5 ft, depth behind module (unused while sensors face forward)
// Mount offsets: where each sensor sits relative to the module centre, in metres
// (+x = right, +y = forward). Height above the floor > 0 turns on floor rejection.
static const float RADAR_TILT_DEG = 50;                       // radar pitched down
static const Mount RADAR_MOUNT    = {0.00f, 0.00f, 0.0f};
// ToF n = mux channel n-1. Channel map and boresight angles from MultiSensorAngleCalibration:
//   ch0 = ToF1 top-right, ch1 = ToF2 bottom-right, ch2 = ToF3 top-left, ch3 = ToF4 bottom-left.
// Top row is level, bottom row is tilted 45 deg down, each side is turned 45 deg outward.
// With the 45 deg FOV that covers 22.5 / 67.5 deg below horizontal and out to 67.5 deg each side.
static const char* TOF_LABEL[4]    = {"top-right", "bottom-right", "top-left", "bottom-left"};
static const float TOF_YAW_DEG[4]  = { 45,  45, -45, -45};    // + = right
static const float TOF_DOWN_DEG[4] = {  0,  45,   0,  45};    // boresight, degrees below horizontal
static const Mount TOF_MOUNT[4] = {
  { 0.00f, 0.00f, 0.0f},   // ToF1 top-right
  { 0.00f, 0.00f, 0.0f},   // ToF2 bottom-right
  { 0.00f, 0.00f, 0.0f},   // ToF3 top-left
  { 0.00f, 0.00f, 0.0f},   // ToF4 bottom-left
};
static const float RADAR_MIN_SPEED = 0.10f;   // m/s; slower radar points (walls, the enclosure) are ignored, same as the viewer alert
static const float RADAR_MAX_RANGE = 10.0f;   // m

// ---------- Wristband / hazard rules ----------
static const float DANGER_M  = 0.3048f;   // < 1 ft  -> urgency 3 DANGER
static const float WARNING_M = 0.6096f;   // < 2 ft  -> urgency 2 WARNING
static const float CAUTION_M = 0.9144f;   // < 3 ft  -> urgency 1 CAUTION, beyond = CLEAR
static const bool  TOF_EXPECTED[4] = {true, true, true, true};   // set false for any ToF that isn't plugged in
static const bool  RADAR_EXPECTED  = true;
// A sensor that is expected but failed bring-up, or stops sending for FRESH_MS, sets the wristband's
// SENSOR FAULT flag. FLAG_MULTI_OBJECT = objects inside CAUTION_M seen by 2+ different sensors.
static const uint32_t SEND_PERIOD_MS = 100;   // wristband watchdog is 400 ms
static const uint32_t FRESH_MS       = 300;
#define ECHO_NEAR 1                           // print the {"near":...} line on USB

// UUIDs from the wristband firmware (v3.4)
static const char* WB_SERVICE_UUID = "f20270e0-4d91-4592-8d79-61117906f549";
static const char* WB_HAZARD_UUID  = "095d4f3c-7f73-447f-bd75-97a0e4712903";

#define RADAR_RX   44   // board pin labeled RX (UART0 RX)
#define RADAR_TX   43   // board pin labeled TX (UART0 TX)
#define RADAR_BAUD 115200

// 1 = ESP32 acts as a dumb USB<->UART cable (type commands like "version"
//     in Serial Monitor, set line ending to "Newline"). 0 = normal run.
#define BRIDGE_MODE 0

HardwareSerial Radar(1);

// Based on TI's xWRL6432 motion/presence example configs.
// clutterRemoval is 0 so STATIC objects (walls, people standing still) show up.
// If any line prints "Error", replace this list with the .cfg from
// mmWave-L-SDK: examples/mmw_demo/motion_and_presence_detection/profiles/xwrL64xx-evm
const char* CFG[] = {
  "sensorStop 0",
  "channelCfg 7 3 0",
  "chirpComnCfg 16 0 0 128 4 28 0",
  "chirpTimingCfg 6 32 0 40 60.5",
  "frameCfg 2 0 200 64 100 0",
  "antGeometryCfg 0 0 1 1 0 2 0 1 1 2 0 3 2.418 2.418",
  "guiMonitor 2 0 0 0 0 1 0 0 0 0 0",
  "sigProcChainCfg 32 2 3 2 8 8 1 0.3",
  "cfarCfg 2 8 4 3 0 12.0 0 0.5 0 1 1 1",
  "aoaFovCfg -70 70 -40 40",
  "rangeSelCfg 0.1 10.0",
  "clutterRemoval 0",
  "compRangeBiasAndRxChanPhase 0.0 1.00000 0.00000 -1.00000 0.00000 1.00000 0.00000 -1.00000 0.00000 1.00000 0.00000 -1.00000 0.00000",
  "adcDataSource 0 adc_data_0001_CtestAdc6Ant.bin",
  "adcLogging 0",
  "lowPowerCfg 0",
  "factoryCalibCfg 1 0 40 0 0x1ff000",
  "sensorStart 0 0 0 0",
};
const int CFG_N = sizeof(CFG) / sizeof(CFG[0]);

// ---------- CLI ----------
bool sendCmdOnce(const char* cmd, uint32_t timeoutMs);
// The EVM sometimes drops chars of a line (chirpTimingCfg lost "0.5\n"), so bytes
// are paced and a failed command is retried.
bool sendCmd(const char* cmd, uint32_t timeoutMs = 1500) {
  for (int attempt = 0; attempt < 3; attempt++) {
    if (sendCmdOnce(cmd, timeoutMs)) return true;
    delay(100);
  }
  return false;
}
bool sendCmdOnce(const char* cmd, uint32_t timeoutMs) {
  while (Radar.available()) Radar.read();          // flush
  Radar.print("\n");                               // terminate any half-received line
  delay(30);
  while (Radar.available()) Radar.read();
  for (const char* c = cmd; *c; c++) { Radar.write((uint8_t)*c); delay(2); }
  Radar.print("\n");
  String resp;
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (Radar.available()) resp += (char)Radar.read();
    if (resp.indexOf("Done") >= 0 || resp.indexOf("Error") >= 0 ||
        resp.indexOf("not recognized") >= 0) break;
  }
  bool ok = resp.indexOf("Done") >= 0;
  Serial.printf("# %s  %s\n", ok ? "[ok] " : "[ERR]", cmd);
  if (!ok) Serial.printf("#       reply: %s\n", resp.length() ? resp.c_str() : "(nothing)");
  return ok;
}

// ---------- Frame parser ----------
static const uint8_t MAGIC[8] = {0x02,0x01,0x04,0x03,0x06,0x05,0x08,0x07};
static const size_t HDR_LEN = 40;
static uint8_t buf[16384];
static size_t  len = 0, need = 0, mi = 0;
enum State { SYNC, HDR, BODY } st = SYNC;

static inline uint32_t rd32(const uint8_t* p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline int16_t  rd16s(const uint8_t* p) { int16_t v; memcpy(&v, p, 2); return v; }
static inline float    rdf(const uint8_t* p)  { float v; memcpy(&v, p, 4); return v; }

#define MAX_PTS 64
struct Pt { float x, y, z, v, snr; };
static Pt pts[MAX_PTS];
static size_t npts = 0;

static void addPoint(float x, float y, float z, float v, float snr) {
  if (npts < MAX_PTS && isfinite(x) && isfinite(y) && isfinite(z) && isfinite(v))
    pts[npts++] = {x, y, z, v, snr};
}

// ---------- Closest-to-lift tracking ----------
enum Src : uint8_t { SRC_NONE = 0, SRC_TOF1 = 1, SRC_TOF2, SRC_TOF3, SRC_TOF4, SRC_RADAR = 5 };
// Per source: closest lift distance in its latest frame (INFINITY = nothing valid), where it was, and when.
static float    best[6]     = {INFINITY, INFINITY, INFINITY, INFINITY, INFINITY, INFINITY};
static float    bestX[6], bestY[6];
static uint32_t bestAt[6]   = {0, 0, 0, 0, 0, 0};
static bool     bestSeen[6] = {false, false, false, false, false, false};
static bool     radarStarted = false;   // config reached sensorStart OK

static void setCandidate(uint8_t src, float d, float wx, float wy) {
  best[src] = d; bestX[src] = wx; bestY[src] = wy; bestAt[src] = millis(); bestSeen[src] = true;
}

void radarCandidate() {
  float b = INFINITY, bx = 0, by = 0;
  for (size_t i = 0; i < npts; i++) {
    const Pt &p = pts[i];
    if (fabsf(p.v) < RADAR_MIN_SPEED) continue;
    if (sqrtf(p.x * p.x + p.y * p.y + p.z * p.z) > RADAR_MAX_RANGE) continue;
    float wx, wy;
    float d = radarLiftDist(p.x, p.y, p.z, RADAR_TILT_DEG, RADAR_MOUNT, LIFT, &wx, &wy);
    if (d >= 0 && d < b) { b = d; bx = wx; by = wy; }
  }
  setCandidate(SRC_RADAR, b, bx, by);
}

void parseFrame(const uint8_t* f, size_t n) {
  uint32_t frameNum = rd32(f + 20);
  uint32_t numTlv   = rd32(f + 32);
  npts = 0;

  size_t off = HDR_LEN;
  for (uint32_t t = 0; t < numTlv; t++) {
    if (off + 8 > n) break;
    uint32_t type = rd32(f + off);
    uint32_t tlen = rd32(f + off + 4);
    off += 8;
    if (off + tlen > n) break;
    const uint8_t* p = f + off;

    if (type == 301 && tlen >= 20) {
      // Compressed point cloud: header floats xyzUnit, dopplerUnit, snrUnit, noiseUnit; uint16 num[2]
      // point: int16 x, y, z, doppler; uint8 snr, noise (10 bytes)
      float xyzU = rdf(p), dopU = rdf(p + 4), snrU = rdf(p + 8);
      size_t np = (tlen - 20) / 10;
      for (size_t i = 0; i < np; i++) {
        const uint8_t* q = p + 20 + i * 10;
        addPoint(rd16s(q) * xyzU, rd16s(q + 2) * xyzU, rd16s(q + 4) * xyzU,
                 rd16s(q + 6) * dopU, q[8] * snrU);
      }
    } else if (type == 1) {
      // Classic float point cloud: x, y, z, v (16 bytes each)
      size_t np = tlen / 16;
      for (size_t i = 0; i < np; i++) {
        const uint8_t* q = p + i * 16;
        addPoint(rdf(q), rdf(q + 4), rdf(q + 8), rdf(q + 12), 0);
      }
    }
    off += tlen;
  }

  radarCandidate();
  Serial.printf("{\"f\":%lu,\"p\":[", (unsigned long)frameNum);
  for (size_t i = 0; i < npts; i++) {
    Serial.printf("%s[%.2f,%.2f,%.2f,%.2f,%.0f]", i ? "," : "",
                  pts[i].x, pts[i].y, pts[i].z, pts[i].v, pts[i].snr);
  }
  Serial.print("]}\n");
}

void pumpRadar() {
  while (Radar.available()) {
    uint8_t b = Radar.read();
    switch (st) {
      case SYNC:
        if (b == MAGIC[mi]) {
          buf[mi++] = b;
          if (mi == 8) { len = 8; st = HDR; }
        } else {
          mi = (b == MAGIC[0]) ? 1 : 0;
          if (mi) buf[0] = b;
        }
        break;
      case HDR:
        buf[len++] = b;
        if (len == HDR_LEN) {
          need = rd32(buf + 12);                    // totalPacketLen
          if (need < HDR_LEN || need > sizeof(buf)) { st = SYNC; mi = 0; }
          else if (need == HDR_LEN) { parseFrame(buf, len); st = SYNC; mi = 0; }
          else st = BODY;
        }
        break;
      case BODY:
        buf[len++] = b;
        if (len >= need) { parseFrame(buf, len); st = SYNC; mi = 0; }
        break;
    }
  }
}

// ---------- ToF (4x VL53L8CX via TCA9548A) ----------
static const int SDA_PIN = 9;
static const int SCL_PIN = 8;
static const uint8_t TCAADDR = 0x70;
static const uint8_t N_TOF = 4;
static const uint8_t TOF_CH[N_TOF] = {0, 1, 2, 3};   // mux channel each sensor is on
static const uint8_t TOF_RES = VL53L8CX_RESOLUTION_4X4;
static const uint8_t TOF_HZ = 15;    // 4x4 reads are ~4x smaller than 8x8; 4x4 allows up to 60

// lpn pin -1: unused, the mux does the isolation
VL53L8CX tof[N_TOF] = {VL53L8CX(&Wire, -1), VL53L8CX(&Wire, -1), VL53L8CX(&Wire, -1), VL53L8CX(&Wire, -1)};
bool tofOk[N_TOF] = {false, false, false, false};
VL53L8CX_ResultsData tofData;

static int8_t curCh = -2;
bool tcaSelect(uint8_t ch) {       // must precede every access to sensor on that channel
  if (curCh == (int8_t)ch) return true;
  Wire.beginTransmission(TCAADDR);
  Wire.write(1 << ch);
  if (Wire.endTransmission() != 0) { curCh = -2; return false; }
  curCh = ch;
  return true;
}

// A failed sensor is skipped (no halt) so the radar keeps working.
bool bringUpTof(int i) {
  if (!tcaSelect(TOF_CH[i])) { Serial.printf("# TOF%d: mux not answering at 0x%02X\n", i + 1, TCAADDR); return false; }
  Wire.beginTransmission(0x29);
  if (Wire.endTransmission() != 0) { Serial.printf("# TOF%d: nothing at 0x29 on mux ch %u\n", i + 1, TOF_CH[i]); return false; }
  VL53L8CX &t = tof[i];
  t.begin();
  Serial.printf("# TOF%d (ch %u, %s): uploading firmware...\n", i + 1, TOF_CH[i], TOF_LABEL[i]);
  uint8_t status = t.init();
  if (status) { Serial.printf("# TOF%d init failed (status %u)\n", i + 1, status); return false; }
  uint8_t st2 = t.set_resolution(TOF_RES);
  if (!st2) st2 = t.set_ranging_frequency_hz(TOF_HZ);
  if (!st2) st2 = t.set_target_order(VL53L8CX_TARGET_ORDER_CLOSEST);   // nearest target per zone, not strongest
  if (!st2) st2 = t.start_ranging();
  if (st2) { Serial.printf("# TOF%d config failed (status %u)\n", i + 1, st2); return false; }
  Serial.printf("# TOF%d ranging\n", i + 1);
  return true;
}

void emitTof(int id, const VL53L8CX_ResultsData &r) {
  float b = INFINITY, bx = 0, by = 0;
  Serial.printf("{\"tof\":%d,\"d\":[", id);
  for (uint8_t z = 0; z < 16; z++) {
    uint8_t idx = VL53L8CX_NB_TARGET_PER_ZONE * z;
    uint8_t ts = r.target_status[idx];
    // 5 / 9 = valid; 6 = valid, lower confidence (counted, as in MultiSensorAngleCalibration: missing a near object is worse)
    bool valid = r.nb_target_detected[z] > 0 && (ts == 5 || ts == 6 || ts == 9);
    Serial.printf("%s%d", z ? "," : "", valid ? (int)r.distance_mm[idx] : -1);
    if (valid && r.distance_mm[idx] > 0) {
      // trig per zone: this zone's own angle, not the sensor's centre line
      float wx, wy;
      float d = tofZoneLiftDist(z, 4, r.distance_mm[idx], TOF_YAW_DEG[id - 1], TOF_DOWN_DEG[id - 1], TOF_MOUNT[id - 1], LIFT, &wx, &wy);
      if (d >= 0 && d < b) { b = d; bx = wx; by = wy; }
    }
  }
  Serial.print("]}\n");
  setCandidate((uint8_t)id, b, bx, by);   // SRC_TOF1..4 == 1..4
}

void pollTof(int i) {
  if (!tofOk[i] || !tcaSelect(TOF_CH[i])) return;
  uint8_t ready = 0;
  if (tof[i].check_data_ready(&ready) == 0 && ready && tof[i].get_ranging_data(&tofData) == 0) emitTof(i + 1, tofData);
}

// ---------- Hazard packet (layout must match the wristband's HazardPacket) ----------
struct __attribute__((packed)) HazardPacket {
  uint8_t seq;
  uint8_t sector;       // 0-7 (0 = FRONT, clockwise), 0xFF = clear
  uint8_t distance_cm;  // 255 = out of range / unknown
  uint8_t urgency;      // 0 clear, 1 caution, 2 warning, 3 danger
  uint8_t flags;        // bit0 multi-object, bit1 hub sensor fault
  uint8_t reserved;
};
static const uint8_t FLAG_MULTI_OBJECT = 0x01, FLAG_SENSOR_FAULT = 0x02;

static HazardPacket hazard = {0, 0xFF, 255, 0, 0, 0};
static portMUX_TYPE hazardMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool hazardReady = false;   // first packet computed
static volatile uint32_t hazardBuiltAt = 0; // millis() of the last updateHazard() build
static const uint32_t HAZARD_STALE_MS = 300; // older than this = the sensor loop is stuck: stop sending
static volatile bool bleConnected = false;

static const char* srcName(uint8_t s) {
  static const char* N[] = {"null", "\"tof1\"", "\"tof2\"", "\"tof3\"", "\"tof4\"", "\"radar\""};
  return s < 6 ? N[s] : "null";
}

// Runs in loop(): picks the closest fresh object to the lift and builds the packet the BLE task sends.
void updateHazard() {
  static uint32_t lastBuild = 0;
  static uint8_t seq = 0;
  uint32_t now = millis();
  if (now - lastBuild < SEND_PERIOD_MS) return;
  lastBuild = now;

  uint8_t src = SRC_NONE, nearSources = 0;
  float d = INFINITY;
  bool fault = RADAR_EXPECTED && !radarStarted;
  for (uint8_t k = 1; k <= 5; k++) {
    bool expected = (k == SRC_RADAR) ? RADAR_EXPECTED : TOF_EXPECTED[k - 1];
    bool fresh = bestSeen[k] && now - bestAt[k] <= FRESH_MS;
    if (expected && !fresh) fault = true;            // dead, unplugged, or stalled sensor
    if (!fresh) continue;
    if (best[k] < CAUTION_M) nearSources++;
    if (best[k] < d) { d = best[k]; src = k; }
  }

  HazardPacket h;
  h.seq = seq++;
  h.reserved = 0;
  h.flags = (fault ? FLAG_SENSOR_FAULT : 0) | (nearSources >= 2 ? FLAG_MULTI_OBJECT : 0);
  if (src == SRC_NONE) {
    h.sector = 0xFF; h.distance_cm = 255; h.urgency = 0;
  } else {
    h.sector = sectorOf(bestX[src], bestY[src]);
    float cm = d * 100.0f;
    h.distance_cm = cm >= 254.5f ? 255 : (uint8_t)lroundf(cm);
    h.urgency = d < DANGER_M ? 3 : d < WARNING_M ? 2 : d < CAUTION_M ? 1 : 0;
    if (h.urgency == 0) h.sector = 0xFF;            // nothing close enough to point at
  }
  portENTER_CRITICAL(&hazardMux);
  hazard = h;
  hazardReady = true;
  hazardBuiltAt = now;
  portEXIT_CRITICAL(&hazardMux);

#if ECHO_NEAR
  if (src == SRC_NONE) Serial.printf("{\"near\":null,\"src\":null,\"seq\":%u,\"sector\":255,\"urg\":0,\"flags\":%u,\"ble\":%d}\n",
                                     h.seq, h.flags, (int)bleConnected);
  else Serial.printf("{\"near\":%.3f,\"src\":%s,\"seq\":%u,\"sector\":%u,\"urg\":%u,\"flags\":%u,\"ble\":%d}\n",
                     d, srcName(src), h.seq, h.sector, h.urgency, h.flags, (int)bleConnected);
#endif
}

// ---------- BLE hub task (core 0): find the wristband, connect, write HazardPacket every 100 ms ----------
class HubClientCB : public BLEClientCallbacks {
  void onConnect(BLEClient*) override {}
  void onDisconnect(BLEClient*) override { bleConnected = false; }
};

static void bleTask(void*) {
  BLEUUID svcUuid(WB_SERVICE_UUID), chrUuid(WB_HAZARD_UUID);
  BLEClient* client = BLEDevice::createClient();
  client->setClientCallbacks(new HubClientCB());
  BLEScan* scan = BLEDevice::getScan();
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
  BLERemoteCharacteristic* chr = nullptr;

  for (;;) {
    if (!bleConnected || !client->isConnected()) {
      bleConnected = false;
      chr = nullptr;
      // 1. scan 2 s for a device advertising the hazard service
      BLEScanResults* res = scan->start(2, false);
      BLEAdvertisedDevice* found = nullptr;
      for (int i = 0; res && i < res->getCount(); i++) {
        BLEAdvertisedDevice dev = res->getDevice(i);
        if (dev.haveServiceUUID() && dev.isAdvertisingService(svcUuid)) { found = new BLEAdvertisedDevice(dev); break; }
      }
      scan->clearResults();
      if (!found) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
      Serial.printf("# BLE: wristband found at %s, connecting\n", found->getAddress().toString().c_str());
      // 2. connect and look up the hazard characteristic
      bool ok = client->connect(found);
      delete found;
      if (ok) {
        BLERemoteService* svc = client->getService(svcUuid);
        chr = svc ? svc->getCharacteristic(chrUuid) : nullptr;
      }
      if (!ok || !chr) {
        Serial.println("# BLE: connect / service lookup failed, retrying");
        if (client->isConnected()) client->disconnect();
        vTaskDelay(pdMS_TO_TICKS(500));
        continue;
      }
      bleConnected = true;
      Serial.println("# BLE: connected to wristband, streaming hazard packets");
    }
    // 3. stream: write-without-response, same 100 ms cadence as updateHazard().
    // Only send FRESH packets. If the sensor loop stalls (e.g. an I2C hang after unplugging a ToF),
    // re-sending the last packet would freeze the wristband on old data; going silent instead
    // makes its 400 ms watchdog show LOST SIGNAL.
    static bool staleReported = false;
    bool fresh = hazardReady && (millis() - hazardBuiltAt) <= HAZARD_STALE_MS;
    if (fresh) {
      HazardPacket h;
      portENTER_CRITICAL(&hazardMux);
      h = hazard;
      portEXIT_CRITICAL(&hazardMux);
      chr->writeValue((uint8_t*)&h, sizeof(h), false);
      staleReported = false;
    } else if (hazardReady && !staleReported) {
      Serial.println("# BLE: sensor loop stalled, not sending (wristband will show LOST SIGNAL)");
      staleReported = true;
    }
    vTaskDelay(pdMS_TO_TICKS(SEND_PERIOD_MS));
    if (!client->isConnected()) {
      bleConnected = false;
      Serial.println("# BLE: wristband disconnected, scanning again");
    }
  }
}

void bleBegin() {
  BLEDevice::init("SafeLifts-Hub");
  xTaskCreatePinnedToCore(bleTask, "bleHub", 8192, nullptr, 1, nullptr, 0);
  Serial.println("# BLE hub started, scanning for SafeLifts-Wristband");
}

// ---------- Main ----------
void setup() {
  Serial.begin(115200);
  delay(1500);
  Radar.setRxBufferSize(8192);
  Radar.begin(RADAR_BAUD, SERIAL_8N1, RADAR_RX, RADAR_TX);
  delay(300);

#if BRIDGE_MODE
  Serial.println("Bridge mode: type CLI commands (e.g. 'version').");
#else
  // ToF first: its firmware upload takes seconds and the radar is not streaming yet.
  Wire.setPins(SDA_PIN, SCL_PIN);
  Wire.begin();
  Wire.setClock(400000);           // TCA9548A max; if bring-up is flaky try 100000
  for (int i = 0; i < N_TOF; i++) tofOk[i] = bringUpTof(i);

  Serial.println("\n# --- IWRL6432 bring-up ---");
  if (!sendCmd("version", 2000)) {
    Serial.println("# No reply to 'version'. Check: TX/RX not swapped, SOP0->3V3,");
    Serial.println("# SOP1->GND, EVM power-cycled, and that demo firmware is flashed.");
  }
  for (int i = 0; i < CFG_N; i++) {
    if (!sendCmd(CFG[i])) { Serial.println("# config aborted"); break; }
    if (i == CFG_N - 1) radarStarted = true;       // sensorStart succeeded
    delay(50);
  }
  bleBegin();
  Serial.println("# --- streaming ---");
#endif
}

void loop() {
#if BRIDGE_MODE
  while (Serial.available()) Radar.write(Serial.read());
  while (Radar.available())  Serial.write(Radar.read());
#else
  pumpRadar();
  for (int i = 0; i < N_TOF; i++) pollTof(i);
  updateHazard();
#endif
}
