/*
 * SafeLifts Wristband DEMO v4.4 - "backup camera" display + distance-step haptics
 *
 * Board: Seeed XIAO nRF52840 Sense
 * Libraries: Adafruit SSD1306, Adafruit GFX Library, Adafruit DRV2605 Library
 * Display: Adafruit 938, 1.3" monochrome 128x64 OLED, STEMMA QT (SSD1306, I2C 0x3C or 0x3D)
 * v4.4: back to the SSD1306 driver. The Adafruit 938 uses an SSD1306, NOT an SH1106
 *       (v4.2/4.3 used the SH1106 library, which never turns on the SSD1306 charge pump,
 *       so the panel stayed dark). The OLED address is now auto-detected (0x3C or 0x3D).
 * v4.3: the OLED is now retried every second until it answers, so a display that was
 * not making contact at power-up (hand-held, loose header) comes alive when contact returns.
 * (v4.2: switched from the SSD1306 library; v4.1 was the 0.96" SSD1306 build)
 *
 * Receives the SAME 6-byte HazardPacket the ESP32-S3 sketch (radar_tof_mux_esp32s3)
 * already writes to this wristband (same UUIDs as v3.4). Nothing needs to change
 * on the ESP32 side.
 *
 * Wiring unchanged: OLED + DRV2605L on SDA = D4, SCL = D5.
 *
 * ---------------------------------------------------------------------
 * DEMO BEHAVIOUR (distance = distance from the LIFT edge, from the packet)
 *
 *  OLED
 *    > 3 ft / nothing detected   big CLEAR
 *    3 ft - 1.5 ft distance in feet + direction, redrawn once per second
 *    < 1.5 ft      same screen, redrawn every 0.25 s
 *    Direction     sector name from the packet (FRONT-LEFT, FRONT, ...) plus
 *                  parking-sensor arcs that point that way and fill as it gets closer.
 *
 *  HAPTIC
 *    One beep each time the object comes inside:
 *        3.0, 2.5, 2.0 ft, then every 0.2 ft: 1.8, 1.6, 1.4, 1.2, 1.0 ft
 *    Inside 1.0 ft: repeating buzz pulses (4 per second) until it backs out.
 *    Beeps fire only on the way IN. Backing out is silent and re-arms the steps.
 *
 *  UNCHANGED SAFETY BEHAVIOUR (from v3.4)
 *    Link lost / watchdog 400 ms  -> inverted LOST SIGNAL screen + long buzz
 *    Hub sensor-fault flag, no object -> demo: CLEAR + small SENSOR FAULT line (see FAULT_TAKES_OVER_SCREEN)
 *    Hub sensor-fault flag WITH an object -> normal range screen plus a "FLT" tag
 *
 * ---------------------------------------------------------------------
 * BENCH TEST WITHOUT THE SENSORS (Serial Monitor, 115200, line ending Newline):
 *    d 2.4        pretend an object is 2.4 ft away (FRONT)
 *    d 2.4 7      same, sector 7 = FRONT-LEFT   (0 FRONT, 1 FRONT-RIGHT, 2 RIGHT, 6 LEFT, 7 FRONT-LEFT)
 *    d clear      pretend nothing is there
 *    sweep        object slowly approaches from 4 ft to 0.5 ft and back, repeating
 *    fault on|off set / clear the sensor-fault flag in the pretend packets
 *    d off        stop pretending, go back to real BLE data
 */

#include <bluefruit.h>

#if defined(USE_TINYUSB)
#include <Adafruit_TinyUSB.h>
#endif

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>  // Adafruit 938 1.3" OLED uses the SSD1306 controller
#include <Adafruit_DRV2605.h>

// =====================================================================
// DEMO TUNING - everything you might want to change is in this block
// =====================================================================
const float    FT_CM            = 30.48f;
const float    STEP_FT[]        = { 3.0f, 2.5f, 2.0f, 1.8f, 1.6f, 1.4f, 1.2f, 1.0f };  // beep when crossed going IN (must be descending)
const uint8_t  N_STEPS          = sizeof(STEP_FT) / sizeof(STEP_FT[0]);
const float    FAST_ZONE_FT     = 1.5f;     // inside this the OLED updates fast
const uint32_t SLOW_UPDATE_MS   = 1000;     // OLED refresh between 3 ft and 1.5 ft
const uint32_t FAST_UPDATE_MS   = 250;      // OLED refresh inside 1.5 ft
const float    HYST_CM          = 4.0f;     // must back out this far past a step before it re-arms (stops flutter at a boundary)
const uint16_t BEEP_MS          = 100;      // length of one step beep
const float    DISPLAY_MAX_FT   = 10.0f;    // OLED shows distance + direction out to here; beeps still start at 3 ft
// Hub sensor-fault flag while NOTHING is in range:
//   false (demo) = big CLEAR stays up, with a small "SENSOR FAULT" line under it and no fault clicks
//   true  (real) = v3.4 behaviour: full SENSOR FAULT / CLEAR NOT CONFIRMED screen plus triple-click haptic
const bool     FAULT_TAKES_OVER_SCREEN = false;

// Inside the last step (1 ft): repeating pulses. {ms, amplitude 0-127}
const uint16_t INSIDE_ON_MS     = 120;
const uint16_t INSIDE_OFF_MS    = 130;      // 120 + 130 = 4 pulses per second
const uint8_t  INSIDE_AMP       = 127;

const bool     DEBUG_STATUS     = true;     // STATUS line every 2 s + level changes
const bool     DEBUG_RX         = false;    // print every packet (10 per second)
const bool     TEST_MUTE_LOST_HAPTIC = false;  // must stay false for real use

// ---------------------------------------------------------------------
// UUIDs (least-significant byte first) - identical to v3.4
// ---------------------------------------------------------------------
const uint8_t HAZARD_SERVICE_UUID[16] =
{
  0x49, 0xF5, 0x06, 0x79, 0x11, 0x61, 0x79, 0x8D,
  0x92, 0x45, 0x91, 0x4D, 0xE0, 0x70, 0x02, 0xF2
};
const uint8_t HAZARD_CHAR_UUID[16] =
{
  0x03, 0x29, 0x71, 0xE4, 0xA0, 0x97, 0x75, 0xBD,
  0x7F, 0x44, 0x73, 0x7F, 0x3C, 0x4F, 0x5D, 0x09
};

BLEService        hazardService(HAZARD_SERVICE_UUID);
BLECharacteristic hazardChar(HAZARD_CHAR_UUID);

struct HazardPacket
{
  uint8_t seq;
  uint8_t sector;       // 0-7, 0xFF = nothing close enough to point at
  uint8_t distance_cm;  // low byte of distance in cm
  uint8_t urgency;      // 0=clear, 1=caution, 2=warning, 3=danger (not used for the demo logic)
  uint8_t flags;        // bit0 = multi-object, bit1 = hub sensor fault
  uint8_t distance_hi;  // high byte of distance in cm; distance = distance_cm | (distance_hi << 8), 0xFFFF = unknown
};

enum Sector : uint8_t
{
  SECTOR_FRONT = 0, SECTOR_FRONT_RIGHT, SECTOR_RIGHT, SECTOR_BACK_RIGHT,
  SECTOR_BACK, SECTOR_BACK_LEFT, SECTOR_LEFT, SECTOR_FRONT_LEFT,
  SECTOR_CLEAR = 0xFF
};

const uint8_t FLAG_MULTI_OBJECT = 0x01;
const uint8_t FLAG_SENSOR_FAULT = 0x02;

const char* const SECTOR_NAMES[8] =
{
  "FRONT", "FRONT-RIGHT", "RIGHT", "BACK-RIGHT",
  "BACK", "BACK-LEFT", "LEFT", "FRONT-LEFT"
};

// ---------------------------------------------------------------------
// Display
// ---------------------------------------------------------------------
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
// Adafruit 938: 0x3C or 0x3D depending on its address jumper; found automatically at startup.
uint8_t oledAddress = 0;

// Keep the I2C bus at 400 kHz during and after display updates (library default drops to 100 kHz after).
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1, 400000, 400000);
bool displayOK = false;

enum ScreenId : uint8_t
{
  SCREEN_NONE, SCREEN_SEARCHING, SCREEN_WAITING, SCREEN_LOST,
  SCREEN_BLANK, SCREEN_FAULT, SCREEN_RANGE
};
ScreenId lastScreen = SCREEN_NONE;

// ---------------------------------------------------------------------
// Haptics
// ---------------------------------------------------------------------
Adafruit_DRV2605 drv;
bool hapticOK = false;

#define HAP_REG_GO      0x0C
#define HAP_REG_STATUS  0x00

enum HapticPattern : uint8_t { HAP_NONE, HAP_INSIDE, HAP_LOST, HAP_FAULT };

struct HapticStep { uint16_t ms; uint8_t amp; };

const HapticStep PAT_INSIDE[] = { { INSIDE_ON_MS, INSIDE_AMP }, { INSIDE_OFF_MS, 0 } };
const HapticStep PAT_LOST[]   = { { 700, 110 }, { 1300, 0 } };
const HapticStep PAT_FAULT[]  = { { 50, 80 }, { 90, 0 }, { 50, 80 }, { 90, 0 }, { 50, 80 }, { 2600, 0 } };

struct PatternDef { const HapticStep* steps; uint8_t count; };

const PatternDef PATTERNS[] =
{
  { nullptr,    0 },
  { PAT_INSIDE, sizeof(PAT_INSIDE) / sizeof(PAT_INSIDE[0]) },
  { PAT_LOST,   sizeof(PAT_LOST)   / sizeof(PAT_LOST[0])   },
  { PAT_FAULT,  sizeof(PAT_FAULT)  / sizeof(PAT_FAULT[0])  }
};

HapticPattern hapPattern   = HAP_NONE;
uint8_t       hapStep      = 0;
uint32_t      hapStepStart = 0;
uint8_t       hapPatAmp    = 0;   // amplitude the looping pattern wants right now
uint8_t       hapLastAmp   = 0;   // last value actually written to the chip
bool          beepActive   = false;
uint32_t      beepEnd      = 0;
uint8_t       beepAmp      = 0;

// ---------------------------------------------------------------------
// Link state / watchdog (same as v3.4)
// ---------------------------------------------------------------------
enum LinkState { STATE_ADVERTISING, STATE_WAITING_FIRST, STATE_OK, STATE_LOST_SIGNAL };

const uint32_t WATCHDOG_TIMEOUT_MS     = 400;
const uint32_t FIRST_PACKET_TIMEOUT_MS = 3000;

volatile LinkState currentState = STATE_ADVERTISING;
volatile uint32_t  lastPacketMs = 0;

HazardPacket currentHazard = { 0, SECTOR_CLEAR, 0xFF, 0, 0, 0xFF };
volatile uint32_t hazardVersion = 0;

void readHazard(HazardPacket& out)
{
  for (int tries = 0; tries < 5; tries++)
  {
    uint32_t v1 = hazardVersion;
    __sync_synchronize();
    out = currentHazard;
    __sync_synchronize();
    uint32_t v2 = hazardVersion;
    if (v1 == v2 && (v1 & 1) == 0) return;
  }
}

// ---------------------------------------------------------------------
// Range tracking (the demo logic)
// ---------------------------------------------------------------------
uint16_t medBuf[3]     = { 0xFFFF, 0xFFFF, 0xFFFF };
bool     medInit       = false;
float    distCm        = 1000.0f;       // filtered distance, 1000 = nothing there
uint8_t  rangeLevel    = 0;             // 0 = beyond 3 ft, 1..N_STEPS = steps crossed going in
bool     fastZone      = false;
uint8_t  curSector     = SECTOR_FRONT;
bool     curFault      = false;
int      lastSeqSeen   = -1;
bool     inRange       = false;         // object inside DISPLAY_MAX_FT (screen shows it); beeps still follow STEP_FT

// Bench-test packet source (serial commands)
bool     simActive = false, simSweep = false, simFault = false;
float    simFt = 5.0f, simDir = -1.0f;
uint8_t  simSector = SECTOR_FRONT, simSeq = 0;
uint32_t simLast = 0;
HazardPacket simPkt = { 0, SECTOR_CLEAR, 0xFF, 0, 0, 0xFF };

// ---------------------------------------------------------------------
// BLE callbacks
// ---------------------------------------------------------------------
void connect_callback(uint16_t conn_handle)
{
  BLEConnection* connection = Bluefruit.Connection(conn_handle);
  char peer_name[32] = { 0 };
  connection->getPeerName(peer_name, sizeof(peer_name));
  Serial.print("Connected to: ");
  Serial.println(peer_name);
  currentState = STATE_WAITING_FIRST;
  lastPacketMs = millis();
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  Serial.print("Disconnected, reason = 0x");
  Serial.println(reason, HEX);
  currentState = STATE_LOST_SIGNAL;
}

void hazard_write_callback(uint16_t conn_handle, BLECharacteristic* chr,
                           uint8_t* data, uint16_t len)
{
  (void) conn_handle;
  (void) chr;

  if (len != sizeof(HazardPacket))
  {
    Serial.println("Hazard packet: bad length, ignoring");
    return;
  }

  HazardPacket incoming;
  memcpy(&incoming, data, sizeof(HazardPacket));

  hazardVersion++;
  __sync_synchronize();
  currentHazard = incoming;
  __sync_synchronize();
  hazardVersion++;

  lastPacketMs = millis();
  currentState = STATE_OK;

  if (DEBUG_RX)
  {
    Serial.printf("RX seq=%u sector=%u dist=%u urg=%u flags=0x%02X\n",
                  incoming.seq, incoming.sector, incoming.distance_cm, incoming.urgency, incoming.flags);
  }
}

// ---------------------------------------------------------------------
// setup()
// ---------------------------------------------------------------------
void setup()
{
  Serial.begin(115200);
  while (!Serial && millis() < 3000) delay(10);
  Serial.println("Boot - SafeLifts Wristband DEMO v4.3");

  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("SafeLifts-Wristband");

  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  hazardService.begin();
  hazardChar.setProperties(CHR_PROPS_WRITE_WO_RESP);
  hazardChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  hazardChar.setFixedLen(sizeof(HazardPacket));
  hazardChar.setWriteCallback(hazard_write_callback);
  hazardChar.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(hazardService);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  currentState = STATE_ADVERTISING;
  Serial.println("Advertising started");

  Wire.begin();
  Wire.setClock(400000);   // a full OLED frame takes ~25 ms instead of ~90 ms

  Serial.print("I2C scan:");
  int i2cFound = 0;
  for (uint8_t a = 1; a < 127; a++)
  {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); i2cFound++; }
  }
  Serial.println(i2cFound ? "" : " (nothing found)");

  tryInitDisplay();

  hapticOK = drv.begin();
  if (hapticOK)
  {
    drv.useLRA();
    drv.selectLibrary(6);
    Serial.println("Haptic auto-calibration (motor buzzes briefly)...");
    drv.setMode(DRV2605_MODE_AUTOCAL);
    drv.go();
    uint32_t t0 = millis();
    while ((drv.readRegister8(HAP_REG_GO) & 0x01) && (millis() - t0 < 2000)) delay(10);
    bool calFailed = (drv.readRegister8(HAP_REG_STATUS) & 0x08) != 0;
    Serial.println(calFailed ? "WARNING: auto-cal reported failure" : "Auto-cal OK");
    drv.setMode(DRV2605_MODE_REALTIME);
    drv.setRealtimeValue(0);
    hapLastAmp = 0;
    Serial.println("DRV2605L init OK");
  }
  else
  {
    Serial.println("DRV2605L init FAILED - check wiring/address");
  }
}

// Probe the OLED and start it. Safe to call repeatedly; does nothing once it is up.
// Probes 0x3C then 0x3D before calling begin(), which does not check the display is there.
void tryInitDisplay()
{
  if (displayOK) return;
  const uint8_t candidates[2] = { 0x3C, 0x3D };
  for (uint8_t i = 0; i < 2 && !displayOK; i++)
  {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() != 0) continue;
    // SSD1306_SWITCHCAPVCC: generate the panel voltage from the on-chip charge pump.
    if (display.begin(SSD1306_SWITCHCAPVCC, candidates[i]))
    {
      oledAddress = candidates[i];
      displayOK = true;
      lastScreen = SCREEN_NONE;   // force a full redraw of whatever screen is current
      display.clearDisplay();
      display.display();
      Serial.printf("OLED init OK at 0x%02X\n", oledAddress);
    }
  }
  if (!displayOK)
  {
    static bool saidSo = false;
    if (!saidSo) { Serial.println("OLED not answering at 0x3C or 0x3D - will keep retrying every second"); saidSo = true; }
  }
}

// ---------------------------------------------------------------------
// loop()
// ---------------------------------------------------------------------
void loop()
{
  uint32_t now = millis();

  static uint32_t lastOledTry = 0;
  if (!displayOK && now - lastOledTry >= 1000) { lastOledTry = now; tryInitDisplay(); }

  handleSerial();
  simTick(now);

  // --- Watchdog (skipped while bench-testing with fake packets) ---
  if (!simActive)
  {
    LinkState s = currentState;
    uint32_t lastPkt = lastPacketMs;
    int32_t  dt = (int32_t)(millis() - lastPkt);
    uint32_t elapsed = (dt < 0) ? 0 : (uint32_t)dt;

    if (s == STATE_OK && elapsed > WATCHDOG_TIMEOUT_MS)
    {
      currentState = STATE_LOST_SIGNAL;
      Serial.println("WATCHDOG: no fresh packet in time - fail-safe");
    }
    else if (s == STATE_WAITING_FIRST && elapsed > FIRST_PACKET_TIMEOUT_MS)
    {
      currentState = STATE_LOST_SIGNAL;
      Serial.println("WATCHDOG: connected but no first packet - fail-safe");
    }
  }

  LinkState state = simActive ? STATE_OK : currentState;

  switch (state)
  {
    case STATE_ADVERTISING:
      resetRange();
      updateDisplay_Searching();
      hapticSet(HAP_NONE);
      break;

    case STATE_WAITING_FIRST:
      resetRange();
      updateDisplay_Waiting();
      hapticSet(HAP_NONE);
      break;

    case STATE_OK:
    {
      HazardPacket h;
      if (simActive) h = simPkt; else readHazard(h);

      if ((int)h.seq != lastSeqSeen || !medInit)
      {
        lastSeqSeen = h.seq;
        rangeUpdate(h);
      }

      if (!inRange)
      {
        if (curFault && FAULT_TAKES_OVER_SCREEN)
        {
          updateDisplay_Fault();
          hapticSet(HAP_FAULT);
        }
        else
        {
          updateDisplay_Clear(curFault);
          hapticSet(HAP_NONE);
        }
      }
      else
      {
        updateDisplay_Range(now);
        hapticSet(rangeLevel >= N_STEPS ? HAP_INSIDE : HAP_NONE);
      }
      break;
    }

    case STATE_LOST_SIGNAL:
      resetRange();
      updateDisplay_LostSignal();
      hapticSet(TEST_MUTE_LOST_HAPTIC ? HAP_NONE : HAP_LOST);
      break;
  }

  hapticTick();

  static uint32_t lastStatusMs = 0;
  if (DEBUG_STATUS && now - lastStatusMs >= 2000)
  {
    lastStatusMs = now;
    Serial.printf("STATUS state=%d level=%u dist_cm=%d oled=%d haptic=%d%s\n",
                  (int)state, rangeLevel, (distCm >= 999.0f) ? -1 : (int)distCm,
                  (int)displayOK, (int)hapticOK, simActive ? " [SIM]" : "");
  }

  delay(10);
}

// ---------------------------------------------------------------------
// Range logic
// ---------------------------------------------------------------------
void resetRange()
{
  medInit = false;
  rangeLevel = 0;
  fastZone = false;
  distCm = 1000.0f;
  curFault = false;
  inRange = false;
  lastSeqSeen = -1;
  beepActive = false;
}

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c)
{
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { uint16_t t = b; b = c; c = t; }
  if (a > b) { uint16_t t = a; a = b; b = t; }
  return b;
}

// Called once per NEW packet.
void rangeUpdate(const HazardPacket& h)
{
  curFault = (h.flags & FLAG_SENSOR_FAULT) != 0;

  // The hub sends sector 0xFF when nothing is inside its 3 ft caution range,
  // so "object present" = valid sector AND a real distance.
  uint16_t cm16 = h.distance_cm | ((uint16_t)h.distance_hi << 8);
  bool present = (h.sector <= SECTOR_FRONT_LEFT) && (cm16 != 0xFFFF);
  uint16_t e = present ? cm16 : 0xFFFF;
  if (present) curSector = h.sector;

  // Median of the last 3 packets: one bad ToF frame can't trigger a beep.
  if (!medInit) { medBuf[0] = medBuf[1] = medBuf[2] = e; medInit = true; }
  else          { medBuf[0] = medBuf[1]; medBuf[1] = medBuf[2]; medBuf[2] = e; }
  uint16_t med = median3(medBuf[0], medBuf[1], medBuf[2]);
  distCm = (med == 0xFFFF) ? 1000.0f : (float)med;

  // On-screen range: shows distance + direction out to DISPLAY_MAX_FT (beeps still start at 3 ft)
  if (!inRange && distCm < DISPLAY_MAX_FT * FT_CM)               inRange = true;
  else if (inRange && distCm > DISPLAY_MAX_FT * FT_CM + HYST_CM) inRange = false;

  // Steps crossed going in
  uint8_t raw = 0;
  for (uint8_t i = 0; i < N_STEPS; i++)
    if (distCm < STEP_FT[i] * FT_CM) raw = i + 1;

  if (raw > rangeLevel)
  {
    rangeLevel = raw;
    uint8_t amp = 70 + 8 * rangeLevel;           // gets a little stronger as it gets closer
    hapticBeep(amp > 127 ? 127 : amp);
    if (DEBUG_STATUS)
      Serial.printf("STEP %u/%u crossed: %d.%d ft (%d cm) sector=%u\n",
                    rangeLevel, N_STEPS, (int)(distCm / FT_CM), (int)(distCm * 10 / FT_CM) % 10, (int)distCm, curSector);
  }
  else
  {
    // Back out: a step only re-arms once we are HYST_CM past it
    while (rangeLevel > 0 && distCm > STEP_FT[rangeLevel - 1] * FT_CM + HYST_CM) rangeLevel--;
  }

  // OLED speed zone, with the same hysteresis idea
  if (!fastZone && distCm < FAST_ZONE_FT * FT_CM)                   fastZone = true;
  else if (fastZone && distCm > FAST_ZONE_FT * FT_CM + HYST_CM)     fastZone = false;
}

// ---------------------------------------------------------------------
// Bench-test: serial commands and fake packet generator
// ---------------------------------------------------------------------
void handleSerial()
{
  static char line[32];
  static uint8_t n = 0;
  while (Serial.available())
  {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') { if (n < sizeof(line) - 1) line[n++] = c; continue; }
    line[n] = 0; n = 0;

    float ft; int sec;
    if (strcmp(line, "d off") == 0)        { simActive = false; simSweep = false; Serial.println("SIM off (real BLE data)"); }
    else if (strcmp(line, "d clear") == 0) { simActive = true; simSweep = false; simFt = 9.0f; Serial.println("SIM: nothing there"); }
    else if (strcmp(line, "sweep") == 0)   { simActive = true; simSweep = true; simFt = 4.0f; simDir = -1.0f; Serial.println("SIM: sweep 4.0 ft <-> 0.5 ft"); }
    else if (strcmp(line, "fault on") == 0)  { simFault = true;  Serial.println("SIM fault flag ON"); }
    else if (strcmp(line, "fault off") == 0) { simFault = false; Serial.println("SIM fault flag OFF"); }
    else if (sscanf(line, "d %f %d", &ft, &sec) == 2) { simActive = true; simSweep = false; simFt = ft; simSector = (uint8_t)sec; Serial.println("SIM object set"); }
    else if (sscanf(line, "d %f", &ft) == 1)          { simActive = true; simSweep = false; simFt = ft; Serial.println("SIM object set"); }
    else if (line[0]) Serial.println("commands: d <ft> [sector] | d clear | sweep | fault on|off | d off");
  }
}

void simTick(uint32_t now)
{
  if (!simActive || now - simLast < 100) return;
  simLast = now;

  if (simSweep)
  {
    simFt += simDir * 0.03f;                      // 0.3 ft per second
    if (simFt <= 0.5f) simDir = 1.0f;
    if (simFt >= 4.0f) simDir = -1.0f;
  }

  float cm = simFt * FT_CM;
  simPkt.seq = simSeq++;
  simPkt.distance_cm = (cm >= 65000.0f) ? 0xFF : ((uint16_t)(cm + 0.5f) & 0xFF);
  simPkt.sector = (cm < 3.0f * FT_CM) ? simSector : SECTOR_CLEAR;   // like the hub: no sector beyond 3 ft
  simPkt.urgency = 0;
  simPkt.flags = simFault ? FLAG_SENSOR_FAULT : 0;
  simPkt.distance_hi = (cm >= 65000.0f) ? 0xFF : ((uint16_t)(cm + 0.5f) >> 8);
}

// ---------------------------------------------------------------------
// Display
// ---------------------------------------------------------------------
void drawCentered(const char* text, int16_t y, uint8_t size, uint16_t color = SSD1306_WHITE)
{
  int16_t x1, y1;
  uint16_t w, h;
  display.setTextSize(size);
  display.setTextColor(color);
  display.getTextBounds(text, 0, y, &x1, &y1, &w, &h);
  display.setCursor((SCREEN_WIDTH - (int16_t)w) / 2, y);
  display.print(text);
}

void updateDisplay_Searching()
{
  if (!displayOK || lastScreen == SCREEN_SEARCHING) return;
  display.clearDisplay();
  drawCentered("SEARCHING", 16, 2);
  drawCentered("for hub...", 40, 1);
  display.display();
  lastScreen = SCREEN_SEARCHING;
}

void updateDisplay_Waiting()
{
  if (!displayOK || lastScreen == SCREEN_WAITING) return;
  display.clearDisplay();
  drawCentered("CONNECTED", 16, 2);
  drawCentered("waiting for data...", 40, 1);
  display.display();
  lastScreen = SCREEN_WAITING;
}

void updateDisplay_LostSignal()
{
  if (!displayOK || lastScreen == SCREEN_LOST) return;
  display.clearDisplay();
  display.fillRect(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, SSD1306_WHITE);
  drawCentered("LOST",   6, 2, SSD1306_BLACK);
  drawCentered("SIGNAL", 26, 2, SSD1306_BLACK);
  drawCentered("CHECK HUB", 52, 1, SSD1306_BLACK);
  display.display();
  lastScreen = SCREEN_LOST;
}

void updateDisplay_Fault()
{
  if (!displayOK || lastScreen == SCREEN_FAULT) return;
  display.clearDisplay();
  display.drawRect(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, SSD1306_WHITE);
  display.drawRect(2, 2, SCREEN_WIDTH - 4, SCREEN_HEIGHT - 4, SSD1306_WHITE);
  drawCentered("SENSOR", 8, 2);
  drawCentered("FAULT", 27, 2);
  drawCentered("CLEAR NOT CONFIRMED", 50, 1);
  display.display();
  lastScreen = SCREEN_FAULT;
}

// Nothing in range: big CLEAR. If the hub is flagging a sensor fault and the demo setting lets
// CLEAR stay up, a small fault line sits under it so the fault is never completely hidden.
void updateDisplay_Clear(bool fault)
{
  if (!displayOK) return;
  static bool drawnFault = false;
  if (lastScreen == SCREEN_BLANK && drawnFault == fault) return;

  display.clearDisplay();
  if (fault)
  {
    drawCentered("CLEAR", 12, 3);
    drawCentered("! SENSOR FAULT !", 48, 1);
  }
  else
  {
    drawCentered("CLEAR", 20, 3);
  }
  display.display();
  lastScreen = SCREEN_BLANK;   // (screen id kept from the old blank screen: "nothing in range")
  drawnFault = fault;
}

// Parking-sensor arcs pointing toward the object, filled outside-in as it closes.
void drawArcs(uint8_t sector, uint8_t lit)
{
  const int ox = 30, oy = 54;            // front-centre of the lift icon
  const float a = sector * (PI / 4.0f);
  const float sx = sinf(a), cy = cosf(a);   // direction (sx, -cy); perpendicular (cy, sx)
  display.drawRect(20, 54, 21, 10, SSD1306_WHITE);   // the lift

  for (int i = 0; i < 4; i++)            // i = 0 innermost ... 3 outermost
  {
    float r = 12.0f + 7.0f * i;
    bool on = (3 - i) < lit;             // outermost lights first
    float px = ox + r * sx, py = oy - r * cy;
    if (on)
    {
      for (int k = 0; k < 2; k++)        // 2 px thick
      {
        float rr = r + k;
        float qx = ox + rr * sx, qy = oy - rr * cy;
        display.drawLine((int)roundf(qx - 7 * cy), (int)roundf(qy - 7 * sx),
                         (int)roundf(qx + 7 * cy), (int)roundf(qy + 7 * sx), SSD1306_WHITE);
      }
    }
    else
    {
      for (int k = -2; k <= 2; k++)      // faint dotted placeholder
        display.drawPixel((int)roundf(px + 3.5f * k * cy), (int)roundf(py + 3.5f * k * sx), SSD1306_WHITE);
    }
  }
}

void updateDisplay_Range(uint32_t now)
{
  if (!displayOK) return;

  static uint32_t lastDraw = 0;
  static bool drawnFast = false;
  bool due = (lastScreen != SCREEN_RANGE) || (fastZone != drawnFast) ||
             (now - lastDraw >= (fastZone ? FAST_UPDATE_MS : SLOW_UPDATE_MS));
  if (!due) return;
  lastDraw = now;
  drawnFast = fastZone;

  display.clearDisplay();

  // Direction name across the top
  drawCentered(SECTOR_NAMES[curSector & 7], 0, 1);
  if (curFault)
  {
    display.fillRect(100, 0, 28, 9, SSD1306_WHITE);
    display.setTextSize(1);
    display.setTextColor(SSD1306_BLACK);
    display.setCursor(103, 1);
    display.print("FLT");
  }

  drawArcs(curSector & 7, (rangeLevel + 1) / 2);   // 8 steps -> 4 arcs

  // Distance in feet, one decimal (integer math: float printf is not available on this core)
  int tenths = (int)(distCm / FT_CM * 10.0f + 0.5f);
  char buf[8];
  snprintf(buf, sizeof(buf), "%d.%d", tenths / 10, tenths % 10);
  display.setTextSize(3);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(68, 14);
  display.print(buf);
  display.setTextSize(1);
  display.setCursor(68, 40);
  display.print("ft");

  // Urgency tag from the distance itself
  const char* label; uint8_t kind;
  if      (distCm < 1.0f * FT_CM) { label = "DANGER";  kind = 2; }
  else if (distCm < 2.0f * FT_CM) { label = "WARNING"; kind = 1; }
  else if (distCm < 3.0f * FT_CM) { label = "CAUTION"; kind = 0; }
  else                            { label = "NEARBY";  kind = 0; }
  if (kind == 2)      { display.fillRect(64, 50, 64, 14, SSD1306_WHITE); display.setTextColor(SSD1306_BLACK); }
  else if (kind == 1) { display.drawRect(64, 50, 64, 14, SSD1306_WHITE); }
  display.setTextSize(1);
  display.setCursor(64 + (64 - 6 * (int)strlen(label)) / 2, 54);
  display.print(label);

  display.display();
  lastScreen = SCREEN_RANGE;
}

// ---------------------------------------------------------------------
// Haptics
// ---------------------------------------------------------------------
void hapticWrite(uint8_t amp)
{
  if (!hapticOK || amp == hapLastAmp) return;
  drv.setRealtimeValue(amp);
  hapLastAmp = amp;
}

void hapticSet(HapticPattern p)
{
  if (p == hapPattern) return;
  hapPattern   = p;
  hapStep      = 0;
  hapStepStart = millis();
  hapPatAmp    = (p == HAP_NONE) ? 0 : PATTERNS[p].steps[0].amp;
}

// One short beep that overlays whatever pattern is running.
void hapticBeep(uint8_t amp)
{
  beepAmp = amp;
  beepEnd = millis() + BEEP_MS;
  beepActive = true;
}

// Call every loop pass.
void hapticTick()
{
  uint32_t now = millis();

  if (hapPattern != HAP_NONE)
  {
    const PatternDef& def = PATTERNS[hapPattern];
    if (now - hapStepStart >= def.steps[hapStep].ms)
    {
      hapStep = (hapStep + 1) % def.count;
      hapStepStart = now;
      hapPatAmp = def.steps[hapStep].amp;
    }
  }

  bool beeping = beepActive && (int32_t)(beepEnd - now) > 0;
  if (!beeping) beepActive = false;
  hapticWrite(beeping ? beepAmp : hapPatAmp);
}
