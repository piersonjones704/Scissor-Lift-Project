/*
 * SafeLifts Wristband — BLE GATT setup + watchdog / fail-safe state machine
 *
 * Board: Seeed XIAO nRF52840 Sense
 * Library: Adafruit nRF52 Arduino core (Bluefruit)
 *
 * This file covers ONLY the BLE + watchdog logic. Display and haptic
 * driving are left as stub functions (updateDisplay / triggerHaptic) —
 * that's the next chapter. Wire your Adafruit_DRV2605 and OLED code
 * into those stub functions once this is validated.
 *
 * Role: this device is the GATT PERIPHERAL / SERVER. The hub (central/
 * client) connects to us and WRITES hazard packets into our Hazard
 * State characteristic. We never notify anyone — we just receive,
 * apply, and watch for staleness.
 */

#include <bluefruit.h>

// TinyUSB's Serial object isn't linked in on this board unless this
// header is included, even though Serial.print()/begin() compile fine
// without it — omitting it causes an "undefined reference to Serial"
// LINKER error, not a compile error, which is easy to miss.
#if defined(USE_TINYUSB)
#include <Adafruit_TinyUSB.h> // for Serial
#endif

// ---------------------------------------------------------------------
// UUIDs — GENERATE YOUR OWN. These are placeholders so this compiles;
// swap them for randomly generated 128-bit UUIDs before real use.
// Any online UUID v4 generator works. Both hub and wristband firmware
// must use the exact same values.
// ---------------------------------------------------------------------
const uint8_t HAZARD_SERVICE_UUID[16] =
{
  0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
  0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x01
};

const uint8_t HAZARD_CHAR_UUID[16] =
{
  0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
  0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x02
};

BLEService        hazardService(HAZARD_SERVICE_UUID);
BLECharacteristic hazardChar(HAZARD_CHAR_UUID);

// ---------------------------------------------------------------------
// Packet layout (matches the design doc — 6 bytes)
// ---------------------------------------------------------------------
struct HazardPacket
{
  uint8_t seq;
  uint8_t sector;       // 0-7, 0xFF = clear
  uint8_t distance_cm;  // 255 = out of range / unknown
  uint8_t urgency;      // 0=clear, 1=caution, 2=warning, 3=danger
  uint8_t flags;        // bit0 = multi-object, bit1 = hub sensor fault
  uint8_t reserved;
};

// Sector / urgency constants for readability elsewhere in your code
enum Sector : uint8_t
{
  SECTOR_FRONT = 0, SECTOR_FRONT_RIGHT, SECTOR_RIGHT, SECTOR_BACK_RIGHT,
  SECTOR_BACK, SECTOR_BACK_LEFT, SECTOR_LEFT, SECTOR_FRONT_LEFT,
  SECTOR_CLEAR = 0xFF
};

enum Urgency : uint8_t
{
  URGENCY_CLEAR = 0, URGENCY_CAUTION, URGENCY_WARNING, URGENCY_DANGER
};

// ---------------------------------------------------------------------
// Watchdog / link-state machine
// ---------------------------------------------------------------------
enum LinkState
{
  STATE_ADVERTISING,   // not connected yet, waiting for the hub
  STATE_OK,            // connected AND receiving fresh packets
  STATE_LOST_SIGNAL    // connected-but-stale, OR fully disconnected
};

// Tune this from real testing. Rule of thumb: ~3x the hub's intended
// write interval. If the hub writes every 100 ms, 300-500 ms gives
// margin for the occasional dropped write without false-triggering
// fail-safe on normal jitter.
const uint32_t WATCHDOG_TIMEOUT_MS = 400;

volatile LinkState currentState   = STATE_ADVERTISING;
volatile uint8_t   lastSeq        = 0;
volatile uint32_t  lastPacketMs   = 0;
volatile bool      hasReceivedOne = false; // guards against a stale
                                            // lastSeq matching a fresh
                                            // packet by coincidence on
                                            // first-ever connection

HazardPacket currentHazard = { 0, SECTOR_CLEAR, 255, URGENCY_CLEAR, 0, 0 };

// ---------------------------------------------------------------------
// BLE callbacks
// ---------------------------------------------------------------------

// Fires when the hub connects to us.
void connect_callback(uint16_t conn_handle)
{
  BLEConnection* connection = Bluefruit.Connection(conn_handle);
  char peer_name[32] = { 0 };
  connection->getPeerName(peer_name, sizeof(peer_name));

  Serial.print("Connected to: ");
  Serial.println(peer_name);

  // Being connected is NOT the same as being healthy — stay in
  // STATE_ADVERTISING's safety posture until the first real packet
  // arrives. Reset the watchdog clock so we don't immediately time
  // out before the hub has had a chance to send anything.
  hasReceivedOne = false;
  lastPacketMs = millis();
  // currentState stays whatever it was; loop() decides once data
  // arrives or the timeout expires.
}

// Fires on ANY disconnect — this is the fast path to fail-safe.
// Don't wait for the seq-timeout to catch this; we already know.
void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  Serial.print("Disconnected, reason = 0x");
  Serial.println(reason, HEX);

  currentState = STATE_LOST_SIGNAL;
  // Bluefruit auto-resumes advertising after disconnect by default
  // in most examples, but confirm this in your setup() — if not,
  // call Bluefruit.Advertising.start(0) here explicitly.
}

// Fires when the hub WRITES a new hazard packet into our characteristic.
void hazard_write_callback(uint16_t conn_handle, BLECharacteristic* chr,
                            uint8_t* data, uint16_t len)
{
  (void) conn_handle;
  (void) chr;

  if (len != sizeof(HazardPacket))
  {
    // Malformed packet — do NOT apply it, and do NOT count it as a
    // fresh watchdog tick. A garbled write should look the same to
    // the watchdog as no write at all.
    Serial.println("Hazard packet: bad length, ignoring");
    return;
  }

  HazardPacket incoming;
  memcpy(&incoming, data, sizeof(HazardPacket));

  // seq is allowed to repeat only across a reconnect. Within one
  // connection, treat every write as fresh regardless of seq value —
  // seq's real job is letting the WATCHDOG detect staleness by
  // comparing against elapsed time, not by comparing seq deltas.
  currentHazard  = incoming;
  lastSeq        = incoming.seq;
  lastPacketMs   = millis();
  hasReceivedOne = true;
  currentState   = STATE_OK;
}

// ---------------------------------------------------------------------
// setup()
// ---------------------------------------------------------------------
void setup()
{
  Serial.begin(115200);

  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("SafeLifts-Wristband");

  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  // --- Hazard Service ---
  hazardService.begin();

  hazardChar.setProperties(CHR_PROPS_WRITE_WO_RESP);
  // Open permission shown for bring-up. Once you've validated bonding,
  // switch WRITE permission to SECMODE_ENC_NO_MITM so only the bonded
  // hub can write — see the pairing/bonding note from the design doc.
  hazardChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  hazardChar.setFixedLen(sizeof(HazardPacket));
  hazardChar.setWriteCallback(hazard_write_callback);
  hazardChar.begin();

  // --- Advertising ---
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(hazardService);
  Bluefruit.Advertising.addName();

  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244); // 20ms - 152.5ms, units of 0.625ms
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0); // 0 = advertise forever until connected

  currentState = STATE_ADVERTISING;
}

// ---------------------------------------------------------------------
// loop()
// ---------------------------------------------------------------------
void loop()
{
  // --- Watchdog check ---
  // Only matters once we've received at least one packet on this
  // connection; before that, STATE_ADVERTISING / the connect callback
  // already reflect "no data yet" honestly.
  if (hasReceivedOne && currentState == STATE_OK)
  {
    uint32_t elapsed = millis() - lastPacketMs;
    if (elapsed > WATCHDOG_TIMEOUT_MS)
    {
      currentState = STATE_LOST_SIGNAL;
      Serial.println("WATCHDOG: no fresh packet in time — fail-safe");
    }
  }

  // --- Act on current state ---
  switch (currentState)
  {
    case STATE_ADVERTISING:
      updateDisplay_Searching();
      // No haptic — nothing to warn about yet, and buzzing while
      // just powering on / waiting to pair would be confusing.
      break;

    case STATE_OK:
      updateDisplay_Hazard(currentHazard);
      triggerHaptic_Hazard(currentHazard.urgency);
      break;

    case STATE_LOST_SIGNAL:
      updateDisplay_LostSignal();
      triggerHaptic_LostSignal(); // MUST be a distinct pattern from
                                  // any real hazard level — see
                                  // design doc reasoning.
      break;
  }

  delay(20); // simple loop pacing; replace with a proper scheduler
             // once display/haptic timing needs it
}

// ---------------------------------------------------------------------
// Stubs — wire up your validated OLED + DRV2605L code here
// ---------------------------------------------------------------------
void updateDisplay_Searching()   { /* TODO: "Searching for hub..." */ }
void updateDisplay_LostSignal()  { /* TODO: distinct "LOST SIGNAL" screen */ }
void updateDisplay_Hazard(const HazardPacket& p) { /* TODO: sector + distance */ }
void triggerHaptic_Hazard(uint8_t urgency)        { /* TODO: cadence mapping — next chapter */ }
void triggerHaptic_LostSignal()                   { /* TODO: distinct pattern, e.g. slow steady pulse unlike any hazard cadence */ }
