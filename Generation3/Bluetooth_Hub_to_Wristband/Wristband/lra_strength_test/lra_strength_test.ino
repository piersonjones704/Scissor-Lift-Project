// SafeLifts wristband bring-up test
// Confirms the DRV2605L can drive the LRA, and the OLED can render text,
// over the shared I2C bus (XIAO nRF52840 Sense: SDA=D4, SCL=D5).
//
// Requires two libraries from Library Manager:
//   - "Adafruit DRV2605 Library"
//   - "Adafruit SSD1306" (and its dependency "Adafruit GFX Library")

#include <Wire.h>
#include <Adafruit_DRV2605.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDRESS 0x3C   // confirmed by the I2C scann

Adafruit_DRV2605 drv;
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

void setup() {
  Wire.begin();
  Serial.begin(115200);
  while (!Serial) {
    delay(10);
  }
  delay(500);

  // --- OLED init ---
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    Serial.println("OLED init failed - check wiring/address.");
  } else {
    Serial.println("OLED init OK.");
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("SafeLifts bring-up");
    display.println("Display: OK");
    display.display();
  }

  // --- DRV2605L init ---
  if (!drv.begin()) {
    Serial.println("DRV2605L init failed - check wiring/address.");
  } else {
    Serial.println("DRV2605L init OK.");

    drv.useLRA();                  // tell the chip the actuator is an LRA, not ERM
    drv.selectLibrary(6);          // TI LRA effect library (was 1 = ERM library)

    // Run auto-calibration once so the chip learns this specific LRA's
    // resonance frequency and back-EMF, and sets safe max drive levels.
    Serial.println("Running auto-calibration...");
    drv.setMode(DRV2605_MODE_AUTOCAL);
    drv.go();
    delay(1000); // datasheet-typical auto-cal time; chip clears GO when done

    Serial.println("Auto-calibration complete.");
    drv.setMode(DRV2605_MODE_REALTIME); // Real-Time Playback: manual amplitude control
  }
}

void loop() {
  Serial.println("Driving LRA at full amplitude (RTP)...");
  drv.setRealtimeValue(127);   // 127 = max amplitude in RTP mode
  delay(1000);
  drv.setRealtimeValue(0);     // stop

  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("SafeLifts bring-up");
  display.println("Haptic: full amp RTP");
  display.display();

  delay(2000);
}
