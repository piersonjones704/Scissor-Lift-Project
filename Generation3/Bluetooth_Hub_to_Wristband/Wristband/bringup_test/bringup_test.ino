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
#define OLED_ADDRESS 0x3C   // confirmed by the I2C scanner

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
    drv.selectLibrary(1);          // TI's built-in ERM/LRA effect library
    drv.setMode(DRV2605_MODE_INTTRIG); // internal trigger mode (I2C-driven)
  }
}

void loop() {
  Serial.println("Playing haptic effect 1 (strong click)...");
  drv.setWaveform(0, 1);   // effect #1 = Strong Click, see Adafruit lib docs for full list
  drv.setWaveform(1, 0);   // end of sequence
  drv.go();

  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("SafeLifts bring-up");
  display.println("Haptic: firing...");
  display.display();

  delay(3000);
}
