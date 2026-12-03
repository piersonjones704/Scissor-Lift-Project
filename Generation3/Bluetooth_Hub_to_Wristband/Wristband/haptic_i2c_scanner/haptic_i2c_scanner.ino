// I2C bus scanner for the SafeLifts wristband breadboard
// Confirms the DRV2605L haptic driver and GME12864-11 OLED are both
// responding on the shared I2C bus (XIAO nRF52840 Sense: SDA=D4, SCL=D5)
// before moving on to application code.
//
// Expected addresses:
//   0x5A - DRV2605L haptic driver
//   0x3C or 0x3D - OLED, IF it's the I2C (SSD1306-family) variant.
//     If nothing shows up here, the OLED is likely the SPI variant
//     instead and will need to be rewired accordingly.

#include <Wire.h>

void setup() {
  Wire.begin();          // XIAO nRF52840 Sense defaults to SDA=D4, SCL=D5
  Serial.begin(115200);
  while (!Serial) {
    delay(10);            // wait for USB serial to be ready
  }
  delay(1000);
  Serial.println("I2C scanner starting...");
}

void loop() {
  byte error, address;
  int devicesFound = 0;

  Serial.println("Scanning...");

  for (address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    error = Wire.endTransmission();

    if (error == 0) {
      Serial.print("Device found at address 0x");
      if (address < 16) {
        Serial.print("0");
      }
      Serial.println(address, HEX);
      devicesFound++;
    } else if (error == 4) {
      Serial.print("Unknown error at address 0x");
      if (address < 16) {
        Serial.print("0");
      }
      Serial.println(address, HEX);
    }
  }

  if (devicesFound == 0) {
    Serial.println("No I2C devices found - check wiring/grounds.");
  } else {
    Serial.print(devicesFound);
    Serial.println(" device(s) found.");
  }

  Serial.println("");
  delay(5000); // rescan every 5 seconds
}
