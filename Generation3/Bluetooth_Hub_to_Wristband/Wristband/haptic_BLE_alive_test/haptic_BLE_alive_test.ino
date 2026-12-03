#if defined(USE_TINYUSB)
#include <Adafruit_TinyUSB.h> // for Serial
#endif

void setup() {
  Serial.begin(115200);
}

void loop() {
  Serial.println("alive");
  delay(500);
}