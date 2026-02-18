#include <EITKitArduino.h>

EITKitArduino eit(16, 1, 4, AD, AD, true);

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}
  Serial.println("Starting EIT system...");
}

void loop() {
  eit.take_measurements(AD, AD);
  delay(5);
}
