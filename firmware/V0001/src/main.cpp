#include <Arduino.h>
#include <SimpleFOC.h>

MagneticSensorPWM sensor = MagneticSensorPWM(PC13, 1, 1023);

void setup() {
  Serial.begin(115200);
  delay(1000);

  sensor.init();
  Serial.println("Sensor start");
}

void loop() {
  sensor.update();                // neuen Messwert einlesen
  float angle = sensor.getAngle();

  Serial.println(angle);          // Winkel in Radiant
  delay(50);
}