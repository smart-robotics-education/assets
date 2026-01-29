#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "ServoSyncDevice.h"

// Datos de conexión WiFi y MQTT
// const char* ssid = "GAMA_POWER CENTER";
// const char* password = "POWERCENTERGMP";
// const char* ssid = "Wonderland";
// const char* password = "christian7795";
const char* ssid = "WIFIMAN@S";
const char* password = "12345678E";
const char* mqtt_token = "518638ca-89e4-4c3d-981f-1d372e9b69f8";

// Configuración de servos
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
const int numServos = 16;
int initPositionDelay = 500;
int initPositionAngles[numServos] = {
  60, 150, 30, 30,
  0, 90, 90,
  90, 90,
  120, 30, 150, 150,
  180, 90, 90
};

int minPulses[numServos] = {
  460, 440, 480, 500, 400, 520, 420, 440,
  440, 410, 470, 420, 450, 450, 520, 500
};
int maxPulses[numServos] = {
  2360, 2340, 2380, 2400, 2300, 2420, 2320, 2340,
  2340, 2310, 2370, 2320, 2350, 2350, 2420, 2400
};

int indexOrders[numServos] = { 0, 1, 2, 3, 10, 11, 12, 8, 9, 4, 5, 6, 7, 13, 14, 15 };

ServoSyncDevice device(numServos, initPositionDelay, initPositionAngles);

void setup() {
  Serial.begin(9600);
  device.initWithConnection(ssid, password, mqtt_token);
  Wire.begin(14, 15);  // SDA = GPIO 14, SCL = GPIO 15
  pwm.begin();
  pwm.setPWMFreq(50);  // Frecuencia de 50 Hz para servos
}

void moveServo(int index, int degree) {
  int pulseWidth = convertDegreeToPulse(index, degree);
  pwm.writeMicroseconds(index, pulseWidth);
}

int convertDegreeToPulse(int index, int degree) {
  int minPulse = minPulses[index];
  int maxPulse = maxPulses[index];
  return (int)(minPulse + (maxPulse - minPulse) * (degree / 180.0));
}

void loop() {
  device.loop();

  int* progressAngles = device.getProgressPosition();

  for (int i = 0; i < numServos; i++) {
    moveServo(indexOrders[i], progressAngles[i]);
  }

  delay(50);
}
