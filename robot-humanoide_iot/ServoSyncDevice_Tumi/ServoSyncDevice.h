#ifndef SERVOSYNCDEVICE_H
#define SERVOSYNCDEVICE_H

#include "Position.h"
#include "ServoSyncDeviceConfig.h"
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <SPIFFS.h>
#include <ArduinoJson.h>

class ServoSyncDevice {
  public:
    int numServos;
    Position initialPosition;
    Position targetPosition;
    std::vector<Position> positionQueue;
    int currentPositionAngles[Position::MAX_SERVO_ANGLES];
    int progressPositionAngles[Position::MAX_SERVO_ANGLES];
    bool isMoving;
    unsigned long startTime;

    ServoSyncDevice(int numServos, int initPositionDelay, int* initPositionAngles);
    void init();
    void initWithConnection(const char* ssid, const char* password, const char* mqtt_token);
    void moveToInitPosition();
    void addPositionToQueue(int targetPositionDelay, int* targetPositionAngles);
    void processPositionQueue();
    void moveToPositionLoop();
    void mqttLoop();
    void loop();
    float lerp(float start, float end, float progress);
    int* getProgressPosition();

    void connectWiFi();
    void connectMQTT();
    void mqttCallback(char* topic, uint8_t* payload, unsigned int length);

    void processPositions(uint8_t* payload, unsigned int length);
    void saveMovementToSPIFFS(uint8_t* payload, unsigned int length);
    void deleteMovementFromSPIFFS(uint8_t* payload, unsigned int length);
    void saveInitialPositionToSPIFFS(uint8_t* payload, unsigned int length);
    void clearLocalStorage();
    void loadInitialPositionFromSPIFFS();
    void executeMoveFromSPIFFS(const char* movementName);

  private:
    WiFiClientSecure espClient;
    PubSubClient mqttClient;
    ServoSyncDeviceConfig* config;
};

#endif // SERVOSYNCDEVICE_H

// DynamicJsonDocument readJsonFile(const char* fileName, size_t docFileSize);
// bool writeJsonFile(const char* fileName, const DynamicJsonDocument& docFile);
