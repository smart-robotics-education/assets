#include <Arduino.h>
#include "ServoSyncDevice.h"

ServoSyncDevice::ServoSyncDevice(int numServos, int initPositionDelay, int* initPositionAngles)
  : numServos(numServos), config(nullptr), mqttClient(espClient), isMoving(false), startTime(0) {

  initialPosition.delayTime = initPositionDelay;
  memcpy(initialPosition.angles, initPositionAngles, numServos * sizeof(int));

  memcpy(currentPositionAngles, initPositionAngles, numServos * sizeof(int));
  memcpy(progressPositionAngles, initPositionAngles, numServos * sizeof(int));
}

void ServoSyncDevice::init() {
  if (!SPIFFS.begin(true)) Serial.println("Failed to mount SPIFFS");
  loadInitialPositionFromSPIFFS();
  moveToInitPosition();
}

void ServoSyncDevice::initWithConnection(const char* ssid, const char* password, const char* mqtt_token) {
  if (!SPIFFS.begin(true)) Serial.println("Failed to mount SPIFFS");

  if (config) delete config;
  config = new ServoSyncDeviceConfig(ssid, password, mqtt_token);
  mqttClient.setBufferSize(4096);
  connectWiFi();
  connectMQTT();

  loadInitialPositionFromSPIFFS();
  moveToInitPosition();
}

void ServoSyncDevice::moveToInitPosition() {
  if (isMoving) return;
  positionQueue.push_back(initialPosition);
  processPositionQueue();
}

// Método para agregar una posición a la cola
void ServoSyncDevice::addPositionToQueue(int targetPositionDelay, int* targetPositionAngles) {
  if (isMoving) return;
  positionQueue.push_back(Position(targetPositionDelay, targetPositionAngles, numServos));
}

// Método para procesar la cola de posiciones
void ServoSyncDevice::processPositionQueue() {
  if (isMoving || positionQueue.empty()) return;

  targetPosition = positionQueue.front();
  positionQueue.erase(positionQueue.begin());
  startTime = millis();
  isMoving = true;  // Marca que estamos en movimiento.
}

void ServoSyncDevice::loop() {
  mqttLoop();
  moveToPositionLoop();
}

void ServoSyncDevice::mqttLoop() {
  if (config) {
    if (!mqttClient.connected()) {
      connectMQTT();
    }
    mqttClient.loop();
  }
}

void ServoSyncDevice::moveToPositionLoop() {
  if (!isMoving) return;

  unsigned long currentTime = millis();
  float progress = static_cast<float>(currentTime - startTime) / targetPosition.delayTime;

  if (progress >= 1.0) {
    isMoving = false;
    memcpy(currentPositionAngles, targetPosition.angles, numServos * sizeof(int));
    memcpy(progressPositionAngles, currentPositionAngles, numServos * sizeof(int));
    processPositionQueue();
  } else {
    for (int i = 0; i < numServos; i++) {
      progressPositionAngles[i] = lerp(currentPositionAngles[i], targetPosition.angles[i], progress);
    }
  }
}

float ServoSyncDevice::lerp(float start, float end, float progress) {
  return start + (end - start) * progress;
}

int* ServoSyncDevice::getProgressPosition() {
  return progressPositionAngles;
}

// Conexión a WiFi
void ServoSyncDevice::connectWiFi() {
  WiFi.begin(config->ssid, config->password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("Connected to WiFi");
}

// Conexión a MQTT
void ServoSyncDevice::connectMQTT() {
  espClient.setCACert(config->root_ca);
  mqttClient.setServer(config->mqtt_broker, config->mqtt_port);
  mqttClient.setCallback([this](char* topic, uint8_t* payload, unsigned int length) {
    mqttCallback(topic, payload, length);
  });

  String statusTopic = String("robot/") + config->mqtt_token + "/access/status";
  String positionsTopic = String("robot/") + config->mqtt_token + "/access/positions";
  String storageTopic = String("robot/") + config->mqtt_token + "/access/storage/#";

  while (!mqttClient.connected()) {
    Serial.println("Connecting to MQTT...");
    if (mqttClient.connect(config->mqtt_client_id, config->mqtt_username, config->mqtt_password, statusTopic.c_str(), 1, true, "offline")) {
      Serial.println("Connected to MQTT broker");

      mqttClient.subscribe(statusTopic.c_str());
      mqttClient.subscribe(positionsTopic.c_str());
      mqttClient.subscribe(storageTopic.c_str());

      mqttClient.publish(statusTopic.c_str(), "online", true);
    } else {
      Serial.print("Failed to connect, retrying in 5 seconds - state: ");
      Serial.println(mqttClient.state());
      delay(1000);
    }
  }
}

// Callback de MQTT
void ServoSyncDevice::mqttCallback(char* topic, uint8_t* payload, unsigned int length) {
  Serial.print("Message arrived [");
  Serial.print(topic);
  Serial.print("] Length: ");
  Serial.println(length);

  String topicStr = String(topic);
  if (topicStr.endsWith("/access/positions")) {
    processPositions(payload, length);
  } else if (topicStr.endsWith("/access/storage/save-movement")) {
    saveMovementToSPIFFS(payload, length);
  } else if (topicStr.endsWith("/access/storage/delete-movement")) {
    deleteMovementFromSPIFFS(payload, length);
  } else if (topicStr.endsWith("/access/storage/save-initial-position")) {
    saveInitialPositionToSPIFFS(payload, length);
  } else if (topicStr.endsWith("/access/storage/clear")) {
    clearLocalStorage();
  }
}

void ServoSyncDevice::processPositions(uint8_t* payload, unsigned int length) {
  DynamicJsonDocument payloadDoc(4096);
  DeserializationError error = deserializeJson(payloadDoc, payload, length);

  if (error) {
    Serial.println(error.f_str());
    return;
  }

  JsonArray positions = payloadDoc.as<JsonArray>();
  int targetPositionAngles[Position::MAX_SERVO_ANGLES];

  for (JsonObject position : positions) {
    int delayTime = position["delay"].as<int>();
    JsonArray angles = position["angles"].as<JsonArray>();

    for (size_t i = 0; i < min(angles.size(), static_cast<size_t>(numServos)); i++) {
      targetPositionAngles[i] = angles[i].as<int>();
    }
    addPositionToQueue(delayTime, targetPositionAngles);
  }
  processPositionQueue();
}

void ServoSyncDevice::saveMovementToSPIFFS(uint8_t* payload, unsigned int length) {
  DynamicJsonDocument payloadDoc(4096);
  DeserializationError error = deserializeJson(payloadDoc, payload, length);

  if (error) {
    Serial.println(error.f_str());
    return;
  }

  DynamicJsonDocument fileDoc(32768);
  File file = SPIFFS.open("/movements.json", FILE_READ);
  if (file) {
    deserializeJson(fileDoc, file);
    file.close();
  }

  JsonArray movements = fileDoc.as<JsonArray>();
  JsonObject movement = payloadDoc.as<JsonObject>();
  movements.add(movement);

  file = SPIFFS.open("/movements.json", FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing");
    return;
  }

  serializeJson(fileDoc, file);
  file.close();
  Serial.println("Movement saved to SPIFFS.");
}

void ServoSyncDevice::deleteMovementFromSPIFFS(uint8_t* payload, unsigned int length) {
  DynamicJsonDocument payloadDoc(64);
  DeserializationError error = deserializeJson(payloadDoc, payload, length);

  if (error) {
    Serial.println(error.f_str());
    return;
  }

  String movementName = payloadDoc["name"].as<String>();

  DynamicJsonDocument fileDoc(32768);
  File file = SPIFFS.open("/movements.json", FILE_READ);
  if (file) {
    deserializeJson(fileDoc, file);
    file.close();
  }

  JsonArray movements = fileDoc.as<JsonArray>();
  for (JsonArray::iterator it = movements.begin(); it != movements.end(); ++it) {
    if ((*it)["name"].as<String>() == movementName) {
      movements.remove(it);
      break;
    }
  }

  file = SPIFFS.open("/movements.json", FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing");
    return;
  }

  serializeJson(fileDoc, file);
  file.close();
  Serial.println("Movement deleted from SPIFFS.");
}

void ServoSyncDevice::saveInitialPositionToSPIFFS(uint8_t* payload, unsigned int length) {
  DynamicJsonDocument payloadDoc(256);
  DeserializationError error = deserializeJson(payloadDoc, payload, length);

  if (error) {
    Serial.println(error.f_str());
    return;
  }

  initialPosition.delayTime = payloadDoc["delay"].as<int>();
  JsonArray newInitPositionAngles = payloadDoc["angles"].as<JsonArray>();

  for (size_t i = 0; i < min(newInitPositionAngles.size(), static_cast<size_t>(numServos)); i++) {
    initialPosition.angles[i] = newInitPositionAngles[i].as<int>();
  }

  File file = SPIFFS.open("/initial_position.json", FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing");
    return;
  }

  serializeJson(payloadDoc, file);
  file.close();
  Serial.println("Initial position saved to SPIFFS.");
}

void ServoSyncDevice::clearLocalStorage() {
  if (SPIFFS.exists("/movements.json")) {
    SPIFFS.remove("/movements.json");
    Serial.println("Movements file deleted.");
  }

  if (SPIFFS.exists("/initial_position.json")) {
    SPIFFS.remove("/initial_position.json");
    Serial.println("Initial position file deleted.");
  }

  Serial.println("Local storage cleared.");
}

void ServoSyncDevice::loadInitialPositionFromSPIFFS() {
  File file = SPIFFS.open("/initial_position.json", FILE_READ);
  if (!file || file.size() == 0) {
    Serial.println("No saved data found");
    return;
  }

  DynamicJsonDocument fileDoc(256);
  DeserializationError error = deserializeJson(fileDoc, file);
  file.close();

  if (error) {
    Serial.println(error.f_str());
    return;
  }

  initialPosition.delayTime = fileDoc["delay"].as<int>();
  JsonArray initPositionAngles = fileDoc["angles"].as<JsonArray>();

  for (size_t i = 0; i < min(initPositionAngles.size(), static_cast<size_t>(numServos)); i++) {
    initialPosition.angles[i] = initPositionAngles[i].as<int>();
  }
}

void ServoSyncDevice::executeMoveFromSPIFFS(const char* movementName) {
  File file = SPIFFS.open("/movements.json", FILE_READ);
  if (!file || file.size() == 0) {
    Serial.println("No saved data found");
    return;
  }

  DynamicJsonDocument fileDoc(32768);
  DeserializationError error = deserializeJson(fileDoc, file);
  file.close();

  if (error) {
    Serial.println("Failed to read file");
    return;
  }

  JsonArray movements = fileDoc.as<JsonArray>();
  for (JsonObject movement : movements) {
    if (movement["name"].as<String>() == movementName) {
      JsonArray positions = movement["positions"].as<JsonArray>();
      int targetPositionAngles[Position::MAX_SERVO_ANGLES];

      for (JsonObject position : positions) {
        int delayTime = position["delay"].as<int>();
        JsonArray angles = position["angles"].as<JsonArray>();

        for (size_t j = 0; j < min(angles.size(), static_cast<size_t>(numServos)); j++) {
          targetPositionAngles[j] = angles[j].as<int>();
        }
        addPositionToQueue(delayTime, targetPositionAngles);
      }
      processPositionQueue();
      return;
    }
  }
  Serial.println("Movement not found: " + String(movementName));
}
