#include "EWBServer.h"

// UUIDs exclusivos do projeto TunelESP32BLE (Atta sexdens)
#define SERVICE_UUID             "7e4a1c20-9b3d-4f6a-a812-3c5d7e9f0100"
#define JSON_VARS_CHAR_UUID      "7e4a1c20-9b3d-4f6a-a812-3c5d7e9f0101"
#define STREAM_DATA_CHAR_UUID    "7e4a1c20-9b3d-4f6a-a812-3c5d7e9f0102"
#define STREAM_CONTROL_CHAR_UUID "7e4a1c20-9b3d-4f6a-a812-3c5d7e9f0103"

#if ARDUINOJSON_VERSION_MAJOR >= 7
  #define EWB_JSON_DOC(name, cap) JsonDocument name
#else
  #define EWB_JSON_DOC(name, cap) StaticJsonDocument<cap> name
#endif

EWBServer::EWBServer() {}

void EWBServer::begin(const char* deviceName, VariableConfig* vars, int numVars) {
  this->variables = vars;
  this->numVariables = numVars;

  Serial.println("Iniciando EWBServer BLE...");

  BLEDevice::init(deviceName);
  BLEDevice::setMTU(512);
  BLEServer* pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks(this));
  BLEService* pService = pServer->createService(SERVICE_UUID);

  jsonVariablesCharacteristic = pService->createCharacteristic(
    JSON_VARS_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE
  );
  jsonVariablesCharacteristic->setCallbacks(new JsonCharacteristicCallbacks(this));
  jsonVariablesCharacteristic->setValue("{}");

  streamDataCharacteristic = pService->createCharacteristic(
    STREAM_DATA_CHAR_UUID,
    BLECharacteristic::PROPERTY_NOTIFY
  );
  streamDataCharacteristic->addDescriptor(new BLE2902());

  streamControlCharacteristic = pService->createCharacteristic(
    STREAM_CONTROL_CHAR_UUID,
    BLECharacteristic::PROPERTY_WRITE
  );
  if (this->onStreamStartCallback || this->onStreamStopCallback) {
    streamControlCharacteristic->setCallbacks(
      new StreamControlCallbacks(this->onStreamStartCallback, this->onStreamStopCallback)
    );
  }

  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  Serial.printf("EWBServer ativo como '%s'. Aguardando conexao BLE...\n", deviceName);
}

void EWBServer::setStreamCallbacks(StreamCallback onStart, StreamCallback onStop) {
  this->onStreamStartCallback = onStart;
  this->onStreamStopCallback = onStop;
  if (streamControlCharacteristic) {
    streamControlCharacteristic->setCallbacks(new StreamControlCallbacks(onStart, onStop));
  }
}

void EWBServer::setOnVariableChangeCallback(VariableChangeCallback callback) {
  this->onVariableChange = callback;
}

void EWBServer::setOnCommandCallback(CommandCallback callback) {
  this->onCommand = callback;
}

void EWBServer::setStatusFillCallback(StatusFillCallback callback) {
  this->onStatusFill = callback;
}

void EWBServer::sendStreamData(const uint8_t* data, size_t length) {
  if (clientConnected && streamDataCharacteristic) {
    streamDataCharacteristic->setValue((uint8_t*)data, length);
    streamDataCharacteristic->notify();
  }
}

void EWBServer::sendStreamText(const String& text) {
  if (clientConnected && streamDataCharacteristic && text.length() > 0) {
    streamDataCharacteristic->setValue((uint8_t*)text.c_str(), text.length());
    streamDataCharacteristic->notify();
  }
}

bool EWBServer::isClientConnected() {
  return this->clientConnected;
}

bool EWBServer::isLastAuthOk() {
  return this->lastAuthOk;
}

void EWBServer::setPassword(const char* pwd) {
  this->expectedPassword = String(pwd);
  this->usePassword = (this->expectedPassword.length() > 0);
}

bool EWBServer::checkAuth(JsonDocument& doc) {
  if (!usePassword) {
    lastAuthOk = true;
    return true;
  }
  const char* provided = doc["auth"] | "";
  lastAuthOk = (expectedPassword == String(provided));
  return lastAuthOk;
}

void EWBServer::handleJsonSet(JsonDocument& doc) {
  JsonObject setObject = doc["set"].as<JsonObject>();
  if (setObject.isNull()) return;

  for (int i = 0; i < numVariables; i++) {
    const char* varName = variables[i].name;
    if (!setObject[varName].isNull()) {
      JsonVariant val = setObject[varName];
      switch (variables[i].type) {
        case TYPE_INT:
          variables[i].intValue = val.as<int>();
          if (variables[i].useLimits) {
            variables[i].intValue = constrain(variables[i].intValue, (int)variables[i].min, (int)variables[i].max);
          }
          break;
        case TYPE_FLOAT:
          variables[i].floatValue = val.as<float>();
          if (variables[i].useLimits) {
            variables[i].floatValue = constrain(variables[i].floatValue, variables[i].min, variables[i].max);
          }
          break;
        case TYPE_STRING: {
          const char* s = val.as<const char*>();
          if (s) {
            strncpy(variables[i].stringValue, s, sizeof(variables[i].stringValue) - 1);
            variables[i].stringValue[sizeof(variables[i].stringValue) - 1] = '\0';
          }
          break;
        }
      }
      Serial.printf("BLE: parametro '%s' atualizado.\n", varName);
      if (this->onVariableChange) {
        this->onVariableChange(varName);
      }
    }
  }
}

void EWBServer::generateJsonState(JsonDocument& doc) {
  doc.clear();
  doc["auth_ok"] = lastAuthOk;
  for (int i = 0; i < numVariables; i++) {
    switch (variables[i].type) {
      case TYPE_INT:    doc[variables[i].name] = variables[i].intValue; break;
      case TYPE_FLOAT:  doc[variables[i].name] = variables[i].floatValue; break;
      case TYPE_STRING: doc[variables[i].name] = variables[i].stringValue; break;
    }
  }
  if (onStatusFill) {
    onStatusFill(doc);
  }
}

// --- Callbacks BLE ---

MyServerCallbacks::MyServerCallbacks(EWBServer* serverInstance) : server(serverInstance) {}

void MyServerCallbacks::onConnect(BLEServer* pServer) {
  server->clientConnected = true;
  server->lastAuthOk = !server->usePassword;
  Serial.println("BLE: cliente conectado.");
}

void MyServerCallbacks::onDisconnect(BLEServer* pServer) {
  server->clientConnected = false;
  server->lastAuthOk = false;
  if (server->onStreamStopCallback) {
    server->onStreamStopCallback();
  }
  Serial.println("BLE: cliente desconectado. Reiniciando advertising...");
  BLEDevice::startAdvertising();
}

JsonCharacteristicCallbacks::JsonCharacteristicCallbacks(EWBServer* serverInstance)
  : server(serverInstance) {}

void JsonCharacteristicCallbacks::onWrite(BLECharacteristic* pCharacteristic) {
  String value = String(pCharacteristic->getValue().c_str());
  if (value.length() == 0) return;

  EWB_JSON_DOC(doc, 512);
  DeserializationError error = deserializeJson(doc, value);
  if (error) {
    Serial.printf("BLE JSON invalido: %s\n", error.c_str());
    return;
  }

  if (!server->checkAuth(doc)) {
    Serial.println("BLE: senha incorreta! Comando ignorado.");
    return;
  }

  if (!doc["set"].isNull()) {
    server->handleJsonSet(doc);
  }

  if (!doc["cmd"].isNull() && server->onCommand) {
    const char* cmd = doc["cmd"] | "";
    const char* arg = doc["arg"] | "";
    server->onCommand(cmd, arg);
  }
}

void JsonCharacteristicCallbacks::onRead(BLECharacteristic* pCharacteristic) {
  EWB_JSON_DOC(doc, 768);
  server->generateJsonState(doc);
  char jsonBuf[512];
  size_t n = serializeJson(doc, jsonBuf, sizeof(jsonBuf));
  pCharacteristic->setValue((uint8_t*)jsonBuf, n);
}

StreamControlCallbacks::StreamControlCallbacks(StreamCallback onStart, StreamCallback onStop)
  : onStreamStart(onStart), onStreamStop(onStop) {}

void StreamControlCallbacks::onWrite(BLECharacteristic* pCharacteristic) {
  size_t len = pCharacteristic->getLength();
  uint8_t* data = pCharacteristic->getData();
  if (len >= 1 && data != nullptr) {
    if (data[0] == 0x01 && onStreamStart) {
      Serial.println("BLE: stream iniciado.");
      onStreamStart();
    } else if (data[0] == 0x00 && onStreamStop) {
      Serial.println("BLE: stream parado.");
      onStreamStop();
    }
  }
}
