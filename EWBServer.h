#ifndef EWB_SERVER_H
#define EWB_SERVER_H

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <ArduinoJson.h>

// Tipos de variaveis expostas via BLE
enum VariableType {
  TYPE_INT,
  TYPE_FLOAT,
  TYPE_STRING
};

struct VariableConfig {
  const char* name;
  VariableType type;
  int intValue;
  float floatValue;
  char stringValue[64];
  float min;
  float max;
  bool useLimits;
};

// Callbacks da aplicacao
typedef void (*StreamCallback)();
typedef void (*VariableChangeCallback)(const char* varName);
typedef void (*CommandCallback)(const char* cmd, const char* arg);
typedef void (*StatusFillCallback)(JsonDocument& doc);

class EWBServer {
public:
  EWBServer();
  void begin(const char* deviceName, VariableConfig* vars, int numVars);
  void setStreamCallbacks(StreamCallback onStart, StreamCallback onStop);
  void setOnVariableChangeCallback(VariableChangeCallback callback);
  void setOnCommandCallback(CommandCallback callback);
  void setStatusFillCallback(StatusFillCallback callback);
  void sendStreamData(const uint8_t* data, size_t length);
  void sendStreamText(const String& text);
  bool isClientConnected();
  bool isLastAuthOk();
  void setPassword(const char* pwd);

  friend class JsonCharacteristicCallbacks;
  friend class MyServerCallbacks;

private:
  VariableConfig* variables = nullptr;
  int numVariables = 0;
  bool clientConnected = false;
  bool lastAuthOk = false;

  String expectedPassword = "";
  bool usePassword = false;

  StreamCallback onStreamStartCallback = nullptr;
  StreamCallback onStreamStopCallback = nullptr;
  VariableChangeCallback onVariableChange = nullptr;
  CommandCallback onCommand = nullptr;
  StatusFillCallback onStatusFill = nullptr;

  BLECharacteristic* jsonVariablesCharacteristic = nullptr;
  BLECharacteristic* streamDataCharacteristic = nullptr;
  BLECharacteristic* streamControlCharacteristic = nullptr;

  bool checkAuth(JsonDocument& doc);
  void handleJsonSet(JsonDocument& doc);
  void generateJsonState(JsonDocument& doc);
};

class MyServerCallbacks : public BLEServerCallbacks {
public:
  MyServerCallbacks(EWBServer* serverInstance);
  void onConnect(BLEServer* pServer) override;
  void onDisconnect(BLEServer* pServer) override;
private:
  EWBServer* server;
};

class JsonCharacteristicCallbacks : public BLECharacteristicCallbacks {
public:
  JsonCharacteristicCallbacks(EWBServer* serverInstance);
  void onWrite(BLECharacteristic* pCharacteristic) override;
  void onRead(BLECharacteristic* pCharacteristic) override;
private:
  EWBServer* server;
};

class StreamControlCallbacks : public BLECharacteristicCallbacks {
public:
  StreamControlCallbacks(StreamCallback onStart, StreamCallback onStop);
  void onWrite(BLECharacteristic* pCharacteristic) override;
private:
  StreamCallback onStreamStart;
  StreamCallback onStreamStop;
};

#endif // EWB_SERVER_H
