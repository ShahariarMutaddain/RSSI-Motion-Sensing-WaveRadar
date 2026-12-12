#pragma once
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <WebServer.h>

#define NUS_SERVICE "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define NUS_TX "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

class LogPrint : public Print {
 public:
  decltype(Serial) &usb;
  BLEServer *server = nullptr;
  BLECharacteristic *tx = nullptr;
  String line;

  explicit LogPrint(decltype(Serial) &port) : usb(port) {}
  void begin(unsigned long baud) { usb.begin(baud); }
  int available() { return usb.available(); }
  int read() { return usb.read(); }
  explicit operator bool() { return static_cast<bool>(usb); }
  using Print::write;

  size_t write(uint8_t c) override {
    usb.write(c);
    line += static_cast<char>(c);
    if (c == '\n' || line.length() >= 200) {
      send();
    }
    return 1;
  }

  void send() {
    if (server != nullptr && tx != nullptr &&
        server->getConnectedCount() > 0) {
      for (size_t offset = 0; offset < line.length(); offset += 20) {
        const size_t remaining = line.length() - offset;
        const size_t chunkLength = remaining < 20 ? remaining : 20;
        tx->setValue(
            reinterpret_cast<const uint8_t *>(line.c_str()) + offset,
            chunkLength);
        tx->notify();
        delay(5);
      }
    }
    line = "";
  }
};

static LogPrint SerialLog(Serial);
#undef Serial
#define Serial SerialLog

class WaveRadarCallbacks : public BLEServerCallbacks {
 public:
  void onDisconnect(BLEServer *) override {
    BLEDevice::startAdvertising();
  }
};

inline void waveRadarBegin(const char *name) {
  if (!BLEDevice::init(name)) {
    Serial.println("[BLE] Initialization failed.");
    return;
  }

  SerialLog.server = BLEDevice::createServer();
  if (SerialLog.server == nullptr) {
    Serial.println("[BLE] GATT server creation failed.");
    return;
  }

  SerialLog.server->setCallbacks(new WaveRadarCallbacks());
  BLEService *service = SerialLog.server->createService(NUS_SERVICE);
  SerialLog.tx = service->createCharacteristic(
      NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  service->start();

  BLEAdvertising *advertising = BLEDevice::getAdvertising();
  advertising->addServiceUUID(NUS_SERVICE);
  advertising->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.printf("Bluetooth ready: %s\n", name);
}

inline void waveRadarWebBegin(WebServer &server, const char *) {
  server.enableCORS(true);
}
