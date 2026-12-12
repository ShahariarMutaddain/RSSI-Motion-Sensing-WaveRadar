#pragma once
#include <Arduino.h>
#include <BLEDevice.h>
#include <BLE2902.h>
#include <BLEServer.h>
#include <WebServer.h>

#define NUS_SERVICE "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define NUS_TX "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
#define CAMERA_TX "6e400004-b5a3-f393-e0a9-e50e24dcca9e"

class NotificationSubscription : public BLECharacteristicCallbacks {
 public:
  bool enabled = false;
  uint16_t connectionId = 0;

#if defined(CONFIG_NIMBLE_ENABLED)
  void onSubscribe(BLECharacteristic *, ble_gap_conn_desc *descriptor,
                   uint16_t subscription) override {
    connectionId = descriptor->conn_handle;
    enabled = (subscription & 1U) != 0;
  }
#endif
};

class LogPrint : public Print {
 public:
  decltype(Serial) &usb;
  BLEServer *server = nullptr;
  BLECharacteristic *tx = nullptr;
  BLECharacteristic *cameraTx = nullptr;
  NotificationSubscription logSubscription;
  NotificationSubscription cameraSubscription;
  String line;

  explicit LogPrint(decltype(Serial) &port) : usb(port) {}
  void begin(unsigned long baud) {
    usb.begin(baud);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial0.begin(baud);
#endif
  }
  int available() {
    int count = usb.available();
#if ARDUINO_USB_CDC_ON_BOOT
    count += Serial0.available();
#endif
    return count;
  }
  int read() {
    if (usb.available() > 0) {
      return usb.read();
    }
#if ARDUINO_USB_CDC_ON_BOOT
    return Serial0.read();
#else
    return -1;
#endif
  }
  explicit operator bool() {
#if ARDUINO_USB_CDC_ON_BOOT
    return static_cast<bool>(usb) || static_cast<bool>(Serial0);
#else
    return static_cast<bool>(usb);
#endif
  }
  using Print::write;

  size_t write(uint8_t c) override {
#if ARDUINO_USB_CDC_ON_BOOT
    const size_t uartWritten = Serial0.write(c);
#endif
    const size_t usbWritten = usb.write(c);
    line += static_cast<char>(c);
    if (c == '\n' || line.length() >= 200) {
      send();
    }
#if ARDUINO_USB_CDC_ON_BOOT
    return uartWritten > 0 || usbWritten > 0 ? 1 : 0;
#else
    return usbWritten;
#endif
  }

  void send() {
    if (notificationsEnabled(tx, logSubscription)) {
      const size_t chunkLimit = notificationPayloadSize(logSubscription);
      for (size_t offset = 0; offset < line.length(); offset += chunkLimit) {
        const size_t remaining = line.length() - offset;
        const size_t chunkLength =
            remaining < chunkLimit ? remaining : chunkLimit;
        tx->setValue(
            reinterpret_cast<const uint8_t *>(line.c_str()) + offset,
            chunkLength);
        tx->notify();
        delay(5);
      }
    }
    line = "";
  }

  bool cameraFeedSubscribed() const {
    return notificationsEnabled(cameraTx, cameraSubscription);
  }

  bool sendCameraFrame(uint16_t sequence, const uint8_t *jpeg,
                       size_t jpegLength, bool isPhoto = false) {
    constexpr size_t HEADER_LENGTH = 8;
    uint8_t packet[244];
    const size_t maxPacketLength = notificationPayloadSize(cameraSubscription);
    if (!cameraFeedSubscribed() || jpeg == nullptr ||
        maxPacketLength <= HEADER_LENGTH) {
      return false;
    }

    const size_t dataLength = maxPacketLength - HEADER_LENGTH;
    const size_t chunkCount = (jpegLength + dataLength - 1) / dataLength;
    if (chunkCount == 0 || chunkCount > 0xFFFF) {
      return false;
    }

    for (size_t chunkIndex = 0, offset = 0; chunkIndex < chunkCount;
         ++chunkIndex) {
      const size_t remaining = jpegLength - offset;
      const size_t chunkLength = remaining < dataLength ? remaining : dataLength;
      packet[0] = 'R';
      packet[1] = isPhoto ? 'P' : 'C';
      packet[2] = static_cast<uint8_t>(sequence & 0xFF);
      packet[3] = static_cast<uint8_t>(sequence >> 8);
      packet[4] = static_cast<uint8_t>(chunkIndex & 0xFF);
      packet[5] = static_cast<uint8_t>(chunkIndex >> 8);
      packet[6] = static_cast<uint8_t>(chunkCount & 0xFF);
      packet[7] = static_cast<uint8_t>(chunkCount >> 8);
      memcpy(packet + HEADER_LENGTH, jpeg + offset, chunkLength);
      cameraTx->setValue(packet, HEADER_LENGTH + chunkLength);
      cameraTx->notify();
      offset += chunkLength;
      delay(2);
    }
    return true;
  }

 private:
  bool notificationsEnabled(
      BLECharacteristic *characteristic,
      const NotificationSubscription &subscription) const {
    if (server == nullptr || characteristic == nullptr ||
        server->getConnectedCount() == 0) {
      return false;
    }
#if defined(CONFIG_BLUEDROID_ENABLED)
    BLE2902 *configuration = static_cast<BLE2902 *>(
        characteristic->getDescriptorByUUID(static_cast<uint16_t>(0x2902)));
    return configuration != nullptr && configuration->getNotifications();
#else
    return subscription.enabled;
#endif
  }

  size_t notificationPayloadSize(
      const NotificationSubscription &subscription) const {
    uint16_t mtu = 23;
    if (server != nullptr && server->getConnectedCount() > 0) {
      const uint16_t connectionId =
          subscription.enabled ? subscription.connectionId : server->getConnId();
      const uint16_t peerMtu = server->getPeerMTU(connectionId);
      if (peerMtu > 3) {
        mtu = peerMtu;
      }
    }
    const size_t payloadLength = static_cast<size_t>(mtu - 3);
    return payloadLength < 244 ? payloadLength : 244;
  }
};

static LogPrint SerialLog(Serial);
#undef Serial
#define Serial SerialLog

class WaveRadarCallbacks : public BLEServerCallbacks {
 public:
  void onDisconnect(BLEServer *) override {
    SerialLog.logSubscription.enabled = false;
    SerialLog.cameraSubscription.enabled = false;
    BLEDevice::startAdvertising();
  }
};

inline void waveRadarBegin(const char *name) {
  if (!BLEDevice::init(name)) {
    Serial.println("[BLE] Initialization failed.");
    return;
  }
  BLEDevice::setMTU(247);

  SerialLog.server = BLEDevice::createServer();
  if (SerialLog.server == nullptr) {
    Serial.println("[BLE] GATT server creation failed.");
    return;
  }

  SerialLog.server->setCallbacks(new WaveRadarCallbacks());
  BLEService *service = SerialLog.server->createService(NUS_SERVICE);
  SerialLog.tx = service->createCharacteristic(
      NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  SerialLog.tx->setCallbacks(&SerialLog.logSubscription);
  SerialLog.cameraTx = service->createCharacteristic(
      CAMERA_TX, BLECharacteristic::PROPERTY_NOTIFY);
  SerialLog.cameraTx->setCallbacks(&SerialLog.cameraSubscription);
#if defined(CONFIG_BLUEDROID_ENABLED)
  SerialLog.tx->addDescriptor(new BLE2902());
  SerialLog.cameraTx->addDescriptor(new BLE2902());
#endif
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
