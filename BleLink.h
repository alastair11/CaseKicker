#ifndef BLE_LINK
#define BLE_LINK

// Bluetooth Low Energy link to the Case Kicker web app.
//
// One service with three characteristics:
//   STATUS   (notify, 8 bytes, ~20 times a second)
//              float32 arm angle (little endian), uint8 flags, uint8 reserved, uint16 session kicks
//              flags: bit0 = armed (arm has been down, waiting to kick), bit1 = angle ready (always set
//                     with fixed angles; on 2.0, once the arm pivot has been learned),
//                     bit2 = kicker on
//   SETTINGS (read, JSON) all settings plus the list of presses
//   COMMAND  (write, JSON) any subset of settings to change, e.g. {"trigger":86.5} or {"press":2}
//   UPDATE   (write, notify, read) firmware update, see "Firmware update" below
//
// Bluetooth is off at every power-on and is turned on from the Bluetooth menu page. The radio is set
// up the first time it is turned on; "off" after that stops advertising and drops any connection.
//
// BLE callbacks run on the Bluetooth task, so they only copy data. Everything that touches settings,
// the servo or EEPROM happens in the main loop via takeCommand().

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <esp_mac.h>
#include <Update.h>
#include <atomic>
#if defined(CONFIG_BLUEDROID_ENABLED)
#include <BLE2902.h>  // NimBLE adds this descriptor by itself
#endif

#define BLE_SERVICE_UUID  "3eda5b96-16cf-4c41-ab74-b6fa8998b356"
#define BLE_STATUS_UUID   "3eda5b97-16cf-4c41-ab74-b6fa8998b356"
#define BLE_SETTINGS_UUID "3eda5b98-16cf-4c41-ab74-b6fa8998b356"
#define BLE_COMMAND_UUID  "3eda5b99-16cf-4c41-ab74-b6fa8998b356"
#define BLE_UPDATE_UUID   "3eda5b9a-16cf-4c41-ab74-b6fa8998b356"

// ---- Firmware update ----
// The app writes packets to UPDATE, each one waiting for the write response:
//   0x01 BEGIN  uint32 image size
//   0x02 DATA   uint32 offset, then image bytes (at most maxChunk bytes, sent in order)
//   0x03 END
//   0x04 CANCEL
// The kicker notifies (and returns on read) 12 bytes:
//   uint8 state, uint8 error, uint16 maxChunk, uint32 bytes received, uint32 image size
// After BEGIN the main loop calls startUpdate() straight away (or once a kick in progress ends), which
// opens the spare firmware slot. Data goes there, so the running firmware is untouched until the
// whole image has arrived and passed its checks. (Firmware 1.2.0 and earlier waited for a button hold here.)
enum UpdateState : uint8_t {
  UPDATE_IDLE = 0,
  UPDATE_WAITING = 1,    // asked for; the main loop is about to start it
  UPDATE_RECEIVING = 2,
  UPDATE_FINISHING = 3,  // all data in, checking the image
  UPDATE_DONE = 4,       // about to restart on the new firmware
  UPDATE_FAILED = 5
};
enum UpdateError : uint8_t {
  UPDATE_OK = 0,
  UPDATE_DECLINED = 1,     // cancelled with the button on the kicker
  UPDATE_TIMED_OUT = 2,    // the data stopped coming
  UPDATE_TOO_BIG = 3,      // could not start: image too big for the firmware slot
  UPDATE_WRITE_FAILED = 4,
  UPDATE_CHECK_FAILED = 5, // the received image is not valid firmware for this kicker
  UPDATE_CANCELLED = 6,    // cancelled in the app
  UPDATE_DISCONNECTED = 7,
  UPDATE_BAD_PACKET = 8
};

class BleLink : public BLEServerCallbacks, public BLECharacteristicCallbacks {
public:
  static const int MAX_COMMAND = 256;

  bool isOn() {
    return on;
  }

  bool isConnected() {
    return connected.load();
  }

  const char* getName() {
    return name;
  }

  void turnOn() {
    if (!initialised) {
      uint8_t mac[6];
      esp_read_mac(mac, ESP_MAC_BT);
      snprintf(name, sizeof(name), "CaseKicker-%02X%02X", mac[4], mac[5]);

      BLEDevice::init(name);
      BLEDevice::setMTU(517);  // bigger packets make firmware updates much faster
      server = BLEDevice::createServer();
      server->setCallbacks(this);

      BLEService* service = server->createService(BLE_SERVICE_UUID);
      status = service->createCharacteristic(BLE_STATUS_UUID, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
#if defined(CONFIG_BLUEDROID_ENABLED)
      status->addDescriptor(new BLE2902());
#endif
      settings = service->createCharacteristic(BLE_SETTINGS_UUID, BLECharacteristic::PROPERTY_READ);
      command = service->createCharacteristic(BLE_COMMAND_UUID, BLECharacteristic::PROPERTY_WRITE);
      command->setCallbacks(this);
      update = service->createCharacteristic(BLE_UPDATE_UUID,
                 BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
#if defined(CONFIG_BLUEDROID_ENABLED)
      update->addDescriptor(new BLE2902());
#endif
      update->setCallbacks(this);
      updateLock = xSemaphoreCreateMutex();
      publishUpdateState(false);
      service->start();

      BLEAdvertising* advertising = BLEDevice::getAdvertising();
      advertising->addServiceUUID(BLE_SERVICE_UUID);
      advertising->setScanResponse(true);
      initialised = true;
    }
    on = true;
    BLEDevice::startAdvertising();
    Serial.printf("Bluetooth on: %s\n", name);
  }

  void turnOff() {
    if (!initialised) {
      return;
    }
    on = false;
    BLEDevice::stopAdvertising();
    if (connected.load()) {
      server->disconnect(server->getConnId());
    }
    Serial.println("Bluetooth off");
  }

  // Sends the live status to a connected app.
  void notifyStatus(float angle, uint8_t flags, uint16_t kicks) {
    if (!on || !connected.load()) {
      return;
    }
    uint8_t data[8];
    memcpy(data, &angle, 4);
    data[4] = flags;
    data[5] = 0;
    data[6] = kicks & 0xFF;
    data[7] = kicks >> 8;
    status->setValue(data, sizeof(data));
    status->notify();
  }

  void setSettingsJson(const char* json) {
    if (initialised) {
      settings->setValue(json);
    }
  }

  // Copies the latest command written by the app into out. Returns false if there is none.
  bool takeCommand(char* out, size_t size) {
    if (!commandReady.load()) {
      return false;
    }
    strncpy(out, pendingCommand, size - 1);
    out[size - 1] = 0;
    commandReady.store(false);
    return true;
  }


  // ---- Firmware update (main loop side) ----
  UpdateState updateState() {
    return (UpdateState) state.load();
  }

  UpdateError updateError() {
    return (UpdateError) error.load();
  }

  uint32_t updateSize() {
    return imageSize;
  }

  uint32_t updateReceived() {
    return received.load();
  }

  unsigned long lastUpdateDataMs() {
    return lastDataMs.load();
  }

  // Opens the spare firmware slot and lets data in.
  bool startUpdate() {
    bool ok = false;
    xSemaphoreTake(updateLock, portMAX_DELAY);
    if (state.load() == UPDATE_WAITING) {
      if (Update.begin(imageSize)) {
        received.store(0);
        lastDataMs.store(millis());
        state.store(UPDATE_RECEIVING);
        ok = true;
      } else {
        Serial.printf("Update.begin failed: %s\n", Update.errorString());
        error.store(UPDATE_TOO_BIG);
        state.store(UPDATE_FAILED);
      }
    }
    xSemaphoreGive(updateLock);
    if (ok) {
      // Ask for a short connection interval (7.5-15 ms) so packets go through faster.
      server->requestConnParams(server->getConnId(), 6, 12, 0, 400);
    }
    publishUpdateState(true);
    return ok;
  }

  // Checks the received image and makes it the one to start next time.
  bool finishUpdate() {
    bool ok = false;
    xSemaphoreTake(updateLock, portMAX_DELAY);
    if (state.load() == UPDATE_FINISHING) {
      if (Update.end()) {
        state.store(UPDATE_DONE);
        ok = true;
      } else {
        Serial.printf("Update.end failed: %s\n", Update.errorString());
        error.store(UPDATE_CHECK_FAILED);
        state.store(UPDATE_FAILED);
      }
    }
    xSemaphoreGive(updateLock);
    publishUpdateState(true);
    return ok;
  }

  // Stops an update; whatever was received is thrown away and the running firmware is kept.
  void failUpdate(UpdateError why) {
    xSemaphoreTake(updateLock, portMAX_DELAY);
    UpdateState s = (UpdateState) state.load();
    if (s == UPDATE_WAITING || s == UPDATE_RECEIVING || s == UPDATE_FINISHING) {
      error.store(why);
      state.store(UPDATE_FAILED);
    }
    if (Update.isRunning()) {
      Update.abort();
    }
    xSemaphoreGive(updateLock);
    publishUpdateState(true);
  }

  // After a failure has been shown: ready for the next attempt.
  void clearUpdate() {
    xSemaphoreTake(updateLock, portMAX_DELAY);
    if (Update.isRunning()) {
      Update.abort();
    }
    state.store(UPDATE_IDLE);
    xSemaphoreGive(updateLock);
    publishUpdateState(true);  // tells the app it can try again
  }

  // ---- BLE callbacks (Bluetooth task) ----
  void onConnect(BLEServer* s) override {
    connected.store(true);
    BLEDevice::stopAdvertising();  // one app at a time
  }

  void onDisconnect(BLEServer* s) override {
    connected.store(false);
    if (on) {
      BLEDevice::startAdvertising();
    }
  }

  void onWrite(BLECharacteristic* c) override {
    if (c == update) {
      String v = c->getValue();
      handleUpdatePacket((const uint8_t*) v.c_str(), v.length());
      return;
    }
    if (commandReady.load()) {
      return;  // previous command not handled yet; the app waits for its result before sending more
    }
    String v = c->getValue();
    strncpy(pendingCommand, v.c_str(), MAX_COMMAND - 1);
    pendingCommand[MAX_COMMAND - 1] = 0;
    commandReady.store(true);
  }

private:
  uint32_t readU32(const uint8_t* p) {
    return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
  }

  uint16_t maxChunk() {
    int mtu = connected.load() ? server->getPeerMTU(server->getConnId()) : 23;
    int chunk = min(mtu - 3, 512) - 5;  // ATT header, then our 5-byte DATA header
    return chunk < 16 ? 16 : chunk;
  }

  void publishUpdateState(bool notify) {
    uint8_t d[12];
    uint16_t chunk = maxChunk();
    uint32_t r = received.load();
    d[0] = state.load();
    d[1] = error.load();
    d[2] = chunk & 0xFF;
    d[3] = chunk >> 8;
    memcpy(d + 4, &r, 4);
    memcpy(d + 8, &imageSize, 4);
    update->setValue(d, sizeof(d));
    if (notify && connected.load()) {
      update->notify();
    }
  }

  // Bluetooth task. Writes go straight into the spare firmware slot; the write response is only
  // sent once this returns, which also paces the app.
  void handleUpdatePacket(const uint8_t* d, size_t n) {
    if (n < 1) {
      return;
    }
    bool changed = false;
    xSemaphoreTake(updateLock, portMAX_DELAY);
    UpdateState s = (UpdateState) state.load();
    switch (d[0]) {
      case 0x01:  // BEGIN
        // Not while the kicker is still showing the result of the last attempt (state FAILED).
        if (n >= 5 && (s == UPDATE_IDLE || s == UPDATE_WAITING)) {
          imageSize = readU32(d + 1);
          received.store(0);
          error.store(UPDATE_OK);
          state.store(UPDATE_WAITING);
          changed = true;
        }
        break;
      case 0x02:  // DATA
        if (s != UPDATE_RECEIVING) {
          break;  // not started yet, or already failed: ignore
        }
        if (n < 6 || readU32(d + 1) != received.load() || received.load() + (n - 5) > imageSize) {
          error.store(UPDATE_BAD_PACKET);
          state.store(UPDATE_FAILED);
          changed = true;
        } else if (Update.write((uint8_t*) d + 5, n - 5) != n - 5) {
          Serial.printf("Update.write failed: %s\n", Update.errorString());
          error.store(UPDATE_WRITE_FAILED);
          state.store(UPDATE_FAILED);
          changed = true;
        } else {
          received.store(received.load() + (n - 5));
          lastDataMs.store(millis());
        }
        break;
      case 0x03:  // END
        if (s == UPDATE_RECEIVING) {
          if (received.load() == imageSize) {
            state.store(UPDATE_FINISHING);
          } else {
            error.store(UPDATE_BAD_PACKET);
            state.store(UPDATE_FAILED);
          }
          changed = true;
        }
        break;
      case 0x04:  // CANCEL
        if (s == UPDATE_WAITING || s == UPDATE_RECEIVING) {
          error.store(UPDATE_CANCELLED);
          state.store(UPDATE_FAILED);
          changed = true;
        }
        break;
    }
    xSemaphoreGive(updateLock);
    if (changed) {
      publishUpdateState(true);
    }
  }

  bool initialised = false;
  bool on = false;
  char name[20] = "CaseKicker";
  BLEServer* server = nullptr;
  BLECharacteristic* status = nullptr;
  BLECharacteristic* settings = nullptr;
  BLECharacteristic* command = nullptr;
  BLECharacteristic* update = nullptr;
  SemaphoreHandle_t updateLock = nullptr;
  std::atomic<uint8_t> state{UPDATE_IDLE};
  std::atomic<uint8_t> error{UPDATE_OK};
  std::atomic<uint32_t> received{0};
  std::atomic<unsigned long> lastDataMs{0};
  uint32_t imageSize = 0;
  std::atomic<bool> connected{false};
  std::atomic<bool> commandReady{false};
  char pendingCommand[MAX_COMMAND];
};

#endif // BLE_LINK
