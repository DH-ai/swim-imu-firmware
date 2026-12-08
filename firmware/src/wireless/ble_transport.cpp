#include "swim_ble.h"

#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>

#include <atomic>
#include <cstring>

namespace swim_ble {
namespace {

constexpr char serviceId[] = "6e0a6a01-57cd-4070-9f68-01af993f5500";
constexpr char commandId[] = "6e0a6a02-57cd-4070-9f68-01af993f5500";
constexpr char statusId[] = "6e0a6a03-57cd-4070-9f68-01af993f5500";
constexpr char previewId[] = "6e0a6a04-57cd-4070-9f68-01af993f5500";
constexpr char downloadId[] = "6e0a6a05-57cd-4070-9f68-01af993f5500";

BLECharacteristic* previewValue = nullptr;
BLE2902 previewSubscription;
QueueHandle_t requests = nullptr;
std::atomic<bool> connected{false};
std::atomic<bool> restartAdvertising{false};

class Connection : public BLEServerCallbacks {
    void onConnect(BLEServer*) override { connected.store(true); }
    void onDisconnect(BLEServer*) override {
        connected.store(false);
        restartAdvertising.store(true);
    }
};

class Commands : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic*, esp_ble_gatts_cb_param_t* param) override {
        if (param->write.is_prep || param->write.len != sizeof(Request)) {
            return;
        }
        Request request{};
        memcpy(&request, param->write.value, sizeof(request));
        xQueueSend(requests, &request, 0);
    }
};

class ReadableValue : public BLECharacteristicCallbacks {
public:
    bool begin() {
        guard = xSemaphoreCreateMutex();
        return guard != nullptr;
    }
    void save(const uint8_t* data, size_t size) {
        if (guard && size <= sizeof(bytes)) {
            xSemaphoreTake(guard, portMAX_DELAY);
            memcpy(bytes, data, size);
            length = size;
            xSemaphoreGive(guard);
        }
    }
    void onRead(BLECharacteristic* characteristic) override {
        xSemaphoreTake(guard, portMAX_DELAY);
        characteristic->setValue(bytes, length);
        xSemaphoreGive(guard);
    }

private:
    SemaphoreHandle_t guard = nullptr;
    uint8_t bytes[512]{};
    size_t length = 0;
};
Connection connection;
Commands commands;
ReadableValue statusValue, downloadValue;

struct PreviewSample {
    uint32_t clockLow;
    uint16_t clockHigh;
    uint16_t index;
    mpu6050::Axes axes;
};
static_assert(sizeof(PreviewSample) == 20, "sample must fit the default BLE MTU");

}  // namespace

bool begin() {
    requests = xQueueCreate(4, sizeof(Request));
    if (!requests || !statusValue.begin() || !downloadValue.begin()) {
        return false;
    }
    BLEDevice::init("Swim Logger");
    BLEDevice::setMTU(517);
    auto* server = BLEDevice::createServer();
    server->setCallbacks(&connection);
    auto* gatt = server->createService(BLEUUID(std::string(serviceId)), 16);
    auto* command = gatt->createCharacteristic(commandId, BLECharacteristic::PROPERTY_WRITE);
    command->setCallbacks(&commands);
    gatt->createCharacteristic(statusId, BLECharacteristic::PROPERTY_READ)->setCallbacks(&statusValue);
    previewValue = gatt->createCharacteristic(previewId, BLECharacteristic::PROPERTY_NOTIFY);
    previewValue->addDescriptor(&previewSubscription);
    gatt->createCharacteristic(downloadId, BLECharacteristic::PROPERTY_READ)->setCallbacks(&downloadValue);
    gatt->start();
    auto* advertising = BLEDevice::getAdvertising();
    advertising->addServiceUUID(serviceId);
    advertising->setScanResponse(true);
    advertising->start();
    return true;
}

void service() {
    if (restartAdvertising.exchange(false) && !connected.load()) {
        BLEDevice::startAdvertising();
    }
}

bool take(Request& request) {
    return requests && xQueueReceive(requests, &request, 0) == pdTRUE;
}

bool previewSubscribed() {
    return connected.load() && previewSubscription.getNotifications();
}

void publish(const char* json) {
    statusValue.save(reinterpret_cast<const uint8_t*>(json), strlen(json));
}

void download(uint8_t* data, size_t size) {
    downloadValue.save(data, size);
}

void sample(uint64_t stampUs, uint16_t index, const mpu6050::Axes& axes) {
    PreviewSample packet{uint32_t(stampUs), uint16_t(stampUs >> 32), index, axes};
    previewValue->setValue(reinterpret_cast<uint8_t*>(&packet), sizeof(packet));
    previewValue->notify();
}

}  // namespace swim_ble
