#pragma once

#include <cstddef>
#include <cstdint>

#include "mpu6050.h"

namespace swim_ble {

constexpr uint8_t protocol = 1;
constexpr uint32_t previewHz = 25;
constexpr size_t chunkBytes = 480;

enum class Action : uint8_t { Calibrate = 1, Start = 2, End = 3, DownloadBin = 4, DownloadEvents = 5 };

struct Request {
    uint8_t version;
    Action action;
    uint16_t reserved;
    uint32_t id;
    uint32_t boot;
    uint32_t session;
    uint32_t offset;
};
static_assert(sizeof(Request) == 20, "command must fit the default BLE MTU");

bool begin();
void service();
bool take(Request& request);
bool previewSubscribed();
void publish(const char* json);
void download(uint8_t* data, size_t size);
void sample(uint64_t stampUs, uint16_t index, const mpu6050::Axes& axes);

}  // namespace swim_ble
