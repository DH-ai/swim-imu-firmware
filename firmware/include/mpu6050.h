#pragma once

#include <stdint.h>

namespace mpu6050 {

constexpr uint8_t identity = 0x68;
constexpr uint8_t mpu6500Identity = 0x70;
constexpr uint16_t accelRangeG = 8;
constexpr uint16_t gyroRangeDps = 1000;
constexpr uint32_t accelLsbPerG = 4096;
constexpr uint32_t gyroLsbPerDpsX10 = 328;

struct Axes {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
};

enum class ReadResult { Ready, Stale, Error };

struct Sensor {
    uint8_t address;
    uint8_t identity;
};

// Both fields are zero until the device is detected and its setup is verified.
Sensor initialize(uint32_t sensorHz, uint8_t dlpf);
ReadResult read(uint8_t address, Axes& axes);

}  // namespace mpu6050
