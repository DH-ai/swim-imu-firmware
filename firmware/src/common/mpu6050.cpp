#include <Arduino.h>
#include <Wire.h>

#include "mpu6050.h"

namespace mpu6050 {
namespace {

bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t address, uint8_t reg, uint8_t* data, size_t size) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, size, true) != size) {
        return false;
    }
    for (size_t i = 0; i < size; ++i) {
        data[i] = static_cast<uint8_t>(Wire.read());
    }
    return true;
}

int16_t signedWord(const uint8_t* bytes) {
    const int32_t value = (static_cast<int32_t>(bytes[0]) << 8) | bytes[1];
    return static_cast<int16_t>(value >= 32768 ? value - 65536 : value);
}

}  // namespace

Sensor initialize(uint32_t sensorHz, uint8_t dlpf) {
    Sensor sensor{};
    if (!Wire.begin(D4, D5, 100000)) {
        return {};
    }
    Wire.setTimeOut(5);
    for (const uint8_t candidate : {0x68, 0x69}) {
        uint8_t value = 0;
        if (readRegisters(candidate, 0x75, &value, 1) &&
            (value == identity || value == mpu6500Identity)) {
            sensor = {candidate, value};
            break;
        }
    }
    const auto address = sensor.address;
    if (!address || !writeRegister(address, 0x6b, 0x80)) {
        return {};
    }
    delay(100);
    // PLL clock, all axes enabled, DLPF, rate divider, gyro/accel range, data-ready status.
    const uint8_t settings[][2] = {
        {0x6b, 0x01}, {0x6c, 0x00}, {0x1a, dlpf}, {0x19, static_cast<uint8_t>(1000 / sensorHz - 1)},
        {0x1b, 0x10}, {0x1c, 0x10}, {0x38, 0x01}
    };
    for (const auto& setting : settings) {
        uint8_t value = 0;
        if (!writeRegister(address, setting[0], setting[1]) ||
            !readRegisters(address, setting[0], &value, 1) || value != setting[1]) {
            return {};
        }
    }
    if (sensor.identity == mpu6500Identity) {
        // MPU-6500 selects the accelerometer low-pass filter in ACCEL_CONFIG2.
        uint8_t setting = 0;
        if (!writeRegister(address, 0x1d, dlpf) ||
            !readRegisters(address, 0x1d, &setting, 1) || setting != dlpf) {
            return {};
        }
    }
    delay(50);
    // Require at least one hardware update before accepting samples.
    uint8_t status = 0;
    return readRegisters(address, 0x3a, &status, 1) && (status & 1) ? sensor : Sensor{};
}

ReadResult read(uint8_t address, Axes& axes) {
    uint8_t values[15];
    // Read INT_STATUS and the six axes in one burst, skipping temperature.
    if (!readRegisters(address, 0x3a, values, sizeof(values))) {
        return ReadResult::Error;
    }
    if (!(values[0] & 1)) {
        return ReadResult::Stale;
    }
    axes = {signedWord(values + 1), signedWord(values + 3), signedWord(values + 5),
            signedWord(values + 9), signedWord(values + 11), signedWord(values + 13)};
    return ReadResult::Ready;
}

}  // namespace mpu6050
