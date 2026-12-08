#pragma once

#include <stdint.h>

#include "mpu6050.h"

namespace orientation {

constexpr uint16_t valid = 1 << 0;
constexpr uint16_t newReference = 1 << 1;
constexpr uint16_t gap = 1 << 2;
constexpr uint16_t accelNearRail = 1 << 3;
constexpr uint16_t gyroNearRail = 1 << 4;

struct Vec3 {
    float x, y, z;
};

struct Quaternion {
    float w, x, y, z;
};

struct Estimate {
    Quaternion pose;
    Vec3 linearMs2;
    uint16_t flags;
    uint16_t gravityPermille;
};

struct StationaryReference {
    Vec3 gyroBiasDps;
    Vec3 gravityG;
    uint32_t samples;
};

class Filter {
public:
    explicit Filter(uint32_t targetHz, float maxStationaryRateDps = 5.0f)
        : nominalPeriodUs_(1000000 / targetHz), maxStationaryRateDps_(maxStationaryRateDps) {}
    Estimate update(const mpu6050::Axes& axes, uint64_t stampUs, uint32_t index);
    void reset();
    void seed(const StationaryReference& reference);
    bool tracking() const { return initialized_; }
    StationaryReference reference() const { return reference_; }

private:
    bool calibrate(Vec3 accel, Vec3 gyro, uint64_t stampUs);
    void clearCalibration();

    uint32_t nominalPeriodUs_;
    float maxStationaryRateDps_;
    uint64_t previousUs_ = 0;
    uint32_t previousIndex_ = 0;
    bool initialized_ = false;
    bool seedPending_ = false;
    Quaternion pose_{1, 0, 0, 0};
    Vec3 bias_{};
    StationaryReference reference_{};
    uint64_t stillSinceUs_ = 0;
    uint32_t stillCount_ = 0;
    Vec3 accelSum_{}, accelSquared_{}, gyroSum_{}, gyroSquared_{};
};

}  // namespace orientation
