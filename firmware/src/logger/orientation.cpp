#include "orientation.h"

#include <cmath>

namespace orientation {
namespace {

constexpr float g = 9.80665f;
constexpr float radPerDeg = 0.0174532925199433f;
constexpr float correctionGain = 2.0f;
constexpr float gravityMarginG = 0.15f;
constexpr uint32_t stationaryUs = 2000000;
constexpr uint32_t maxGapUs = 100000;

Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(Vec3 a, float scale) { return {a.x * scale, a.y * scale, a.z * scale}; }
Vec3 square(Vec3 a) { return {a.x * a.x, a.y * a.y, a.z * a.z}; }

float norm(Vec3 a) {
    const Vec3 squared = square(a);
    return std::sqrt(squared.x + squared.y + squared.z);
}

Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}

Quaternion multiply(Quaternion a, Quaternion b) {
    return {
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
    };
}

Quaternion conjugate(Quaternion a) { return {a.w, -a.x, -a.y, -a.z}; }

Vec3 rotate(Quaternion q, Vec3 a) {
    const Vec3 v{q.x, q.y, q.z};
    const Vec3 twiceCross = cross(v, a) * 2;
    return a + twiceCross * q.w + cross(v, twiceCross);
}

Quaternion normalized(Quaternion q) {
    const float inverse = 1 / std::sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    return {q.w*inverse, q.x*inverse, q.y*inverse, q.z*inverse};
}

Quaternion tilt(Vec3 up) {
    const float roll = std::atan2(up.y, up.z) * .5f;
    const float pitch = std::atan2(-up.x, std::hypot(up.y, up.z)) * .5f;
    return multiply({std::cos(pitch), 0, std::sin(pitch), 0},
                    {std::cos(roll), std::sin(roll), 0, 0});
}

bool nearRail(int16_t a, int16_t b, int16_t c) {
    return std::abs(int(a)) >= 32113 || std::abs(int(b)) >= 32113 || std::abs(int(c)) >= 32113;
}

bool stable(Vec3 sum, Vec3 squared, float inverseCount, float maxStd) {
    const Vec3 variance = squared * inverseCount - square(sum * inverseCount);
    const float bound = maxStd * maxStd;
    return variance.x <= bound && variance.y <= bound && variance.z <= bound;
}

Estimate output(Quaternion pose, Vec3 accel, uint16_t flags, float weight) {
    const Vec3 linear = flags & accelNearRail ? Vec3{} : (rotate(pose, accel) - Vec3{0, 0, 1}) * g;
    return {pose, linear, static_cast<uint16_t>(flags | valid),
            static_cast<uint16_t>(std::lround(weight * 1000))};
}

}  // namespace

void Filter::clearCalibration() {
    stillCount_ = 0;
    accelSum_ = accelSquared_ = gyroSum_ = gyroSquared_ = {};
}

void Filter::reset() {
    previousUs_ = 0;
    initialized_ = false;
    seedPending_ = false;
    reference_ = {};
    clearCalibration();
}

void Filter::seed(const StationaryReference& reference) {
    reset();
    reference_ = reference;
    pose_ = normalized(tilt(reference.gravityG));
    bias_ = reference.gyroBiasDps * radPerDeg;
    initialized_ = seedPending_ = true;
}

bool Filter::calibrate(Vec3 accel, Vec3 gyro, uint64_t stampUs) {
    if (std::abs(norm(accel) - 1.0f) > .12f || norm(gyro) > maxStationaryRateDps_ * radPerDeg) {
        clearCalibration();
        return false;
    }
    if (stillCount_++ == 0) {
        stillSinceUs_ = stampUs;
    }
    accelSum_ = accelSum_ + accel;
    gyroSum_ = gyroSum_ + gyro;
    accelSquared_ = accelSquared_ + square(accel);
    gyroSquared_ = gyroSquared_ + square(gyro);
    if (stampUs - stillSinceUs_ < stationaryUs) {
        return false;
    }
    const float inverse = 1.0f / stillCount_;
    if (!stable(accelSum_, accelSquared_, inverse, .025f) ||
        !stable(gyroSum_, gyroSquared_, inverse, .5f * radPerDeg)) {
        clearCalibration();
        return false;
    }
    const Vec3 gravity = accelSum_ * inverse;
    pose_ = normalized(tilt(gravity));
    bias_ = gyroSum_ * inverse;
    reference_ = {bias_ * (1 / radPerDeg), gravity, stillCount_};
    initialized_ = true;
    return true;
}

Estimate Filter::update(const mpu6050::Axes& axes, uint64_t stampUs, uint32_t index) {
    const bool continuousClock = previousUs_ && stampUs > previousUs_;
    const uint64_t dt = continuousClock ? stampUs - previousUs_ : 0;
    const bool discontinuity = previousUs_ &&
        (!continuousClock || index != previousIndex_ + 1 || dt > 3 * nominalPeriodUs_ / 2);
    const bool accelClipped = nearRail(axes.ax, axes.ay, axes.az);
    const bool gyroClipped = nearRail(axes.gx, axes.gy, axes.gz);
    uint16_t flags = (discontinuity ? gap : 0) | (accelClipped ? accelNearRail : 0) |
                     (gyroClipped ? gyroNearRail : 0);
    if (discontinuity || gyroClipped || accelClipped) {
        clearCalibration();
    }
    if (gyroClipped || (previousUs_ && !continuousClock) || dt > maxGapUs) {
        initialized_ = false;
        seedPending_ = false;
    }
    previousUs_ = stampUs;
    previousIndex_ = index;

    constexpr float accelScale = 1.0f / mpu6050::accelLsbPerG;
    constexpr float gyroScale = 10 * radPerDeg / mpu6050::gyroLsbPerDpsX10;
    const Vec3 accel{axes.ax * accelScale, axes.ay * accelScale, axes.az * accelScale};
    const Vec3 gyro{axes.gx * gyroScale, axes.gy * gyroScale, axes.gz * gyroScale};
    if (!initialized_) {
        if (!accelClipped && !gyroClipped && calibrate(accel, gyro, stampUs)) {
            return output(pose_, accel, flags | newReference, 0);
        }
        return {{}, {}, flags, 0};
    }
    if (discontinuity) {
        // Preserve the previous pose internally without inventing the missing turn.
        return {{}, {}, flags, 0};
    }
    if (seedPending_) {
        seedPending_ = false;
        return output(pose_, accel, flags | newReference, 0);
    }

    const float magnitude = norm(accel);
    const float weight = accelClipped ? 0 : std::fmax(0, 1 - std::abs(magnitude - 1) / gravityMarginG);
    Vec3 rate = gyro - bias_;
    if (weight > 0) {
        const Vec3 predictedUp = rotate(conjugate(pose_), {0, 0, 1});
        rate = rate + cross(accel * (1 / magnitude), predictedUp) * (correctionGain * weight);
    }
    const Vec3 change = rate * (float(dt) * 1e-6f);
    const float angle = norm(change);
    const float scale = angle > 0.00001f ? std::sin(angle * .5f) / angle : .5f;
    pose_ = normalized(multiply(pose_,
        {std::cos(angle * .5f), change.x*scale, change.y*scale, change.z*scale}));
    return output(pose_, accel, flags, weight);
}

}  // namespace orientation
