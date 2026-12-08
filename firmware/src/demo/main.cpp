#include <Arduino.h>
#include <cinttypes>
#include <cstring>
#include <esp_timer.h>

#include "mpu6050.h"
#include "orientation.h"

namespace {

constexpr uint32_t streamHz = 50;
constexpr int64_t periodUs = 1000000 / streamHz;
constexpr int64_t metadataIntervalUs = 1000000;
constexpr int64_t calibrationTimeoutUs = 10000000;
mpu6050::Sensor imu{};
int64_t nextSampleUs = 0;
int64_t nextMetadataUs = 0;
uint32_t nextIndex = 0;
bool needsNewline = false;
enum class Calibration { Idle, HoldStill, Ready, Timeout, ReadError };
Calibration calibration = Calibration::Idle;
orientation::Filter stationaryFilter(streamHz, 15.0f);
int64_t calibrationDeadlineUs = 0;
uint64_t referenceUs = 0;

void sendLine(const char* line, size_t length) {
    // A short USB write can leave a partial line. Delimit it before the next message.
    if (needsNewline && Serial.write('\n') != 1) {
        return;
    }
    needsNewline = Serial.write(reinterpret_cast<const uint8_t*>(line), length) != length;
}

template <size_t N>
void sendLine(const char (&line)[N]) {
    sendLine(line, N - 1);
}

void sendStatus() {
    const char* const states[] = {"idle", "hold_still", "ready", "timeout", "imu_read_error"};
    char line[128];
    const int size = snprintf(line, sizeof(line),
        "STATUS mode=demo imu=%s calibration=%s t_us=%" PRId64 " next_index=%" PRIu32 "\n",
        imu.address ? "ready" : "unavailable", states[static_cast<int>(calibration)],
        esp_timer_get_time(), nextIndex);
    sendLine(line, size);
}

void sendReference() {
    const auto result = stationaryFilter.reference();
    char line[224];
    const int size = snprintf(line, sizeof(line),
        "CALIBRATED t_us=%" PRIu64 " samples=%" PRIu32
        " gyro_bias_dps=%.4f,%.4f,%.4f gravity_g=%.4f,%.4f,%.4f\n",
        referenceUs, result.samples, result.gyroBiasDps.x, result.gyroBiasDps.y, result.gyroBiasDps.z,
        result.gravityG.x, result.gravityG.y, result.gravityG.z);
    sendLine(line, size);
}

void handleCommand(const char* command) {
    if (strcmp(command, "INFO") == 0) {
        char line[160];
        const int size = snprintf(line, sizeof(line),
            "INFO mode=demo firmware=demo50 control=1 target_hz=%" PRIu32
            " addr=0x%02x who=0x%02x accel_lsb_g=%" PRIu32 " gyro_lsb_dps_x10=%" PRIu32 "\n",
            streamHz, imu.address, imu.identity, mpu6050::accelLsbPerG, mpu6050::gyroLsbPerDpsX10);
        sendLine(line, size);
    } else if (strcmp(command, "STATUS") == 0) {
        sendStatus();
    } else if (strcmp(command, "REFERENCE") == 0) {
        if (calibration == Calibration::Ready) {
            sendReference();
        } else {
            sendLine("CALIBRATION_ERROR no_reference\n");
        }
    } else if (strcmp(command, "CALIBRATE") == 0) {
        if (!imu.address) {
            sendLine("CALIBRATION_ERROR imu_unavailable\n");
            return;
        }
        if (calibration != Calibration::HoldStill) {
            stationaryFilter.reset();
            calibrationDeadlineUs = esp_timer_get_time() + calibrationTimeoutUs;
            calibration = Calibration::HoldStill;
        }
        sendLine("CALIBRATING HOLD_STILL\n");
    } else {
        sendLine("ERROR unsupported demo command\n");
    }
}

void readCommands() {
    static char line[24];
    static size_t length = 0;
    static bool overflow = false;
    for (unsigned remaining = 64; remaining && Serial.available(); --remaining) {
        const int ch = Serial.read();
        if (ch < 0) {
            return;
        }
        if (ch == '\r' || ch == '\n') {
            if (overflow) {
                sendLine("ERROR command too long\n");
            } else if (length) {
                line[length] = '\0';
                handleCommand(line);
            }
            overflow = false;
            length = 0;
        } else if (length < sizeof(line) - 1) {
            line[length++] = static_cast<char>(ch);
        } else {
            overflow = true;
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(3);
    imu = mpu6050::initialize(streamHz * 2, 4);
    nextSampleUs = esp_timer_get_time() + periodUs;
}

void loop() {
    readCommands();
    const int64_t now = esp_timer_get_time();
    if (calibration == Calibration::HoldStill && now >= calibrationDeadlineUs) {
        calibration = Calibration::Timeout;
        sendLine("CALIBRATION_ERROR timeout\n");
    }
    if (now >= nextMetadataUs) {
        nextMetadataUs = now + metadataIntervalUs;
        char line[96];
        const int length = imu.address
            ? snprintf(line, sizeof(line), "META,1,%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n",
                       streamHz, mpu6050::accelLsbPerG, mpu6050::gyroLsbPerDpsX10)
            : snprintf(line, sizeof(line), "ERROR,IMU initialization failed\n");
        sendLine(line, length);
    }
    if (imu.address && now >= nextSampleUs) {
        const auto missed = static_cast<uint32_t>((now - nextSampleUs) / periodUs);
        const uint32_t index = nextIndex + missed;
        nextSampleUs += (static_cast<int64_t>(missed) + 1) * periodUs;
        nextIndex = index + 1;
        mpu6050::Axes axes{};
        const auto stamp = static_cast<uint64_t>(esp_timer_get_time());
        const auto result = mpu6050::read(imu.address, axes);
        if (result == mpu6050::ReadResult::Ready) {
            char line[96];
            const int length = snprintf(line, sizeof(line),
                "IMU,1,%" PRIu64 ",%" PRIu32 ",%d,%d,%d,%d,%d,%d\n",
                stamp, index, axes.ax, axes.ay, axes.az, axes.gx, axes.gy, axes.gz);
            sendLine(line, length);
        }
        if (calibration == Calibration::HoldStill) {
            if (result == mpu6050::ReadResult::Error) {
                calibration = Calibration::ReadError;
                sendLine("CALIBRATION_ERROR imu_read_error\n");
            } else if (result == mpu6050::ReadResult::Ready) {
                stationaryFilter.update(axes, stamp, index);
                if (stationaryFilter.tracking()) {
                    calibration = Calibration::Ready;
                    referenceUs = stamp;
                    sendReference();
                }
            }
        }
    }
    delay(1);
}
