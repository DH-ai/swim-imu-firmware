#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "orientation.h"

namespace recording {

constexpr char fileMagic[8] = {'S', 'W', 'I', 'M', 'I', 'M', 'U', '1'};
constexpr char dataMagic[4] = {'D', 'A', 'T', 'A'};
constexpr char doneMagic[4] = {'D', 'O', 'N', 'E'};
constexpr uint16_t maxChunkSamples = 40;
constexpr uint16_t rawVersion = 1;
constexpr uint16_t fusedVersion = 2;

struct Header {
    char magic[8];
    uint16_t version;
    uint16_t headerBytes;
    uint32_t session;
    uint32_t targetHz;
    uint32_t sensorHz;
    uint16_t accelRangeG;
    uint16_t gyroRangeDps;
    uint32_t accelLsbPerG;
    uint32_t gyroLsbPerDpsX10;
    uint8_t address;
    uint8_t identity;
    uint8_t dlpf;
    uint8_t reserved;
    char firmware[16];
    uint32_t resetReason;
    uint32_t crc;
};

// Records are copied to disk in the ESP32's little-endian byte order.
struct Sample {
    uint64_t tUs;
    uint32_t index;
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
};

struct FusedSample {
    Sample raw;
    orientation::Estimate estimate;
};

struct Frame {
    char magic[4];
    uint16_t count;
    uint16_t reserved;
    uint32_t bytes;
    uint32_t crc;
};

struct Summary {
    uint32_t slots;
    uint32_t readErrors;
    uint32_t stale;
    uint32_t missed;
    uint32_t overflow;
    uint32_t written;
    uint32_t peakQueue;
    uint32_t maxSyncUs;
    uint64_t acquiredUntilUs;
};

static_assert(sizeof(Header) == 64 && offsetof(Header, crc) == 60, "header layout");
static_assert(sizeof(Sample) == 24 && offsetof(Sample, gz) == 22, "sample layout");
static_assert(sizeof(FusedSample) == 56 && offsetof(FusedSample, estimate) == 24 &&
              sizeof(orientation::Estimate) == 32 &&
              offsetof(orientation::Estimate, flags) == 28, "version 2 sample layout");
static_assert(sizeof(Frame) == 16 && offsetof(Frame, crc) == 12, "frame layout");
static_assert(sizeof(Summary) == 40 && offsetof(Summary, acquiredUntilUs) == 32,
              "summary layout");

inline uint32_t crcUpdate(uint32_t crc, const void* data, size_t size) {
    auto bytes = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < size; ++i) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit) {
            const uint32_t mask = 0u - (crc & 1u);
            crc = (crc >> 1) ^ (0xedb88320u & mask);
        }
    }
    return crc;
}

inline uint32_t headerCrc(const Header& header) {
    return ~crcUpdate(UINT32_MAX, &header, offsetof(Header, crc));
}

inline uint32_t frameCrc(const Frame& frame, const void* payload) {
    const uint32_t prefix = crcUpdate(UINT32_MAX, &frame, offsetof(Frame, crc));
    return ~crcUpdate(prefix, payload, frame.bytes);
}

inline uint32_t sessionNumber(const char* filename) {
    if (strlen(filename) != 11 || (filename[0] != 'S' && filename[0] != 's') ||
        filename[7] != '.' || (filename[8] != 'B' && filename[8] != 'b') ||
        (filename[9] != 'I' && filename[9] != 'i') ||
        (filename[10] != 'N' && filename[10] != 'n')) {
        return 0;
    }
    uint32_t id = 0;
    for (int i = 1; i <= 6; ++i) {
        if (filename[i] < '0' || filename[i] > '9') {
            return 0;
        }
        id = id * 10 + (filename[i] - '0');
    }
    return id;
}

}  // namespace recording
