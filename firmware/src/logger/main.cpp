#include <Arduino.h>
#include <SD.h>
#include <SPI.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cinttypes>
#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <esp_system.h>
#include <esp_timer.h>

#include "acquisition.h"
#include "format.h"
#include "mpu6050.h"
#include "orientation.h"

#ifndef LOGGER_BLE
#define LOGGER_BLE 0
#endif
#if LOGGER_BLE
#include "swim_ble.h"
#endif

namespace {

using namespace recording;

#ifndef LOGGER_MANUAL
#define LOGGER_MANUAL 0
#endif
#ifndef LOGGER_SESSION_SECONDS
#define LOGGER_SESSION_SECONDS 0
#endif
constexpr bool startOnBoot = !LOGGER_MANUAL;
constexpr uint32_t targetHz = LOGGER_HZ;
static_assert(targetHz == 50 || targetHz == 100, "select a verified divisor");
static_assert(LOGGER_SESSION_SECONDS >= 0, "session duration cannot be negative");
constexpr uint32_t sessionSeconds = LOGGER_SESSION_SECONDS;
constexpr int64_t sessionDurationUs = int64_t{sessionSeconds} * 1000000;
constexpr uint32_t sensorHz = 2 * targetHz;
constexpr uint32_t periodUs = 1000000 / targetHz;
constexpr uint8_t dlpf = targetHz == 100 ? 3 : 4;
constexpr uint16_t queueCapacity = 512;
constexpr int64_t syncPeriodUs = 1000000;
constexpr int64_t chunkPeriodUs = 500000;
#if LOGGER_BLE
constexpr char firmwareVersion[] = "ble-logger-0.1";
#else
constexpr char firmwareVersion[] = "logger-0.3.0";
#endif
constexpr char sessionDir[] = "/sd/SESSIONS";
constexpr int sdHz = 4000000;

enum class State { Booting, Initializing, Recording, Finalizing, Stopped, Error };
const char* const stateNames[] = {
    "BOOTING", "INITIALIZING", "RECORDING", "FINALIZING", "STOPPED", "ERROR"
};

State state = State::Booting;
const char* lastError = "";
QueueHandle_t queue = nullptr;
TaskHandle_t sampler = nullptr;
esp_timer_handle_t timer = nullptr;
bool timerRunning = false;
enum class Sampling { Idle, Running, StopRequested };
std::atomic<Sampling> sampling{Sampling::Idle};
std::atomic<bool> fusionReady{false};
orientation::Filter fusion(targetHz);
int64_t epochUs = 0;
mpu6050::Sensor imu{};
uint32_t sessionId = 0;
int file = -1;
Summary summary{};
FusedSample batch[maxChunkSamples]{};
uint16_t batchCount = 0;
uint32_t written = 0;
uint32_t maxSyncUs = 0;
int64_t lastChunkUs = 0;
int64_t lastSyncUs = 0;
bool dirty = false;

#if LOGGER_BLE
constexpr int64_t previewPeriodUs = 1000000 / swim_ble::previewHz;
constexpr int64_t calibrationTimeoutUs = 12000000;
enum class Bench { Idle, Calibrating, Armed, Saved };
Bench bench = Bench::Idle;
bool cardReady = false;
bool samplerReady = false;
uint32_t bootId = 0;
uint32_t replyId = 0;
const char* reply = "ok";
const char* detail = "";
uint32_t downloadSize = 0;
int64_t calibrationDeadlineUs = 0;
int64_t calibratedUs = 0;
int64_t nextPreviewUs = 0;
uint64_t lastPreviewSlot = UINT64_MAX;
int64_t endRequestUs = 0;
const char* closure = "";
orientation::Filter benchFilter(swim_ble::previewHz, 15.f);

void publishWireless();
bool writeWirelessEvent(bool ending);
#endif

void sampleTask(void*) {
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const auto phase = sampling.load();
        if (phase != Sampling::Running) {
            if (phase == Sampling::StopRequested) {
                summary.acquiredUntilUs = esp_timer_get_time();
                sampling.store(Sampling::Idle);
            }
            continue;
        }
        const int64_t now = esp_timer_get_time();
        if (acquisition::durationElapsed(now, epochUs, sessionDurationUs)) {
            continue;
        }
        const auto slot = static_cast<uint32_t>((now - epochUs + periodUs / 2) / periodUs);
        if (!acquisition::beginSlot(summary, slot)) {
            continue;
        }
        mpu6050::Axes axes{};
        const auto stamp = static_cast<uint64_t>(esp_timer_get_time());
        const auto result = mpu6050::read(imu.address, axes);
        if (result == mpu6050::ReadResult::Error) {
            ++summary.readErrors;
            continue;
        }
        if (result == mpu6050::ReadResult::Stale) {
            ++summary.stale;
            continue;
        }
        const FusedSample sample{
            {stamp, slot - 1, axes.ax, axes.ay, axes.az, axes.gx, axes.gy, axes.gz},
            fusion.update(axes, stamp, slot - 1)
        };
        fusionReady.store(fusion.tracking());
        const bool sent = xQueueSend(queue, &sample, 0) == pdPASS;
        acquisition::accountQueueResult(summary, sent, sent ? uxQueueMessagesWaiting(queue) : 0);
    }
}

void wakeSampler(void*) {
    xTaskNotifyGive(sampler);
}

bool writeTo(int descriptor, const void* data, size_t bytes) {
    auto pos = static_cast<const uint8_t*>(data);
    while (bytes > 0) {
        const ssize_t result = write(descriptor, pos, bytes);
        if (result < 0 && errno == EINTR) {
            continue;
        }
        if (result <= 0) {
            return false;
        }
        pos += result;
        bytes -= static_cast<size_t>(result);
    }
    return true;
}

bool writeAll(const void* data, size_t bytes) {
    return writeTo(file, data, bytes);
}

bool syncFile() {
    const int64_t before = esp_timer_get_time();
    if (fsync(file) != 0) {
        return false;
    }
    lastSyncUs = esp_timer_get_time();
    maxSyncUs = std::max(maxSyncUs, static_cast<uint32_t>(lastSyncUs - before));
    dirty = false;
    return true;
}

bool writeFrame(const char (&magic)[4], uint16_t count, const void* payload, uint32_t bytes) {
    Frame frame{};
    memcpy(frame.magic, magic, sizeof(frame.magic));
    frame.count = count;
    frame.bytes = bytes;
    frame.crc = frameCrc(frame, payload);
    return writeAll(&frame, sizeof(frame)) && writeAll(payload, bytes);
}

bool writeBatch() {
    if (batchCount == 0) {
        return true;
    }
    if (!writeFrame(dataMagic, batchCount, batch, batchCount * sizeof(FusedSample))) {
        return false;
    }
    written += batchCount;
    batchCount = 0;
    lastChunkUs = esp_timer_get_time();
    dirty = true;
    return true;
}

void sessionPath(char* path, size_t size, uint32_t id) {
    snprintf(path, size, "%s/S%06" PRIu32 ".BIN", sessionDir, id);
}

bool previousHasFooter(uint32_t id) {
    char path[40];
    sessionPath(path, sizeof(path), id);
    const int previous = open(path, O_RDONLY);
    if (previous < 0) {
        return false;
    }
    Header header{};
    Frame footer{};
    Summary previousSummary{};
    const bool valid = read(previous, &header, sizeof(header)) == sizeof(header) &&
                       memcmp(header.magic, fileMagic, sizeof(header.magic)) == 0 &&
                       header.session == id &&
                       (header.version == rawVersion || header.version == fusedVersion) &&
                       header.crc == headerCrc(header) &&
                       lseek(previous, -static_cast<off_t>(sizeof(footer) + sizeof(previousSummary)),
                             SEEK_END) >= static_cast<off_t>(sizeof(header)) &&
                       read(previous, &footer, sizeof(footer)) == sizeof(footer) &&
                       memcmp(footer.magic, doneMagic, sizeof(footer.magic)) == 0 &&
                       footer.count == 0 && footer.reserved == 0 &&
                       footer.bytes == sizeof(previousSummary) &&
                       read(previous, &previousSummary, sizeof(previousSummary)) ==
                           sizeof(previousSummary) &&
                       footer.crc == frameCrc(footer, &previousSummary);
    close(previous);
    return valid;
}

bool startFile() {
    if (mkdir(sessionDir, 0775) != 0 && errno != EEXIST) {
        return false;
    }
    DIR* directory = opendir(sessionDir);
    if (!directory) {
        return false;
    }
    uint32_t previous = 0;
    while (const dirent* entry = readdir(directory)) {
        previous = std::max(previous, sessionNumber(entry->d_name));
    }
    closedir(directory);

    if (previous != 0) {
        Serial.printf("Previous S%06" PRIu32 " footer=%s (use host for full inspection)\n",
                      previous, previousHasFooter(previous) ? "present" : "missing or unreadable");
    }
    for (sessionId = previous + 1; sessionId <= 999999; ++sessionId) {
        char path[40];
        sessionPath(path, sizeof(path), sessionId);
        file = open(path, O_RDWR | O_CREAT | O_EXCL, 0664);
        if (file >= 0 || errno != EEXIST) {
            break;
        }
    }
    if (file < 0) {
        return false;
    }

    Header header{};
    memcpy(header.magic, fileMagic, sizeof(header.magic));
    header.version = fusedVersion;
    header.headerBytes = sizeof(header);
    header.session = sessionId;
    header.targetHz = targetHz;
    header.sensorHz = sensorHz;
    header.accelRangeG = mpu6050::accelRangeG;
    header.gyroRangeDps = mpu6050::gyroRangeDps;
    header.accelLsbPerG = mpu6050::accelLsbPerG;
    header.gyroLsbPerDpsX10 = mpu6050::gyroLsbPerDpsX10;
    header.address = imu.address;
    header.identity = imu.identity;
    header.dlpf = dlpf;
    memcpy(header.firmware, firmwareVersion, sizeof(firmwareVersion));
    header.resetReason = esp_reset_reason();
    header.crc = headerCrc(header);

    Header check{};
    return writeAll(&header, sizeof(header)) && syncFile() &&
           lseek(file, 0, SEEK_SET) == 0 &&
           read(file, &check, sizeof(check)) == sizeof(check) &&
           memcmp(&header, &check, sizeof(header)) == 0 &&
           lseek(file, 0, SEEK_END) == sizeof(header);
}

void requestStop() {
    auto running = Sampling::Running;
    const bool requested = sampling.compare_exchange_strong(running, Sampling::StopRequested);
    if (timerRunning) {
        esp_timer_stop(timer);
        timerRunning = false;
    }
    if (requested) {
        xTaskNotifyGive(sampler);
    }
}

void finalizeSession() {
    requestStop();
    state = State::Finalizing;
    Serial.println("FINALIZING");
}

void fail(const char* message) {
    requestStop();
    if (file >= 0) {
        close(file);
        file = -1;
    }
    lastError = message;
    state = State::Error;
    Serial.printf("ERROR %s\n", message);
#if LOGGER_BLE
    reply = "error";
    detail = message;
    publishWireless();
#endif
}

bool initializeAcquisition() {
    queue = xQueueCreate(queueCapacity, sizeof(FusedSample));
    esp_timer_create_args_t args{};
    args.callback = wakeSampler;
    args.name = "imu";
    if (!queue || esp_timer_create(&args, &timer) != ESP_OK ||
        xTaskCreatePinnedToCore(sampleTask, "sample", 4096, nullptr, 3, &sampler, 0) != pdPASS) {
        return false;
    }
    return true;
}

void status() {
    Serial.printf("%s S%06" PRIu32 " addr=0x%02x who=0x%02x target=%" PRIu32 "Hz odr=%" PRIu32
                  "Hz t_us=%" PRId64 " written=%" PRIu32 " queued=%u staged=%u fusion=%s %s\n",
                  stateNames[static_cast<int>(state)], sessionId, imu.address, imu.identity, targetHz, sensorHz,
                  esp_timer_get_time(), written, queue ? uxQueueMessagesWaiting(queue) : 0,
                  batchCount, fusionReady.load() ? "tracking" : "waiting_for_stillness", lastError);
    if (state == State::Stopped && sessionId) {
        Serial.printf("slots=%" PRIu32 " i2c_errors=%" PRIu32 " stale=%" PRIu32
                      " missed=%" PRIu32 " overflow=%" PRIu32 " peak_queue~=%" PRIu32
                      " max_sync_us=%" PRIu32 "\n",
                      summary.slots, summary.readErrors, summary.stale, summary.missed,
                      summary.overflow, summary.peakQueue, summary.maxSyncUs);
    }
}

void startSession() {
    // Only the main loop opens files, and the previous producer has acknowledged stop.
    summary = {};
    fusion.reset();
    fusionReady.store(false);
    batchCount = 0;
    written = maxSyncUs = 0;
    dirty = false;
    if (!startFile()) {
        fail("microSD session creation or readback failed");
        return;
    }
#if LOGGER_BLE
    fusion.seed(benchFilter.reference());
    if (!writeWirelessEvent(false)) {
        fail("session event write failed");
        return;
    }
#endif
    epochUs = esp_timer_get_time();
    lastChunkUs = epochUs;
    sampling.store(Sampling::Running);
    timerRunning = esp_timer_start_periodic(timer, periodUs) == ESP_OK;
    if (!timerRunning) {
        fail("sampler startup failed");
        return;
    }
    state = State::Recording;
    status();
}

void info() {
    Serial.printf("INFO firmware=%s format=%u sample_bytes=%u target_hz=%" PRIu32
                  " sensor_hz=%" PRIu32 " start_on_boot=%u session_seconds=%" PRIu32 " fusion=gyro_accel_v1"
                  " timestamp=boot_us frame=session_relative raw_axes=6\n",
                  firmwareVersion, fusedVersion, unsigned(sizeof(FusedSample)), targetHz,
                  sensorHz, unsigned(startOnBoot), sessionSeconds);
}

void readCommands() {
    static char command[24]{};
    static size_t length = 0;
    static bool tooLong = false;
    // Bound work per loop even when a terminal floods the endpoint.
    unsigned remaining = 64;
    while (remaining-- && Serial.available()) {
        const int ch = Serial.read();
        if (ch == '\r' || ch == '\n') {
            if (tooLong) {
                Serial.println("ERROR command too long");
            } else if (length != 0) {
                command[length] = '\0';
                if (strcmp(command, "STOP") == 0 && state == State::Recording) {
#if LOGGER_BLE
                    endRequestUs = esp_timer_get_time();
                    closure = "usb_stop";
#endif
                    finalizeSession();
                } else if (!LOGGER_BLE && strcmp(command, "START") == 0 && state == State::Stopped) {
                    startSession();
                } else if (strcmp(command, "INFO") == 0) {
                    info();
                } else if (strcmp(command, "STATUS") == 0 || strcmp(command, "STOP") == 0 ||
                           strcmp(command, "START") == 0) {
                    status();
                } else {
                    Serial.println("Commands: START, STOP, STATUS, INFO");
                }
            }
            length = 0;
            tooLong = false;
        } else if (ch >= 0 && length < sizeof(command) - 1 && !tooLong) {
            command[length++] = static_cast<char>(ch);
        } else {
            tooLong = true;
        }
    }
}

void finishFile() {
    if (!writeBatch() || (dirty && !syncFile())) {
        fail("final data write or sync failed");
        return;
    }
    summary.written = written;
    summary.maxSyncUs = maxSyncUs;
    if (!writeFrame(doneMagic, 0, &summary, sizeof(summary)) || !syncFile()) {
        fail("completion footer write or sync failed");
        return;
    }
    const int result = close(file);
    file = -1;
    if (result != 0) {
        fail("recording close failed");
        return;
    }
#if LOGGER_BLE
    if (!writeWirelessEvent(true)) {
        fail("closing event write failed");
        return;
    }
    bench = Bench::Saved;
    reply = "ok";
    detail = "saved";
#endif
    state = State::Stopped;
    status();
#if LOGGER_BLE
    publishWireless();
#endif
}

#if LOGGER_BLE
const char* wirelessState() {
    switch (state) {
    case State::Error: return "ERROR";
    case State::Recording: return "RECORDING";
    case State::Finalizing: return "FINALIZING";
    case State::Stopped:
        switch (bench) {
        case Bench::Calibrating: return "CALIBRATING";
        case Bench::Armed: return "ARMED";
        case Bench::Saved: return "SAVED";
        case Bench::Idle: return "IDLE";
        }
        break;
    default: break;
    }
    return "INITIALIZING";
}

void publishWireless() {
    const auto reference = benchFilter.reference();
    char json[512];
    const int count = snprintf(json, sizeof(json),
        "{\"v\":%u,\"boot\":%" PRIu32 ",\"id\":%" PRIu32
        ",\"result\":\"%s\",\"detail\":\"%s\",\"state\":\"%s\",\"session\":%" PRIu32
        ",\"t_us\":%" PRId64 ",\"start_us\":%" PRId64 ",\"end_us\":%" PRIu64
        ",\"written\":%" PRIu32 ",\"imu\":%u,\"sd\":%d,\"size\":%" PRIu32
        ",\"preview_hz\":%" PRIu32 ",\"as\":%" PRIu32 ",\"gs\":%" PRIu32
        ",\"cal_us\":%" PRId64 ",\"n\":%" PRIu32
        ",\"gravity_g\":[%.4f,%.4f,%.4f],\"gyro_bias_dps\":[%.4f,%.4f,%.4f]}",
        swim_ble::protocol, bootId, replyId, reply, detail, wirelessState(), sessionId,
        esp_timer_get_time(), epochUs, state == State::Stopped && bench == Bench::Saved ? summary.acquiredUntilUs : 0,
        written, imu.identity, cardReady, downloadSize, swim_ble::previewHz,
        mpu6050::accelLsbPerG, mpu6050::gyroLsbPerDpsX10, calibratedUs, reference.samples,
        reference.gravityG.x, reference.gravityG.y, reference.gravityG.z,
        reference.gyroBiasDps.x, reference.gyroBiasDps.y, reference.gyroBiasDps.z);
    if (count > 0 && size_t(count) < sizeof(json)) {
        swim_ble::publish(json);
    }
}

void eventPath(char* path, size_t capacity, uint32_t id) {
    snprintf(path, capacity, "%s/S%06" PRIu32 ".EVT", sessionDir, id);
}

bool writeWirelessEvent(bool ending) {
    char path[48], line[320];
    eventPath(path, sizeof(path), sessionId);
    const int fd = ending ? open(path, O_WRONLY | O_APPEND) :
                            open(path, O_WRONLY | O_CREAT | O_EXCL, 0664);
    if (fd < 0) {
        return false;
    }
    int length;
    if (ending) {
        length = snprintf(line, sizeof(line),
            "{\"event\":\"closed\",\"start_us\":%" PRId64 ",\"end_requested_us\":%" PRId64
            ",\"capture_end_us\":%" PRIu64 ",\"closure\":\"%s\"}\n",
            epochUs, endRequestUs, summary.acquiredUntilUs, closure);
    } else {
        const auto reference = benchFilter.reference();
        length = snprintf(line, sizeof(line),
            "{\"v\":1,\"event\":\"armed_reference\",\"boot\":%" PRIu32 ",\"session\":%" PRIu32
            ",\"cal_us\":%" PRId64 ",\"samples\":%" PRIu32
            ",\"gravity_g\":[%.5f,%.5f,%.5f],\"gyro_bias_dps\":[%.5f,%.5f,%.5f]}\n",
            bootId, sessionId, calibratedUs, reference.samples, reference.gravityG.x, reference.gravityG.y,
            reference.gravityG.z, reference.gyroBiasDps.x, reference.gyroBiasDps.y, reference.gyroBiasDps.z);
    }
    const bool saved = length > 0 && size_t(length) < sizeof(line) &&
                       writeTo(fd, line, length) && fsync(fd) == 0;
    const int result = close(fd);
    return saved && result == 0;
}

void respond(const char* result, const char* note) {
    reply = result;
    detail = note;
    publishWireless();
}

void selectDownload(const swim_ble::Request& request) {
    if (state == State::Recording || state == State::Finalizing || bench == Bench::Calibrating) {
        respond("error", "wait for the current operation to finish");
        return;
    }
    if (!cardReady || request.session == 0 || request.session > 999999) {
        respond("error", "a card and valid session are required");
        return;
    }
    char path[48];
    if (request.action == swim_ble::Action::DownloadBin) {
        sessionPath(path, sizeof(path), request.session);
    } else {
        eventPath(path, sizeof(path), request.session);
    }
    const int fd = open(path, O_RDONLY);
    if (fd < 0) {
        respond("error", "file not found");
        return;
    }
    struct stat info{};
    if (fstat(fd, &info) != 0 || info.st_size <= 0 || uint64_t(info.st_size) > UINT32_MAX ||
            uint64_t(request.offset) >= uint64_t(info.st_size) ||
            lseek(fd, request.offset, SEEK_SET) != off_t(request.offset)) {
        close(fd);
        respond("error", "invalid file size or download offset");
        return;
    }
    uint8_t packet[8 + swim_ble::chunkBytes];
    const size_t want = std::min<size_t>(sizeof(packet) - 8, info.st_size - request.offset);
    const ssize_t got = read(fd, packet + 8, want);
    close(fd);
    if (got != ssize_t(want)) {
        respond("error", "card read failed");
        return;
    }
    const uint32_t crc = ~crcUpdate(UINT32_MAX, packet + 8, want);
    memcpy(packet, &request.offset, 4);
    memcpy(packet + 4, &crc, 4);
    swim_ble::download(packet, 8 + want);
    downloadSize = uint32_t(info.st_size);
    respond("ok", "chunk");
}

void handleWireless(const swim_ble::Request& request) {
    if (request.id == replyId || request.id == 0) {
        return;
    }
    replyId = request.id;
    downloadSize = 0;
    if (request.version != swim_ble::protocol || request.reserved != 0 || request.boot != bootId) {
        respond("error", "wrong protocol or boot ID");
        return;
    }
    using swim_ble::Action;
    switch (request.action) {
    case Action::Calibrate:
        if (state != State::Stopped || !imu.address || !samplerReady) {
            respond("error", "calibration requires an idle IMU");
            return;
        }
        if (bench != Bench::Calibrating) {
            benchFilter.reset();
            bench = Bench::Calibrating;
            calibratedUs = 0;
            calibrationDeadlineUs = esp_timer_get_time() + calibrationTimeoutUs;
        }
        respond("pending", "hold the board flat inverted");
        return;
    case Action::Start:
        if (state == State::Recording) {
            respond("ok", "recording");
        } else if (!cardReady) {
            respond("error", "microSD unavailable; insert the test card with power off");
        } else if (state != State::Stopped || bench != Bench::Armed) {
            respond("error", "calibrate flat inverted before starting");
        } else {
            endRequestUs = 0;
            closure = "";
            startSession();
            if (state == State::Recording) {
                respond("ok", "recording");
            }
        }
        return;
    case Action::End:
        if (state == State::Stopped && bench == Bench::Saved) {
            respond("ok", "saved");
        } else if (state == State::Finalizing) {
            respond("pending", "closing the card file");
        } else if (state == State::Recording) {
            endRequestUs = esp_timer_get_time();
            closure = "end_swim";
            finalizeSession();
            respond("pending", "closing the card file");
        } else {
            respond("error", "no active swim");
        }
        return;
    case Action::DownloadBin:
    case Action::DownloadEvents:
        selectDownload(request);
        return;
    }
    respond("error", "unknown command");
}

void previewWireless(uint64_t stampUs, const mpu6050::Axes& axes) {
    const uint64_t slot = stampUs / previewPeriodUs;
    if (slot != lastPreviewSlot && swim_ble::previewSubscribed()) {
        lastPreviewSlot = slot;
        swim_ble::sample(stampUs, uint16_t(slot), axes);
    }
}

void pollWireless() {
    swim_ble::service();
    swim_ble::Request request{};
    if (swim_ble::take(request)) {
        handleWireless(request);
    }
    const int64_t now = esp_timer_get_time();
    if (bench == Bench::Calibrating && now >= calibrationDeadlineUs) {
        bench = Bench::Idle;
        respond("error", "calibration timed out; hold flat inverted");
    }
    if (state != State::Stopped || !imu.address || now < nextPreviewUs ||
            (bench != Bench::Calibrating && !swim_ble::previewSubscribed())) {
        return;
    }
    nextPreviewUs = (now / previewPeriodUs + 1) * previewPeriodUs;
    mpu6050::Axes axes{};
    const auto result = mpu6050::read(imu.address, axes);
    if (result != mpu6050::ReadResult::Ready) {
        if (result == mpu6050::ReadResult::Error && bench == Bench::Calibrating) {
            bench = Bench::Idle;
            respond("error", "IMU read failed during calibration");
        }
        return;
    }
    previewWireless(now, axes);
    if (bench != Bench::Calibrating) {
        return;
    }
    // The flat CAD top faces the bench, so the sensor's +Z must point down.
    if (axes.az > -0.9f * mpu6050::accelLsbPerG) {
        benchFilter.reset();
        return;
    }
    benchFilter.update(axes, now, uint32_t(now / previewPeriodUs));
    if (benchFilter.tracking()) {
        calibratedUs = now;
        bench = Bench::Armed;
        respond("ok", "calibrated in the inverted pose");
    }
}
#endif

}  // namespace

void setup() {
    pinMode(D7, OUTPUT);
    digitalWrite(D7, HIGH);
    Serial.begin(115200);
    Serial.setTxTimeoutMs(10);
    state = State::Initializing;
#if LOGGER_BLE
    bootId = esp_random();
    if (bootId == 0) {
        bootId = 1;
    }
    if (!swim_ble::begin()) {
        fail("Bluetooth startup failed");
        return;
    }
    publishWireless();
#endif
    imu = mpu6050::initialize(sensorHz, dlpf);
    if (!imu.address) {
        fail("IMU identity, configuration or data-ready check failed");
        return;
    }
    SPI.begin(D2, D3, D10, D7);
    const bool mounted = SD.begin(D7, SPI, sdHz, "/sd", 4, false) && SD.cardType() != CARD_NONE;
#if LOGGER_BLE
    cardReady = mounted;
#else
    if (!mounted) {
        fail("microSD initialization failed");
        return;
    }
#endif
    if (!initializeAcquisition()) {
        fail("sampler initialization failed");
        return;
    }
    state = State::Stopped;
#if LOGGER_BLE
    samplerReady = true;
    publishWireless();
#endif
    if (startOnBoot) {
        startSession();
    } else {
        status();
    }
}

void loop() {
    readCommands();
#if LOGGER_BLE
    pollWireless();
#endif
    if (state == State::Recording &&
        acquisition::durationElapsed(esp_timer_get_time(), epochUs, sessionDurationUs)) {
#if LOGGER_BLE
        endRequestUs = esp_timer_get_time();
        closure = "deadline";
#endif
        finalizeSession();
#if LOGGER_BLE
        respond("pending", "closing at the recording deadline");
#endif
    }
    if (state == State::Recording || state == State::Finalizing) {
        while (batchCount < maxChunkSamples &&
               xQueueReceive(queue, &batch[batchCount], 0) == pdPASS) {
#if LOGGER_BLE
            if (state == State::Recording && uxQueueMessagesWaiting(queue) < maxChunkSamples) {
                const auto& raw = batch[batchCount].raw;
                previewWireless(raw.tUs, {raw.ax, raw.ay, raw.az, raw.gx, raw.gy, raw.gz});
            }
#endif
            ++batchCount;
        }
        const int64_t now = esp_timer_get_time();
        const bool syncDue = now - lastSyncUs >= syncPeriodUs;
        if ((batchCount == maxChunkSamples || now - lastChunkUs >= chunkPeriodUs || syncDue) &&
            !writeBatch()) {
            fail("microSD chunk write failed");
        } else if (syncDue && dirty && !syncFile()) {
            fail("microSD synchronization failed");
        } else if (state == State::Finalizing && sampling.load() == Sampling::Idle &&
                   uxQueueMessagesWaiting(queue) == 0) {
            finishFile();
        }
    }
    delay(1);
}
