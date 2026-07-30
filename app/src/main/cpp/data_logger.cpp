#include "data_logger.h"

#include <sys/stat.h>

#include <chrono>
#include <cstring>

namespace androidfilter {

namespace {

// How often the writer thread swaps buffers and writes them out. Long
// enough that a full IMU session batches into few, large writes; short
// enough that a crash or a yanked USB cable loses only a fraction of a
// second of data.
constexpr int kFlushIntervalMs = 250;

// Formatting scratch size. The widest row (filter state) is well under this,
// and it lives on the stack of whichever thread is logging.
constexpr int kRowBufferSize = 512;

// Per-stream buffer size at which the producer reserves more, chosen so a
// quarter-second of full-rate IMU data appends without reallocating.
constexpr std::size_t kBufferReserveBytes = 64 * 1024;

int streamIndex(LogStream stream) {
    switch (stream) {
        case kLogAccelerometer:  return 0;
        case kLogGyroscope:      return 1;
        case kLogMagnetometer:   return 2;
        case kLogRotationVector: return 3;
        case kLogPressure:       return 4;
        case kLogStepDetector:   return 5;
        case kLogGpsFix:         return 6;
        case kLogFilterState:    return 7;
    }
    return -1;
}

LogStream streamAtIndex(int index) {
    return static_cast<LogStream>(1u << index);
}

// Renders an optional double: the value when present, otherwise an empty
// field. Empty (rather than 0, or a sentinel like -1) so that pandas and
// friends read it as NaN instead of silently averaging a fake value in.
int appendOptional(char* out, int capacity, bool present, double value) {
    if (!present) return std::snprintf(out, static_cast<std::size_t>(capacity), ",");
    return std::snprintf(out, static_cast<std::size_t>(capacity), ",%.9g", value);
}

} // namespace

const char* logStreamFileName(LogStream stream) {
    switch (stream) {
        case kLogAccelerometer:  return "accelerometer.csv";
        case kLogGyroscope:      return "gyroscope.csv";
        case kLogMagnetometer:   return "magnetometer.csv";
        case kLogRotationVector: return "rotation_vector.csv";
        case kLogPressure:       return "pressure.csv";
        case kLogStepDetector:   return "step_detector.csv";
        case kLogGpsFix:         return "gps_fix.csv";
        case kLogFilterState:    return "filter_state.csv";
    }
    return nullptr;
}

const char* logStreamHeader(LogStream stream) {
    switch (stream) {
        // timestamp_ns is the sensor's own hardware timestamp (the same
        // clock SensorEngine integrates against), not wall time, so gaps
        // here correspond exactly to gaps the filter saw.
        case kLogAccelerometer:  return "timestamp_ns,ax_mps2,ay_mps2,az_mps2\n";
        case kLogGyroscope:      return "timestamp_ns,gx_rps,gy_rps,gz_rps\n";
        case kLogMagnetometer:   return "timestamp_ns,mx_ut,my_ut,mz_ut\n";
        case kLogRotationVector: return "timestamp_ns,qx,qy,qz,qw\n";
        case kLogPressure:       return "timestamp_ns,pressure_hpa\n";
        case kLogStepDetector:   return "timestamp_ns,source\n";
        case kLogGpsFix:
            return "timestamp_ns,lat_deg,lon_deg,alt_m,horiz_acc_m,speed_mps,bearing_deg,"
                   "speed_acc_mps,vert_acc_m,gate_evaluated,accepted_by_gate\n";
        case kLogFilterState:
            return "timestamp_ns,east_m,north_m,up_m,ve_mps,vn_mps,vu_mps,"
                   "accel_bias_x,accel_bias_y,accel_bias_z,pos_unc_m,"
                   "lat_deg,lon_deg,gait_heading_rad,velocity_heading_rad,"
                   "step_length_scale,baro_active,stationary,device_yaw_rad\n";
    }
    return nullptr;
}

DataLogger::~DataLogger() {
    stop();
}

bool DataLogger::start(const std::string& sessionDirectory, uint32_t streamMask) {
    stop(); // idempotent; also closes any previous session

    if (streamMask == 0) return false;

    // Best-effort create; an existing directory is fine, anything else will
    // surface as a failure to open the files below.
    ::mkdir(sessionDirectory.c_str(), 0775);

    // Open everything into locals first, then publish under the lock in one
    // step -- assigning streams_[i].file directly here would race a producer
    // that is blocked in appendRow() from just before the old session ended.
    std::FILE* opened[kLogStreamCount] = {nullptr};
    for (int i = 0; i < kLogStreamCount; ++i) {
        LogStream stream = streamAtIndex(i);
        if ((streamMask & static_cast<uint32_t>(stream)) == 0) continue;

        std::string path = sessionDirectory;
        if (!path.empty() && path.back() != '/') path.push_back('/');
        path += logStreamFileName(stream);

        std::FILE* file = std::fopen(path.c_str(), "wb");
        if (file == nullptr) {
            // Leave nothing half-open: a partially-started session would
            // silently record some streams and not others.
            for (int j = 0; j < kLogStreamCount; ++j) {
                if (opened[j] != nullptr) std::fclose(opened[j]);
            }
            return false;
        }
        const char* header = logStreamHeader(stream);
        std::fwrite(header, 1, std::strlen(header), file);
        opened[i] = file;
    }

    {
        std::lock_guard<std::mutex> lock(bufferMutex_);
        for (int i = 0; i < kLogStreamCount; ++i) {
            streams_[i].file = opened[i];
            streams_[i].buffer.clear();
            if (opened[i] != nullptr) streams_[i].buffer.reserve(kBufferReserveBytes);
        }
    }

    streamMask_.store(streamMask, std::memory_order_relaxed);
    stopRequested_.store(false, std::memory_order_relaxed);
    // Set active_ last: producers gate on it, and nothing should be accepted
    // until every file is open.
    active_.store(true, std::memory_order_release);

    writerThread_ = std::thread(&DataLogger::writerLoop, this);
    return true;
}

void DataLogger::stop() {
    if (!active_.exchange(false, std::memory_order_acq_rel)) {
        // Not active. A writer thread may still exist if start() failed
        // partway; joining a non-joinable thread is a no-op guard below.
        if (writerThread_.joinable()) {
            stopRequested_.store(true, std::memory_order_relaxed);
            writerThread_.join();
        }
        closeFiles();
        return;
    }

    stopRequested_.store(true, std::memory_order_relaxed);
    if (writerThread_.joinable()) writerThread_.join();

    drainOnce(); // whatever landed between the writer's last pass and now
    closeFiles();
    streamMask_.store(0, std::memory_order_relaxed);
}

void DataLogger::writerLoop() {
    while (!stopRequested_.load(std::memory_order_relaxed)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(kFlushIntervalMs));
        drainOnce();
    }
}

void DataLogger::drainOnce() {
    // Swap each buffer out under the lock, then write outside it, so
    // producers never wait on file I/O.
    std::string pending[kLogStreamCount];
    {
        std::lock_guard<std::mutex> lock(bufferMutex_);
        for (int i = 0; i < kLogStreamCount; ++i) {
            if (streams_[i].file == nullptr || streams_[i].buffer.empty()) continue;
            pending[i].swap(streams_[i].buffer);
            streams_[i].buffer.reserve(kBufferReserveBytes);
        }
    }

    for (int i = 0; i < kLogStreamCount; ++i) {
        if (pending[i].empty()) continue;
        std::FILE* file = streams_[i].file;
        if (file == nullptr) continue;
        std::fwrite(pending[i].data(), 1, pending[i].size(), file);
        std::fflush(file);
    }
}

void DataLogger::closeFiles() {
    std::lock_guard<std::mutex> lock(bufferMutex_);
    for (int i = 0; i < kLogStreamCount; ++i) {
        if (streams_[i].file != nullptr) {
            std::fclose(streams_[i].file);
            streams_[i].file = nullptr;
        }
        streams_[i].buffer.clear();
        streams_[i].buffer.shrink_to_fit();
    }
}

void DataLogger::appendRow(LogStream stream, const char* row, int length) {
    if (length <= 0) return;
    int index = streamIndex(stream);
    if (index < 0) return;

    std::lock_guard<std::mutex> lock(bufferMutex_);
    // Re-check under the lock: stop() may have closed the file between the
    // caller's enabled() check and here.
    if (streams_[index].file == nullptr) return;
    streams_[index].buffer.append(row, static_cast<std::size_t>(length));
}

void DataLogger::logVector3(LogStream stream, int64_t timestampNs, double x, double y, double z) {
    if (!enabled(stream)) return;
    char row[kRowBufferSize];
    int n = std::snprintf(row, sizeof(row), "%lld,%.9g,%.9g,%.9g\n",
                          static_cast<long long>(timestampNs), x, y, z);
    appendRow(stream, row, n);
}

void DataLogger::logRotationVector(int64_t timestampNs, double x, double y, double z, double w) {
    if (!enabled(kLogRotationVector)) return;
    char row[kRowBufferSize];
    int n = std::snprintf(row, sizeof(row), "%lld,%.9g,%.9g,%.9g,%.9g\n",
                          static_cast<long long>(timestampNs), x, y, z, w);
    appendRow(kLogRotationVector, row, n);
}

void DataLogger::logScalar(LogStream stream, int64_t timestampNs, double value) {
    if (!enabled(stream)) return;
    char row[kRowBufferSize];
    int n = std::snprintf(row, sizeof(row), "%lld,%.9g\n",
                          static_cast<long long>(timestampNs), value);
    appendRow(stream, row, n);
}

void DataLogger::logStepEvent(int64_t timestampNs, const char* source) {
    if (!enabled(kLogStepDetector)) return;
    char row[kRowBufferSize];
    int n = std::snprintf(row, sizeof(row), "%lld,%s\n",
                          static_cast<long long>(timestampNs), source);
    appendRow(kLogStepDetector, row, n);
}

void DataLogger::logGpsFix(const GpsFixRecord& r) {
    if (!enabled(kLogGpsFix)) return;
    char row[kRowBufferSize];
    int n = std::snprintf(row, sizeof(row), "%lld,%.9f,%.9f,%.9g,%.9g",
                          static_cast<long long>(r.timestampNs),
                          r.latitudeDeg, r.longitudeDeg, r.altitudeMeters,
                          r.horizontalAccuracyMeters);
    if (n < 0 || n >= static_cast<int>(sizeof(row))) return;
    n += appendOptional(row + n, static_cast<int>(sizeof(row)) - n, r.hasSpeed, r.speedMps);
    n += appendOptional(row + n, static_cast<int>(sizeof(row)) - n, r.hasBearing, r.bearingDeg);
    n += std::snprintf(row + n, sizeof(row) - static_cast<std::size_t>(n), ",%.9g", r.speedAccuracyMps);
    n += appendOptional(row + n, static_cast<int>(sizeof(row)) - n,
                        r.hasVerticalAccuracy, r.verticalAccuracyMeters);
    n += std::snprintf(row + n, sizeof(row) - static_cast<std::size_t>(n), ",%d,%d\n",
                       r.wasGateEvaluated ? 1 : 0, r.acceptedByGate ? 1 : 0);
    appendRow(kLogGpsFix, row, n);
}

void DataLogger::logFilterState(const FilterStateRecord& r) {
    if (!enabled(kLogFilterState)) return;
    char row[kRowBufferSize];
    int n = std::snprintf(row, sizeof(row),
                          "%lld,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g",
                          static_cast<long long>(r.timestampNs),
                          r.east, r.north, r.up,
                          r.velocityEast, r.velocityNorth, r.velocityUp,
                          r.accelBiasX, r.accelBiasY, r.accelBiasZ,
                          r.positionUncertaintyMeters);
    if (n < 0 || n >= static_cast<int>(sizeof(row))) return;
    // Latitude/longitude need fixed-point precision, not %g's significant
    // digits: at 9 significant digits a longitude like -122.3321 keeps only
    // ~5 decimal places, which is metre-scale quantization on the very
    // quantity being analyzed.
    if (r.haveOrigin) {
        n += std::snprintf(row + n, sizeof(row) - static_cast<std::size_t>(n),
                           ",%.9f,%.9f", r.latitudeDeg, r.longitudeDeg);
    } else {
        n += std::snprintf(row + n, sizeof(row) - static_cast<std::size_t>(n), ",,");
    }
    n += appendOptional(row + n, static_cast<int>(sizeof(row)) - n,
                        r.haveGaitHeading, r.gaitHeadingRad);
    n += appendOptional(row + n, static_cast<int>(sizeof(row)) - n,
                        r.haveVelocityHeading, r.velocityHeadingRad);
    n += std::snprintf(row + n, sizeof(row) - static_cast<std::size_t>(n), ",%.9g,%d,%d,%.9g\n",
                       r.stepLengthScale, r.baroActive ? 1 : 0, r.stationary ? 1 : 0,
                       r.deviceYawRad);
    appendRow(kLogFilterState, row, n);
}

} // namespace androidfilter
