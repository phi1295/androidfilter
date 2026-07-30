#pragma once

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>

namespace androidfilter {

// Which data streams a logging session records. Combined as a bitmask, so a
// caller can record only what it wants to analyze -- the IMU streams are by
// far the highest volume (hundreds of rows/second each), while GPS and
// filter state are comparatively tiny, so being able to leave the former off
// during a long session matters for file size.
//
// Values are part of the JNI contract with NativeEngine.LogStream on the
// Kotlin side; keep the two in sync.
enum LogStream : uint32_t {
    kLogAccelerometer  = 1u << 0,
    kLogGyroscope      = 1u << 1,
    kLogMagnetometer   = 1u << 2,
    kLogRotationVector = 1u << 3,
    kLogPressure       = 1u << 4,
    kLogStepDetector   = 1u << 5,
    kLogGpsFix         = 1u << 6,
    kLogFilterState    = 1u << 7,
};

constexpr int kLogStreamCount = 8;

// One row of fused filter output. Grouped into a struct rather than passed
// as a dozen positional arguments, which would be easy to transpose at the
// call site and impossible to notice in the resulting CSV.
struct FilterStateRecord {
    int64_t timestampNs = 0;
    double east = 0.0;
    double north = 0.0;
    double up = 0.0;
    double velocityEast = 0.0;
    double velocityNorth = 0.0;
    double velocityUp = 0.0;
    double accelBiasX = 0.0;
    double accelBiasY = 0.0;
    double accelBiasZ = 0.0;
    double positionUncertaintyMeters = 0.0;
    // Absolute coordinates of `east`/`north` (see geo_utils::toGeodetic).
    // Only meaningful once an origin exists; `haveOrigin` says whether it does.
    bool haveOrigin = false;
    double latitudeDeg = 0.0;
    double longitudeDeg = 0.0;
    // Gait-derived travel heading (radians clockwise from north). See
    // heading_estimator.h -- absent until the 180-degree ambiguity resolves.
    bool haveGaitHeading = false;
    double gaitHeadingRad = 0.0;
    // Heading implied by the filter's own velocity vector, for comparison
    // against gaitHeadingRad during post-processing; absent while too slow
    // for a velocity direction to mean anything.
    bool haveVelocityHeading = false;
    double velocityHeadingRad = 0.0;
    // Where the phone's own +Y axis (the top of the screen) points, in
    // radians clockwise from north. Not a travel heading and never used as
    // one -- logged so post-processing can ask whether, for a given carry
    // position, it happens to track the direction of travel. It plainly does
    // not for a phone in a pocket, but for one held out front and watched
    // while walking it is close to the strongest heading signal available,
    // and that cannot be settled by argument.
    double deviceYawRad = 0.0;
    double stepLengthScale = 1.0;
    bool baroActive = false;
    // Whether the accelerometer-variance test currently reports the device
    // as stationary -- i.e. whether ZUPT is eligible to fire. Logged because
    // "stopped but the filter still shows speed" is otherwise impossible to
    // diagnose from the outside: it distinguishes "stationarity was never
    // detected" from "it was detected and ZUPT still didn't hold velocity".
    bool stationary = false;
};

// One GPS fix as handed to the filter, plus what the filter did with it.
struct GpsFixRecord {
    int64_t timestampNs = 0;
    double latitudeDeg = 0.0;
    double longitudeDeg = 0.0;
    double altitudeMeters = 0.0;
    double horizontalAccuracyMeters = 0.0;
    bool hasSpeed = false;
    double speedMps = 0.0;
    bool hasBearing = false;
    double bearingDeg = 0.0;
    double speedAccuracyMps = 0.0;
    bool hasVerticalAccuracy = false;
    double verticalAccuracyMeters = 0.0;
    // Whether the outlier gate accepted this fix into the position update
    // (see SensorEngine::onGpsFix). Logging the rejects alongside the
    // accepts is the whole point: a gate that's too tight or too loose is
    // invisible from the resulting track alone.
    bool acceptedByGate = false;
    // False for the fix that established the session origin, which is
    // applied via reset() rather than a gated update.
    bool wasGateEvaluated = false;
};

// Writes selected sensor/filter streams to CSV files for offline analysis.
//
// Built so that logging never stalls the sensor thread, which is the whole
// premise of this project: producers only format a row and append it to an
// in-memory buffer under a short-lived lock, while a dedicated writer thread
// swaps those buffers out and does the actual file I/O outside the lock. A
// slow or blocking write therefore delays the writer thread, not the IMU
// read loop.
//
// One CSV per stream, in a caller-supplied session directory, so each file
// has a fixed schema with a real header row -- directly loadable by pandas,
// R, or a spreadsheet without reshaping.
class DataLogger {
public:
    DataLogger() = default;
    ~DataLogger();

    DataLogger(const DataLogger&) = delete;
    DataLogger& operator=(const DataLogger&) = delete;

    // Creates `sessionDirectory` (not its parents) if needed and opens one
    // CSV per enabled stream inside it. Returns false if the directory or
    // any file can't be opened, in which case nothing is left running.
    // Calling start() on an already-active logger stops the old session first.
    bool start(const std::string& sessionDirectory, uint32_t streamMask);

    // Flushes everything buffered and closes the session. Safe to call when
    // not active.
    void stop();

    bool active() const { return active_.load(std::memory_order_relaxed); }

    // Cheap, lock-free check callers use to skip formatting work entirely
    // for streams that aren't being recorded.
    bool enabled(LogStream stream) const {
        return active_.load(std::memory_order_relaxed) &&
               (streamMask_.load(std::memory_order_relaxed) & static_cast<uint32_t>(stream)) != 0;
    }

    // Raw three-axis sensor sample (accelerometer, gyroscope, magnetometer).
    void logVector3(LogStream stream, int64_t timestampNs, double x, double y, double z);
    // Platform rotation vector, as the (x, y, z, w) quaternion it reports.
    void logRotationVector(int64_t timestampNs, double x, double y, double z, double w);
    // Single-value sample (barometric pressure, hPa).
    void logScalar(LogStream stream, int64_t timestampNs, double value);
    // A detected footfall. `source` distinguishes the accelerometer detector
    // that actually drives PDR ("accel") from the platform's
    // TYPE_STEP_DETECTOR, which is recorded only for comparison
    // ("platform") -- see step_detector.h for why the platform sensor is no
    // longer trusted. Both land in one file so a session shows directly
    // whether the platform sensor fired at all, and how its cadence compares.
    void logStepEvent(int64_t timestampNs, const char* source);
    void logGpsFix(const GpsFixRecord& record);
    void logFilterState(const FilterStateRecord& record);

private:
    struct StreamState {
        std::FILE* file = nullptr;
        std::string buffer;
    };

    void writerLoop();
    // Swaps every stream's buffer out and writes it, outside bufferMutex_.
    void drainOnce();
    void closeFiles();
    void appendRow(LogStream stream, const char* row, int length);

    std::atomic<bool> active_{false};
    std::atomic<uint32_t> streamMask_{0};

    std::mutex bufferMutex_;
    StreamState streams_[kLogStreamCount];

    std::thread writerThread_;
    std::atomic<bool> stopRequested_{false};
};

// Maps a stream to its CSV file name and header row. Exposed for tests.
const char* logStreamFileName(LogStream stream);
const char* logStreamHeader(LogStream stream);

} // namespace androidfilter
