#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "attitude_estimator.h"
#include "geo_utils.h"
#include "kalman_filter.h"

namespace androidfilter {

struct EngineSnapshot {
    Vector3 position{};
    Vector3 velocity{};
    double positionUncertaintyMeters = 0.0;
    bool valid = false;

    // The local ENU frame's origin, so external consumers (which only ever
    // see position/velocity in that arbitrary per-session local frame) can
    // recover absolute coordinates if they need them.
    bool originValid = false;
    double originLatitudeDeg = 0.0;
    double originLongitudeDeg = 0.0;
    double originAltitudeMeters = 0.0;
};

// Owns the sensor read loop, attitude estimate, and position Kalman filter.
//
// IMU reads and the filter's predict step run on a single dedicated,
// priority-elevated thread (see realtime_thread.h) using the NDK sensor API
// directly, rather than Android's Java SensorManager -- this keeps every
// sample off the Dalvik/ART VM entirely (no per-sample JNI callback, no GC
// pressure from boxed sensor events), which is the point of doing this in
// native code at all.
//
// GPS fixes arrive from Java (Android has no NDK location API) on whatever
// thread the location callback runs on, and are applied directly under
// `mutex_`, which also guards the state the sensor thread reads/writes each
// IMU sample.
//
// Between GPS fixes, a zero-velocity update bounds drift while the device
// is detected as stationary (see threadMain's ZUPT block in the .cpp).
class SensorEngine {
public:
    SensorEngine();
    ~SensorEngine();

    // Starts the sensor thread. `packageName` is required by
    // ASensorManager_getInstanceForPackage. Returns false if no
    // accelerometer/gyroscope is available on this device.
    bool start(const std::string& packageName);
    void stop();

    // Thread-safe: called from Java's location callback thread. The first
    // fix establishes the local ENU origin all positions are reported
    // relative to, and seeds the filter's initial state/covariance; dead
    // reckoning only begins once that anchor exists.
    void onGpsFix(double latitudeDeg, double longitudeDeg, double altitudeMeters,
                  float horizontalAccuracyMeters, bool hasSpeed, float speedMetersPerSecond,
                  bool hasBearing, float bearingDeg, float speedAccuracyMetersPerSecond);

    EngineSnapshot snapshot() const;

private:
    void threadMain(std::string packageName);

    std::thread thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stopRequested_{false};

    mutable std::mutex mutex_;
    AttitudeEstimator attitude_;
    KalmanFilter6D kalman_;
    GeoOrigin origin_;
    bool haveState_ = false;
    int64_t lastGyroTimestampNs_ = 0;
    int64_t lastAccelTimestampNs_ = 0;
};

} // namespace androidfilter
