#include "sensor_engine.h"

#include <android/log.h>
#include <android/looper.h>
#include <android/sensor.h>

#include <algorithm>
#include <cmath>

#include "realtime_thread.h"

#define LOG_TAG "AndroidFilter"
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, LOG_TAG, __VA_ARGS__)

namespace androidfilter {

namespace {
constexpr double kGravityMetersPerSecondSquared = 9.80665;
constexpr int kSensorQueueIdent = 1;
constexpr int32_t kFallbackSampleIntervalUs = 5000; // 200 Hz, if a sensor reports no min delay
constexpr double kAccelNoiseStdDev = 0.35; // m/s^2, typical phone MEMS accelerometer
constexpr double kAttitudeCorrectionGain = 0.02; // complementary-filter blend per accel/mag sample
constexpr double kMaxPlausibleDtSeconds = 0.5; // guards against a stale/garbage timestamp delta

// Zero-velocity update (ZUPT) tuning. This detects the device being
// stationary -- not a per-footfall stance phase, which is a foot-mounted-IMU
// technique that doesn't apply to a phone in a hand or pocket -- and pulls
// the filter's velocity estimate back toward zero while it holds, which
// bounds drift for the common "stopped at a light / paused" case that would
// otherwise silently accumulate from accelerometer bias during a GPS gap.
constexpr double kVarianceTimeConstantSeconds = 0.3; // smoothing window for the |accel| variance estimate
constexpr double kStationaryVarianceThreshold = 0.35; // (m/s^2)^2; below this, treat the device as quiescent
constexpr double kStationaryMinDurationSeconds = 0.75; // sustained quiescence required before triggering
constexpr double kZuptIntervalSeconds = 0.2; // minimum gap between ZUPT corrections (they're not iid faster than this)
constexpr double kZuptVelocityStdDev = 0.08; // m/s, 1-sigma confidence in the "velocity is zero" pseudo-measurement

int32_t sampleIntervalUs(const ASensor* sensor) {
    int32_t minDelay = ASensor_getMinDelay(sensor);
    return minDelay > 0 ? minDelay : kFallbackSampleIntervalUs;
}
} // namespace

SensorEngine::SensorEngine() = default;

SensorEngine::~SensorEngine() {
    stop();
}

bool SensorEngine::start(const std::string& packageName) {
    if (running_.exchange(true)) return true; // already running

    stopRequested_ = false;
    thread_ = std::thread([this, packageName] { threadMain(packageName); });
    return true;
}

void SensorEngine::stop() {
    stopRequested_ = true;
    if (thread_.joinable()) thread_.join();
    running_ = false;
}

void SensorEngine::onGpsFix(double latitudeDeg, double longitudeDeg, double altitudeMeters,
                             float horizontalAccuracyMeters, bool hasSpeed, float speedMetersPerSecond,
                             bool hasBearing, float bearingDeg, float speedAccuracyMetersPerSecond) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!origin_.valid) {
        origin_ = GeoOrigin{latitudeDeg, longitudeDeg, altitudeMeters, true};
    }
    LocalPosition local = toLocalEnu(origin_, latitudeDeg, longitudeDeg, altitudeMeters);
    Vector3 position{local.east, local.north, local.up};

    // Android's Location.getAccuracy() is (roughly) a 68% confidence radius;
    // treat it as the East/North 1-sigma and give altitude a looser bound
    // since GPS vertical accuracy is typically 2-3x worse than horizontal.
    double horiz = std::max(1.0, static_cast<double>(horizontalAccuracyMeters));
    Vector3 positionStdDev{horiz, horiz, horiz * 2.5};

    if (!haveState_) {
        Vector6 initialState{position[0], position[1], position[2], 0.0, 0.0, 0.0};
        Matrix6 initialCovariance{};
        for (int i = 0; i < 3; ++i) initialCovariance[i][i] = positionStdDev[i] * positionStdDev[i];
        for (int i = 3; i < 6; ++i) initialCovariance[i][i] = 25.0; // 5 m/s 1-sigma, unknown initial velocity
        kalman_.reset(initialState, initialCovariance);
        haveState_ = true;
    } else {
        kalman_.updatePosition(position, positionStdDev);
    }

    if (hasSpeed && hasBearing) {
        double bearingRad = bearingDeg * M_PI / 180.0;
        // Android bearing is degrees clockwise from true north -> ENU velocity.
        Vector3 velocity{
            speedMetersPerSecond * std::sin(bearingRad),
            speedMetersPerSecond * std::cos(bearingRad),
            0.0
        };
        double speedStd = std::max(0.3, static_cast<double>(speedAccuracyMetersPerSecond));
        Vector3 velocityStdDev{speedStd, speedStd, speedStd * 4.0}; // no vertical speed signal from GPS bearing/speed
        kalman_.updateVelocity(velocity, velocityStdDev);
    }
}

EngineSnapshot SensorEngine::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    EngineSnapshot snap;
    snap.valid = haveState_;
    snap.originValid = origin_.valid;
    snap.originLatitudeDeg = origin_.latitudeDeg;
    snap.originLongitudeDeg = origin_.longitudeDeg;
    snap.originAltitudeMeters = origin_.altitudeMeters;
    if (!haveState_) return snap;
    snap.position = kalman_.position();
    snap.velocity = kalman_.velocity();
    const Matrix6& p = kalman_.covariance();
    snap.positionUncertaintyMeters = std::sqrt(std::max(0.0, p[0][0] + p[1][1] + p[2][2]));
    return snap;
}

void SensorEngine::threadMain(std::string packageName) {
    elevateCurrentThreadPriority();

    ASensorManager* manager = ASensorManager_getInstanceForPackage(packageName.c_str());
    if (!manager) {
        LOGW("Failed to get ASensorManager");
        running_ = false;
        return;
    }

    const ASensor* accel = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_ACCELEROMETER);
    const ASensor* gyro = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_GYROSCOPE);
    const ASensor* mag = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_MAGNETIC_FIELD);
    // Optional: used only to corroborate stationary detection for the ZUPT
    // below (suppress it if a step landed a moment ago even if variance
    // briefly dipped mid-stride). Not every device exposes this sensor.
    const ASensor* stepDetector = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_STEP_DETECTOR);

    if (!accel || !gyro) {
        LOGW("Missing accelerometer or gyroscope; dead reckoning requires both");
        running_ = false;
        return;
    }

    ALooper* looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
    ASensorEventQueue* queue = ASensorManager_createEventQueue(
        manager, looper, kSensorQueueIdent, nullptr, nullptr);

    // Request the fastest rate the device supports; HIGH_SAMPLING_RATE_SENSORS
    // in the manifest is what allows going past the default 200Hz cap on API 31+.
    ASensorEventQueue_enableSensor(queue, accel);
    ASensorEventQueue_setEventRate(queue, accel, sampleIntervalUs(accel));
    ASensorEventQueue_enableSensor(queue, gyro);
    ASensorEventQueue_setEventRate(queue, gyro, sampleIntervalUs(gyro));
    if (mag) {
        ASensorEventQueue_enableSensor(queue, mag);
        ASensorEventQueue_setEventRate(queue, mag, sampleIntervalUs(mag));
    }
    if (stepDetector) {
        ASensorEventQueue_enableSensor(queue, stepDetector);
        ASensorEventQueue_setEventRate(queue, stepDetector, sampleIntervalUs(stepDetector));
    }

    Vector3 latestMag{1.0, 0.0, 0.0};
    bool haveMag = false;

    // ZUPT state: purely internal to this thread's algorithm, never touched
    // from onGpsFix/snapshot(), so it doesn't need to live behind mutex_.
    double accelMagnitudeMean = kGravityMetersPerSecondSquared;
    double accelMagnitudeMeanSq = kGravityMetersPerSecondSquared * kGravityMetersPerSecondSquared;
    int64_t lastVarianceTimestampNs = 0;
    int64_t belowVarianceThresholdSinceNs = 0;
    int64_t lastStepTimestampNs = 0;
    int64_t lastZuptTimestampNs = 0;

    while (!stopRequested_.load()) {
        int ident = ALooper_pollOnce(1000 /* ms */, nullptr, nullptr, nullptr);
        if (ident < 0) continue; // timeout or transient error; loop back and check stopRequested_

        ASensorEvent event;
        while (ASensorEventQueue_getEvents(queue, &event, 1) > 0) {
            std::lock_guard<std::mutex> lock(mutex_);
            switch (event.type) {
                case ASENSOR_TYPE_GYROSCOPE: {
                    Vector3 gyroReading{event.vector.x, event.vector.y, event.vector.z};
                    double dt = lastGyroTimestampNs_ == 0
                        ? 0.0
                        : static_cast<double>(event.timestamp - lastGyroTimestampNs_) / 1e9;
                    lastGyroTimestampNs_ = event.timestamp;
                    if (dt > 0.0 && dt < kMaxPlausibleDtSeconds) {
                        attitude_.predict(gyroReading, dt);
                    }
                    break;
                }
                case ASENSOR_TYPE_MAGNETIC_FIELD: {
                    latestMag = {event.vector.x, event.vector.y, event.vector.z};
                    haveMag = true;
                    break;
                }
                case ASENSOR_TYPE_STEP_DETECTOR: {
                    lastStepTimestampNs = event.timestamp;
                    break;
                }
                case ASENSOR_TYPE_ACCELEROMETER: {
                    Vector3 accelReading{event.vector.x, event.vector.y, event.vector.z};
                    if (haveMag) {
                        attitude_.correct(accelReading, latestMag, kAttitudeCorrectionGain);
                    }
                    if (haveState_) {
                        Vector3 worldAccel = attitude_.rotateToWorld(accelReading);
                        worldAccel[2] -= kGravityMetersPerSecondSquared;

                        double dt = lastAccelTimestampNs_ == 0
                            ? 0.0
                            : static_cast<double>(event.timestamp - lastAccelTimestampNs_) / 1e9;
                        lastAccelTimestampNs_ = event.timestamp;
                        if (dt > 0.0 && dt < kMaxPlausibleDtSeconds) {
                            kalman_.predict(worldAccel, dt, kAccelNoiseStdDev);
                        }

                        // Update the rolling |accel| variance estimate and, if it's
                        // stayed low long enough with no recent step, apply a
                        // zero-velocity pseudo-measurement.
                        double magnitude = norm(accelReading);
                        double varianceDt = lastVarianceTimestampNs == 0
                            ? 0.0
                            : static_cast<double>(event.timestamp - lastVarianceTimestampNs) / 1e9;
                        lastVarianceTimestampNs = event.timestamp;
                        if (varianceDt > 0.0 && varianceDt < kMaxPlausibleDtSeconds) {
                            double alpha = 1.0 - std::exp(-varianceDt / kVarianceTimeConstantSeconds);
                            accelMagnitudeMean += alpha * (magnitude - accelMagnitudeMean);
                            accelMagnitudeMeanSq += alpha * (magnitude * magnitude - accelMagnitudeMeanSq);
                        }
                        double variance = std::max(0.0, accelMagnitudeMeanSq - accelMagnitudeMean * accelMagnitudeMean);

                        if (variance < kStationaryVarianceThreshold) {
                            if (belowVarianceThresholdSinceNs == 0) belowVarianceThresholdSinceNs = event.timestamp;
                        } else {
                            belowVarianceThresholdSinceNs = 0;
                        }

                        bool quiescentLongEnough = belowVarianceThresholdSinceNs != 0 &&
                            static_cast<double>(event.timestamp - belowVarianceThresholdSinceNs) / 1e9 >=
                                kStationaryMinDurationSeconds;
                        bool recentStep = lastStepTimestampNs != 0 &&
                            static_cast<double>(event.timestamp - lastStepTimestampNs) / 1e9 <
                                kStationaryMinDurationSeconds;
                        bool zuptDue = lastZuptTimestampNs == 0 ||
                            static_cast<double>(event.timestamp - lastZuptTimestampNs) / 1e9 >= kZuptIntervalSeconds;

                        if (quiescentLongEnough && !recentStep && zuptDue) {
                            kalman_.updateVelocity(
                                {0.0, 0.0, 0.0},
                                {kZuptVelocityStdDev, kZuptVelocityStdDev, kZuptVelocityStdDev});
                            lastZuptTimestampNs = event.timestamp;
                        }
                    }
                    break;
                }
                default:
                    break;
            }
        }
    }

    ASensorManager_destroyEventQueue(manager, queue);
    running_ = false;
}

} // namespace androidfilter
