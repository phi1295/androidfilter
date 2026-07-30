#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "attitude_estimator.h"
#include "data_logger.h"
#include "device_heading_offset.h"
#include "geo_utils.h"
#include "heading_estimator.h"
#include "kalman_filter.h"
#include "step_detector.h"
#include "stride_calibrator.h"

namespace androidfilter {

// Where the world-frame attitude estimate (used to rotate body-frame
// accelerometer readings into the world frame) comes from.
enum class AttitudeSource {
    // AttitudeEstimator's own DCM complementary filter, fed raw
    // gyroscope + accelerometer + magnetometer. Fully transparent and
    // independently unit-tested, but the magnetometer is used uncalibrated
    // (no hard/soft-iron correction) -- see attitude_estimator.cpp.
    kComplementaryFilter,
    // Android's own sensor fusion, consumed directly via
    // ASENSOR_TYPE_ROTATION_VECTOR. Typically more accurate (proper
    // magnetometer calibration, gyro bias estimation, often tuned
    // per-device by the OEM) at the cost of being a black box. Falls back
    // to kComplementaryFilter automatically if the device has no rotation
    // vector sensor -- see threadMain.
    kPlatformRotationVector,
};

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

    // Whether the Up axis is currently getting barometer-assisted altitude
    // corrections (see baroOffsetMeters_ below), so consumers can tell
    // "GPS-only vertical accuracy" apart from "barometer-refined."
    bool baroActive = false;
};

// Internal state exposed purely for diagnosis. Deliberately separate from
// EngineSnapshot (and from the AIDL PositionUpdate): none of this belongs in
// the cross-process API that other apps consume, but without it, symptoms
// like "it says I'm moving while I'm standing still" are impossible to
// attribute -- the question is whether stationarity was detected at all,
// whether ZUPT then fired, or whether something downstream undid it, and
// from the outside those look identical.
struct EngineDiagnostics {
    // Current rolling variance of |accel| and the threshold it is tested
    // against, so "why isn't it detecting me as stationary" is answerable by
    // reading two numbers rather than by inference.
    double accelVariance = 0.0;
    double stationaryVarianceThreshold = 0.0;
    bool stationary = false;

    // Seconds since ZUPT last fired, or -1 if it never has this session.
    double secondsSinceZupt = -1.0;
    // Seconds since a step was detected, or -1 if none.
    double secondsSinceStep = -1.0;
    // Steps detected this session by our accelerometer step detector.
    int stepCount = 0;
    // Whether the platform's TYPE_STEP_DETECTOR exists on this device, and
    // how many events it produced. Both detectors always run; whichever is
    // producing steps drives PDR, with the platform preferred while both are
    // (see kPlatformStepTrustSeconds). Reported side by side so a session
    // shows at a glance whether the platform sensor is absent, silent, or
    // working -- a distinction that cost several field sessions to make.
    bool platformStepSensorPresent = false;
    int platformStepCount = 0;
    // Speed the most recent GPS fix reported, or -1 if none/absent.
    double lastGpsSpeedMps = -1.0;
    // Whether PDR's velocity correction is currently standing down for GPS.
    bool pdrSuppressed = false;
    // Horizontal accuracy (metres) the most recent GPS fix reported, or -1 if
    // none yet -- regardless of whether that fix was accepted or accurate
    // enough to count as "good". Compare against
    // kMaxHorizontalAccuracyForPdrSuppressionMeters (40m) to tell "GPS is
    // simply never accurate enough on this device/environment" apart from
    // other reasons PDR might not be suppressed.
    double lastGpsAccuracyMeters = -1.0;
    // Seconds since the last fix that was BOTH accepted by the outlier gate
    // AND accurate enough to count as "good" (the condition that actually
    // drives PDR suppression and GPS-authoritative reporting), or -1 if none
    // yet this session. Distinguishes "no good fix recently" from "PDR
    // suppression's own logic is wrong" as the reason PDR shows active.
    double secondsSinceGoodGpsFix = -1.0;
    // Measured accelerometer sample interval, to confirm the IMU is actually
    // delivering at the rate the variance estimator assumes.
    double accelSampleIntervalSeconds = 0.0;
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
// The world-frame attitude estimate can come from either of two sources,
// chosen via `start`'s `attitudeSource` argument -- see AttitudeSource.
//
// GPS fixes arrive from Java (Android has no NDK location API) on whatever
// thread the location callback runs on, and are applied directly under
// `mutex_`, which also guards the state the sensor thread reads/writes each
// IMU sample.
//
// Between GPS fixes, a zero-velocity update bounds drift while the device
// is detected as stationary (see threadMain's ZUPT block in the .cpp), a
// step-based pedestrian-dead-reckoning speed correction bounds drift while
// it's walking/running instead (see threadMain's PDR block, and
// pdr_utils.h) -- aimed along a gait-derived heading rather than the
// filter's own drifting velocity direction (see heading_estimator.h), a
// barometer (where present) refines the Up axis: pressure
// readings give a precise *relative* altitude but drift in absolute terms
// with weather, so they're periodically re-anchored (baroOffsetMeters_)
// against GPS altitude whenever a reasonably accurate fix arrives, GPS
// course-over-ground (when moving with a good fix) similarly re-anchors the
// attitude estimate's yaw, and GPS-implied distance over a large-enough
// walking window recalibrates PDR's step-length scale toward the actual
// user's stride -- see onGpsFix for all three. In complementary-filter
// mode, raw magnetometer readings are also opportunistically
// hard-iron-calibrated (see MagnetometerCalibrator) before they reach
// AttitudeEstimator::correct(), and the gyroscope's own bias is estimated
// from confirmed-stationary windows (see AttitudeEstimator::updateGyroBias).
// KalmanFilter9D's own accelerometer-bias state means every one of the
// corrections above also refines *that* estimate, not just its symptom.
class SensorEngine {
public:
    SensorEngine();
    ~SensorEngine();

    // Starts the sensor thread. `packageName` is required by
    // ASensorManager_getInstanceForPackage. Returns false if the
    // accelerometer, or (when `attitudeSource` is kComplementaryFilter and
    // no rotation vector sensor exists to fall back from) the gyroscope,
    // is unavailable on this device.
    bool start(const std::string& packageName, AttitudeSource attitudeSource = AttitudeSource::kComplementaryFilter);
    void stop();

    // Thread-safe: called from Java's location callback thread. The first
    // fix establishes the local ENU origin all positions are reported
    // relative to, and seeds the filter's initial state/covariance; dead
    // reckoning only begins once that anchor exists. When a barometer
    // reading is available and this fix's vertical accuracy is good enough,
    // this also re-anchors the barometer's altitude offset against it.
    void onGpsFix(double latitudeDeg, double longitudeDeg, double altitudeMeters,
                  float horizontalAccuracyMeters, bool hasSpeed, float speedMetersPerSecond,
                  bool hasBearing, float bearingDeg, float speedAccuracyMetersPerSecond,
                  bool hasVerticalAccuracy, float verticalAccuracyMeters);

    EngineSnapshot snapshot() const;

    // Internal state for diagnosis only -- see EngineDiagnostics.
    EngineDiagnostics diagnostics() const;

    // Stride calibration, exposed so it can outlive the process. Fitting
    // stepLengthScale_ needs GPS-confirmed walking, so re-deriving it from
    // scratch every session means every session re-pays the uncalibrated
    // penalty -- which is the dominant GPS-free error term (a 30%-off stride
    // costs ~100 m over a 4-minute gap, versus ~2 m calibrated). The Kotlin
    // layer persists these and seeds them back in via seedStepLengthCalibration.
    //
    // `calibrated` carries whether the scale was actually fitted rather than
    // left at the population default, since that also decides how much
    // uncertainty PDR advertises.
    void seedStepLengthCalibration(double scale, bool calibrated);
    double stepLengthScale() const;
    bool haveStepLengthCalibration() const;
    // Whether the stride fit is clamped at a limit -- the Weinberg model
    // failing for the current carry rather than a calibration. See
    // StrideCalibrator::scalePinnedAtLimit().
    bool stepLengthScalePinned() const;

    // Starts recording the selected streams (a bitmask of LogStream values)
    // as CSV files in `sessionDirectory`, which is created if needed.
    // Returns false if the directory or files can't be opened, or if no
    // stream was selected. Independent of the filter itself: logging can be
    // started and stopped freely while a session runs, and recording
    // nothing is the default.
    bool startLogging(const std::string& sessionDirectory, uint32_t streamMask);
    void stopLogging();
    bool loggingActive() const;

private:
    void threadMain(std::string packageName, AttitudeSource attitudeSource);

    // Measurement noise for a PDR velocity update asserting `speedMps`.
    // Widens substantially until stepLengthScale_ has been fitted against
    // GPS, since an uncalibrated population-average stride can be wrong by
    // tens of percent and claiming otherwise drags the solution off. Must be
    // called with mutex_ held (it reads haveCalibratedStepLength_).
    Vector3 pdrVelocityStdDev(double speedMps) const;

    std::thread thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stopRequested_{false};

    mutable std::mutex mutex_;
    AttitudeEstimator attitude_;
    KalmanFilter9D kalman_;
    // Gait-derived direction of travel, used to aim PDR's velocity
    // correction. Fed world-frame horizontal acceleration by the sensor
    // thread and re-anchored against GPS course by onGpsFix, so -- like the
    // barometer and step-calibration state -- it lives under mutex_.
    HeadingEstimator headingEstimator_;
    // Learns how this phone is held relative to the direction its owner
    // walks, so the compass-referenced device yaw can be used as a travel
    // heading during a GPS gap. Measured on a logged walk at 11.1 degrees
    // median held-out error against the gait estimator's 25.6 -- see
    // device_heading_offset.h. Fed by onGpsFix, read by the step handler,
    // both under mutex_.
    DeviceHeadingOffset deviceHeadingOffset_;
    GeoOrigin origin_;
    bool haveState_ = false;
    int64_t lastGyroTimestampNs_ = 0;
    int64_t lastAccelTimestampNs_ = 0;

    // Barometer state. Touched from both the sensor thread (each pressure
    // sample updates lastRawPressureAltitudeMeters_) and onGpsFix (each good
    // fix re-anchors baroOffsetMeters_), so -- unlike the ZUPT variance
    // tracking, which stays purely thread-local -- these live under mutex_.
    bool haveBaro_ = false;
    double lastRawPressureAltitudeMeters_ = 0.0;
    bool haveBaroCalibration_ = false;
    double baroOffsetMeters_ = 0.0;

    // GPS-anchored step-length (Weinberg K) calibration. Touched from both
    // the sensor thread (each step adds to accumulatedRawStepLength_) and
    // onGpsFix (each fix may compare accumulated GPS distance to
    // accumulated PDR-implied distance and adjust stepLengthScale_), so
    // these live under mutex_ too.
    // Fits the per-user stride from ordinary walking (see
    // stride_calibrator.h). Fed swing factors by the step handler and GPS
    // fixes by onGpsFix, both under mutex_.
    StrideCalibrator strideCalibrator_;

    // The source of footfalls for PDR and stride calibration. Runs off the
    // accelerometer stream this engine already consumes, replacing the
    // platform's TYPE_STEP_DETECTOR -- see step_detector.h. Lives under
    // mutex_ because diagnostics() reads its count.
    StepDetector stepDetector_;

    // Diagnostic mirrors of state that otherwise lives only as locals on the
    // sensor thread. Written there under mutex_ and read by diagnostics();
    // they exist so the stationary-detection path can be observed from
    // outside the process rather than reasoned about.
    double diagAccelVariance_ = 0.0;
    bool diagStationary_ = false;
    double diagAccelSampleIntervalSeconds_ = 0.0;
    int64_t diagLastZuptNs_ = 0;
    int64_t diagLastStepNs_ = 0;
    int64_t diagNowNs_ = 0;
    // Whether the platform exposes TYPE_STEP_DETECTOR at all, and how many
    // events it has produced. Kept purely to answer "is the platform sensor
    // absent, or present but silent?" -- two very different situations that
    // are indistinguishable from a zero step count alone, and which cost
    // several field sessions to tell apart. Nothing downstream reads these.
    bool diagPlatformStepSensorPresent_ = false;
    int diagPlatformStepCount_ = 0;
    double diagLastGpsSpeedMps_ = -1.0;
    double diagLastGpsAccuracyMeters_ = -1.0;

    // GPS-authoritative reporting. The *internal* filter state is left
    // untouched -- it still fuses normally, and is what feeds the stride
    // calibrator, whose accuracy depends on the fused estimate's ~1-2 m
    // endpoint error rather than a raw fix's ~5 m. What this offset changes
    // is only what gets *reported*: reported = kalman_.position() + offset,
    // with the offset driven toward (fix - filterPosition) on every accepted
    // accurate fix.
    //
    // The result is that while GPS is present the reported position converges
    // onto GPS rather than onto the filter's own opinion of where you are,
    // and when GPS stops the offset simply freezes -- so dead reckoning
    // continues smoothly from the last GPS-anchored position with no jump at
    // the boundary, in either direction.
    Vector3 reportOffset_{};
    bool haveReportOffset_ = false;

    // Reported position (internal estimate plus reportOffset_). Requires
    // mutex_ held.
    Vector3 reportedPosition() const;

    // Timestamp (CLOCK_BOOTTIME, matching sensor event timestamps) of the
    // last GPS position fix that was both accurate and accepted by the
    // outlier gate. PDR defers to GPS while this is recent -- see
    // kPdrSuppressionAfterGpsSeconds.
    int64_t lastGoodGpsFixNs_ = 0;

    // GPS position outlier gating (see onGpsFix). Counts consecutive fixes
    // KalmanFilter9D::updatePosition has rejected as statistically
    // implausible, so a real change too large for the gate (rather than a
    // one-off multipath fix) still eventually gets through instead of being
    // rejected forever -- only touched from onGpsFix, but kept under
    // mutex_ alongside the other GPS-fix bookkeeping for consistency.
    int consecutiveRejectedGpsPositionFixes_ = 0;

    // Offline-analysis recorder. Has its own internal synchronization (see
    // data_logger.h), so it deliberately does NOT rely on mutex_ -- start
    // and stop arrive from the JNI thread while the sensor thread is
    // logging, and blocking the sensor thread on file I/O is exactly what
    // this project exists to avoid.
    DataLogger logger_;

    // Last gait heading PDR actually used, recorded so the filter-state log
    // can report it without calling HeadingEstimator::computeHeading()
    // again -- that call updates the estimator's disambiguation reference,
    // so invoking it merely to observe a value would perturb the thing
    // being measured.
    bool haveLastGaitHeading_ = false;
    double lastGaitHeadingRad_ = 0.0;

    // Throttles filter-state rows to kFilterStateLogInterval rather than
    // emitting one per IMU sample, which would swamp the far more
    // interesting low-rate streams.
    int64_t lastFilterStateLogNs_ = 0;

    // Counts position fixes received since the origin was established
    // (including the one that established it). The origin itself is never
    // gated -- there's no prior state to compare it against -- so if it
    // came from an inaccurate fix (a "cold" first GPS lock, or a stale/
    // network-based last-known-location seed), the very corrections that
    // should fix it would otherwise look like implausible outliers relative
    // to that bad anchor and get rejected by the same gate meant to protect
    // against multipath. See kMinPositionFixesBeforeGating in onGpsFix.
    int positionFixesSinceOrigin_ = 0;
};

} // namespace androidfilter
