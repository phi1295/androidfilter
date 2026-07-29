#include "sensor_engine.h"

#include <android/log.h>
#include <android/looper.h>
#include <android/sensor.h>

#include <algorithm>
#include <cmath>
#include <ctime>

#include "magnetometer_calibrator.h"
#include "pdr_utils.h"
#include "realtime_thread.h"

#define LOG_TAG "AndroidFilter"
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, LOG_TAG, __VA_ARGS__)

namespace androidfilter {

namespace {
constexpr double kGravityMetersPerSecondSquared = 9.80665;
constexpr int kSensorQueueIdent = 1;
constexpr int32_t kFallbackSampleIntervalUs = 5000; // 200 Hz, if a sensor reports no min delay
// Remaining accelerometer noise density *after* bias removal (KalmanFilter9D
// separately estimates and subtracts the persistent bias itself -- see
// below -- so this is pure sensor noise, not the old 6-state filter's
// combined noise+bias figure).
constexpr double kAccelNoiseStdDev = 0.08; // m/s^2
constexpr double kAttitudeCorrectionGain = 0.02; // complementary-filter blend per accel/mag sample
constexpr double kMaxPlausibleDtSeconds = 0.5; // guards against a stale/garbage timestamp delta

// Gyroscope bias estimation (ZARU: zero-angular-rate update). Same idea as
// the accelerometer bias above, applied to the gyroscope: while the device
// is confirmed stationary (reusing the same quiescence signal ZUPT uses),
// true angular velocity is known to be zero, so any nonzero gyro reading in
// that window is bias. Blended slowly (small gain, like the accel/mag
// correction) rather than snapped, since a single sample is noisy.
constexpr double kGyroBiasCorrectionGain = 0.01; // per stationary gyro sample

// Accelerometer bias (state-augmented Kalman filter). Unlike ZUPT/PDR/GPS,
// which each correct a *symptom* of accelerometer bias after the fact,
// KalmanFilter9D tracks the bias itself as part of the jointly estimated
// state, in the sensor's own body frame (see kalman_filter.h for why body,
// not world, frame). Every correction above therefore also refines this
// estimate, and the refined estimate keeps improving *future* predictions
// even during a GPS gap, rather than each correction re-fighting the same
// unmodeled bias from scratch.
constexpr double kAccelBiasRandomWalkStdDev = 0.001; // m/s^2 per sqrt(second); bias is allowed to slowly wander
constexpr double kInitialAccelBiasStdDev = 0.1; // m/s^2, 1-sigma; a plausible upper bound with zero prior information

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

// Barometer tuning. Pressure-derived altitude is precise short-term (a
// decent MEMS barometer resolves sub-meter changes) but its absolute value
// drifts with weather, so it's only usable once anchored against a GPS
// altitude fix, and only re-anchored when that fix's vertical accuracy is
// good enough to be worth trusting over the previous anchor.
constexpr double kBaroAltitudeStdDev = 0.5; // m, 1-sigma confidence in a barometer-derived altitude update
constexpr double kMaxVerticalAccuracyForBaroCalibrationMeters = 15.0;

// Dropped-sensor-event detection. The NDK gives no direct drop counter, so
// this is the best available signal: with the queue fully drained each poll
// wake (see the loop below), consecutive samples of the same sensor should
// land close to the interval requested via ASensorEventQueue_setEventRate.
// A much larger gap between two *hardware* timestamps means samples went
// missing between the sensor and us -- a processing delay alone wouldn't
// show up here, since a delayed-but-not-dropped batch still gets drained
// with its original, closely-spaced timestamps intact.
constexpr double kSuspectedDropGapMultiplier = 3.0; // gap this many times the nominal interval looks like a drop
constexpr double kGapWarningCooldownSeconds = 1.0; // avoid log-spamming logcat under sustained scheduling pressure

// Step-based pedestrian dead reckoning (PDR). Unaided double-integration of
// accelerometer readings has *unbounded* position/speed error while
// walking -- nothing but GPS corrects it. Step-based PDR instead estimates
// walking speed from step cadence and the Weinberg step-length model (see
// pdr_utils.h), which grows roughly linearly with distance walked instead
// of quadratically with time -- much better for a long GPS gap.
//
// PDR supplies the *magnitude* of horizontal velocity. The direction it's
// applied along comes from HeadingEstimator (see heading_estimator.h): a
// gait-derived travel heading, independent of both the drifting velocity
// vector and the device's own orientation. That independence is the whole
// point -- an earlier version rescaled the filter's existing velocity in
// place, preserving its direction, which meant every step reasserted
// whatever heading error had already accumulated. Along that path the
// correction is skipped while horizontal speed is too low for its direction
// to mean anything (see kPdrMinDirectionSpeedMps), so it can only refine an
// already-moving estimate; the gait-heading path has no such restriction.
constexpr double kWeinbergStepLengthConstant = 0.5; // meters; population-average default, not per-user calibrated
constexpr double kMinStepIntervalSeconds = 0.2; // ~3Hz cap; faster looks like a spurious double-trigger
constexpr double kMaxStepIntervalSeconds = 2.0; // slower looks like a fresh walking bout, not one stride
constexpr double kPdrMinDirectionSpeedMps = 0.2; // below this, current velocity direction is too noisy to trust
constexpr double kPdrSpeedRelativeStdDev = 0.20; // 20% of implied speed, 1-sigma -- uncalibrated step-length model
constexpr double kPdrSpeedMinStdDev = 0.2; // m/s, floor for slow/short steps

// Ceiling on how much a single PDR step may *rescale* the current velocity
// (impliedSpeed / horizontalSpeed). Without this the ratio is unbounded:
// a filter velocity that has sagged to just over kPdrMinDirectionSpeedMps
// (0.2 m/s, common mid-GPS-gap) against a perfectly ordinary ~1.4 m/s
// walking step gives a ~7x rescale. That takes the *direction* of a
// near-stationary velocity estimate -- which at that magnitude is
// essentially numerical noise, not a real bearing -- amplifies it to full
// walking speed, and injects it as a tight measurement that predict() then
// integrates every subsequent sample. The result is a large positional
// excursion in an arbitrary direction: a jump, not drift.
//
// Note kMaxPlausiblePdrSpeedMps does NOT catch this case; the implied speed
// is entirely plausible, it's the ratio against a collapsed estimate that
// explodes. Clamping the rescale instead lets a genuinely-too-slow estimate
// still converge upward, just over several steps rather than one violent
// correction -- and a few steps at ~2 Hz is well under a second.
constexpr double kMaxPdrVelocityRescaleFactor = 2.0;

// Hard plausibility ceiling on PDR-implied speed (stepLength / stepDt),
// independent of pdr_utils.cpp's own step-*length* clamp (0.2-2.0m): that
// clamp alone doesn't bound speed, since a 2.0m clamped step length divided
// by the minimum accepted interval (kMinStepIntervalSeconds, 0.2s) still
// implies 10 m/s. A single spurious/double-triggered step detection, or a
// momentarily corrupted vertical-accel swing window (e.g. right at a
// stationary-to-moving transition), can hit that combination even though
// no real pedestrian pace does. Because PDR is deliberately ungated (see
// updateVelocity's `gate` parameter -- it exists to correct an
// already-diverged estimate, so gating it would defeat its purpose), an
// implausible implied speed would otherwise be applied unconditionally,
// rescaling velocity to a wildly wrong value that predict() then
// integrates every subsequent sample -- visible as the position jumping,
// same symptom as an ungated GPS outlier but without GPS involved at all.
constexpr double kMaxPlausiblePdrSpeedMps = 4.0; // ~14.4 km/h, a brisk run

// PDR is suppressed while recent, accurate GPS position fixes are arriving.
// PDR exists to bound drift *through a gap*, not to compete with a working
// fix -- and when it is wrong it is far worse than useless. Measured against
// this filter with GPS at 1 Hz / 5 m accuracy and PDR at 2 Hz: a perfectly
// calibrated PDR improves RMS position error from 1.0 m to 0.5 m, but a 15%
// stride error degrades it to 6 m, a 30% stride error to 15 m, and a
// 30-degree gait-heading error to over 100 m. GPS speed/bearing updates do
// not rescue it. Since PDR's own correctness is exactly what cannot be
// verified in the moment, deferring to GPS whenever GPS is healthy is the
// favourable trade; the step is still accumulated for stride calibration.
constexpr double kPdrSuppressionAfterGpsSeconds = 5.0;
constexpr double kMaxHorizontalAccuracyForPdrSuppressionMeters = 15.0;

// Relative speed uncertainty to claim before GPS-anchored stride calibration
// has actually fitted stepLengthScale_ to this user. kWeinbergStepLengthConstant
// is a population average and individual stride departs from it by tens of
// percent, so the calibrated figure (kPdrSpeedRelativeStdDev) is badly
// overconfident until that fit has happened -- and an overconfident wrong
// velocity is precisely what drags the solution off.
constexpr double kPdrSpeedRelativeStdDevUncalibrated = 0.45;

// GPS-bearing yaw recalibration. Analogous to the barometer's
// baroOffsetMeters_ re-anchoring: the attitude estimate's yaw is otherwise
// only ever corrected by the magnetometer (or platform fusion), which can
// carry a persistent bias from local interference *and* has no way to know
// about any fixed misalignment between the device's own orientation and
// the direction the person is actually moving (phone in a pocket at an
// angle, etc.). GPS course-over-ground sidesteps both problems: it's a
// magnetometer-free, misalignment-free measurement of the *actual*
// direction of travel, available whenever moving with a good fix. Compare
// it to the Kalman filter's own (attitude-driven) dead-reckoned heading and
// nudge the attitude estimate's yaw toward it -- see
// AttitudeEstimator::rotateYaw.
constexpr double kMinGpsSpeedForHeadingCorrectionMps = 1.0; // below this, GPS course-over-ground is typically noisy
constexpr double kGpsHeadingCorrectionGain = 0.3; // fraction of the discrepancy corrected per fix, not a full snap

// GPS-anchored PDR step-length calibration. kWeinbergStepLengthConstant is
// a population-average default; this scales it toward the actual user's
// stride by comparing GPS-implied horizontal distance to PDR-implied
// distance (using the swing factor accumulated since the last checkpoint,
// unscaled -- see weinbergSwingFactor) over a large-enough walking window.
// Requires both enough GPS-confirmed distance and enough accumulated steps
// before trusting the comparison, since a short window is dominated by GPS
// noise; only resets the checkpoint after actually calibrating, so a
// too-small window just keeps accumulating instead of restarting.
//
// The window must also be reasonably STRAIGHT. The GPS side of the ratio is a
// straight-line displacement from the checkpoint, while the PDR side is an
// accumulated path length, so any turning within the window makes the two
// incommensurable and biases the fitted stride *downwards* -- walking an
// L-shape (50 m north then 50 m east) covers 100 m of path but only 71 m of
// displacement, which would shrink the stride estimate by 29%. Total absolute
// heading change over the window is accumulated from GPS course-over-ground
// and the window is abandoned once it exceeds kMaxCalibrationWindowTurnRad,
// rather than quietly calibrating on a ratio that means nothing.
//
// The distance floor is also generous relative to GPS noise: over a 50 m
// baseline two fixes accurate to ~5 m give roughly a 14% distance error,
// which the calibration gain then smooths across windows. A 20 m window
// would be nearer 35% -- enough noise to make the "calibrated" scale wander
// as much as the population default it replaces.
constexpr double kMinCalibrationWindowDistanceMeters = 50.0;
constexpr double kMinCalibrationWindowStepSum = 15.0; // accumulated (unscaled) swing factor, not a step count
constexpr double kMaxHorizontalAccuracyForStepCalibrationMeters = 15.0;
constexpr double kMaxCalibrationWindowTurnRad = 0.6; // ~35 degrees of total turning
constexpr double kStepLengthCalibrationGain = 0.3; // per qualifying window, not a full snap
constexpr double kMinStepLengthScale = 0.5;
constexpr double kMaxStepLengthScale = 2.0;
// Consecutive successful windows before the scale is treated as genuinely
// fitted (and PDR is allowed to advertise its tighter uncertainty). One
// window can be a fluke of GPS noise; agreement across several is evidence.
constexpr int kCalibrationWindowsForConfidence = 2;

// GPS position outlier gating. KalmanFilter9D::updatePosition rejects a fix
// whose Mahalanobis distance from the current estimate is implausibly large
// given the filter's own uncertainty plus the fix's claimed accuracy --
// catches GPS multipath/urban-canyon error, which routinely reports a
// deceptively tight accuracy while actually being tens of meters off, and
// would otherwise make the estimated position visibly "teleport" to it.
// After this many *consecutive* rejections, force the next fix through
// regardless: a real, large change (the filter having genuinely diverged,
// e.g. from a bug or an extended GPS gap) shouldn't be rejected forever just
// because each individual fix looks implausible relative to a stale
// estimate -- three in a row (at GPS's typical ~1 Hz) is a strong enough
// signal that this isn't just one bad reflection.
constexpr int kMaxConsecutiveRejectedGpsPositionFixes = 3;

// The origin-establishing fix itself is never gated (there's no prior state
// to compare it against), so if *it* was inaccurate -- a "cold" first GPS
// lock, or a stale/network-based last-known-location seed -- the fixes that
// should correct it would otherwise look like implausible outliers relative
// to that bad anchor and get caught by the same gate meant to protect
// against multipath, rather than being the thing that fixes it. Skip gating
// entirely for this many fixes right after the origin is established
// (including the one that established it) so the estimate gets a real
// chance to settle onto actual GPS data first; outlier protection only
// takes over once there's been a bit of genuine convergence to protect.
constexpr int kMinPositionFixesBeforeGating = 3;

// How often filter-state rows are written while logging. One row per IMU
// sample would bury the low-rate streams that actually explain behaviour
// (GPS fixes, steps) under hundreds of near-identical rows per second; 20 Hz
// still resolves any jump worth investigating.
constexpr double kFilterStateLogIntervalSeconds = 0.05;

// Reads the same clock Android stamps sensor events with (CLOCK_BOOTTIME,
// which is also what SystemClock.elapsedRealtimeNanos() reports), so GPS
// rows -- whose callbacks carry no sensor timestamp of their own -- land on
// the same timeline as the IMU rows and the files can be joined on time.
int64_t monotonicNowNs() {
    struct timespec ts;
#if defined(CLOCK_BOOTTIME)
    clock_gettime(CLOCK_BOOTTIME, &ts);
#else
    clock_gettime(CLOCK_MONOTONIC, &ts);
#endif
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + static_cast<int64_t>(ts.tv_nsec);
}

int32_t sampleIntervalUs(const ASensor* sensor) {
    int32_t minDelay = ASensor_getMinDelay(sensor);
    return minDelay > 0 ? minDelay : kFallbackSampleIntervalUs;
}

// Logs (rate-limited) when an inter-sample gap suggests dropped events, or
// when it's large enough to trip kMaxPlausibleDtSeconds and get skipped
// outright rather than integrated. `lastWarningNs` is shared across sensor
// types on purpose: a systemic scheduling problem tends to show up on more
// than one at once, and one cooldown clock is enough to keep logging sane.
void warnIfGapSuggestsDroppedEvents(const char* sensorName, double dtSeconds, double nominalIntervalSeconds,
                                     int64_t nowNs, int64_t& lastWarningNs) {
    bool tooStaleToIntegrate = dtSeconds >= kMaxPlausibleDtSeconds;
    bool suspicious = !tooStaleToIntegrate && nominalIntervalSeconds > 0.0 &&
        dtSeconds > nominalIntervalSeconds * kSuspectedDropGapMultiplier;
    if (!tooStaleToIntegrate && !suspicious) return;

    if (lastWarningNs != 0 && static_cast<double>(nowNs - lastWarningNs) / 1e9 < kGapWarningCooldownSeconds) return;
    lastWarningNs = nowNs;

    if (tooStaleToIntegrate) {
        LOGW("%s: %.3fs gap exceeds plausible bound (%.3fs); this interval was not integrated into the filter",
             sensorName, dtSeconds, kMaxPlausibleDtSeconds);
    } else {
        LOGW("%s: %.1fms gap vs ~%.1fms requested interval -- likely dropped sensor events upstream",
             sensorName, dtSeconds * 1000.0, nominalIntervalSeconds * 1000.0);
    }
}
} // namespace

SensorEngine::SensorEngine() = default;

SensorEngine::~SensorEngine() {
    stop();
}

bool SensorEngine::start(const std::string& packageName, AttitudeSource attitudeSource) {
    if (running_.exchange(true)) return true; // already running

    stopRequested_ = false;
    thread_ = std::thread([this, packageName, attitudeSource] { threadMain(packageName, attitudeSource); });
    return true;
}

void SensorEngine::stop() {
    stopRequested_ = true;
    if (thread_.joinable()) thread_.join();
    running_ = false;
}

void SensorEngine::onGpsFix(double latitudeDeg, double longitudeDeg, double altitudeMeters,
                             float horizontalAccuracyMeters, bool hasSpeed, float speedMetersPerSecond,
                             bool hasBearing, float bearingDeg, float speedAccuracyMetersPerSecond,
                             bool hasVerticalAccuracy, float verticalAccuracyMeters) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!origin_.valid) {
        origin_ = GeoOrigin{latitudeDeg, longitudeDeg, altitudeMeters, true};
    }
    LocalPosition local = toLocalEnu(origin_, latitudeDeg, longitudeDeg, altitudeMeters);
    Vector3 position{local.east, local.north, local.up};

    // Android's Location.getAccuracy() is (roughly) a 68% confidence radius;
    // treat it as the East/North 1-sigma. Prefer the platform's own vertical
    // accuracy when this fix reports one; otherwise fall back to a rough
    // heuristic, since GPS vertical accuracy is typically 2-3x worse than
    // horizontal.
    double horiz = std::max(1.0, static_cast<double>(horizontalAccuracyMeters));
    double vert = hasVerticalAccuracy ? std::max(1.0, static_cast<double>(verticalAccuracyMeters)) : horiz * 2.5;
    Vector3 positionStdDev{horiz, horiz, vert};

    // Re-anchor the barometer's altitude offset against this fix, if we have
    // a recent pressure reading and this fix's vertical accuracy is good
    // enough to be worth trusting over whatever anchor we had before.
    if (haveBaro_ && vert < kMaxVerticalAccuracyForBaroCalibrationMeters) {
        baroOffsetMeters_ = local.up - lastRawPressureAltitudeMeters_;
        haveBaroCalibration_ = true;
    }

    // GPS-anchored PDR step-length calibration: compare GPS-implied
    // horizontal distance since the last checkpoint to what PDR would have
    // implied over the same window at the current scale, and adjust the
    // scale toward whatever ratio would have made them match. See the
    // kMinCalibrationWindowDistanceMeters comment above for why a window
    // has to qualify before this fires, and why the checkpoint only resets
    // on success.
    // Accumulate how much the direction of travel has turned within the
    // current window, from GPS course-over-ground (only meaningful while
    // actually moving). See kMaxCalibrationWindowTurnRad for why a window
    // that turns much is unusable rather than merely less accurate.
    if (hasBearing && hasSpeed && speedMetersPerSecond >= kMinGpsSpeedForHeadingCorrectionMps) {
        double bearingRadNow = bearingDeg * M_PI / 180.0;
        if (haveCalibrationWindowBearing_) {
            calibrationWindowTotalTurnRad_ +=
                std::fabs(wrapAngleToPi(bearingRadNow - calibrationWindowLastBearingRad_));
        }
        calibrationWindowLastBearingRad_ = bearingRadNow;
        haveCalibrationWindowBearing_ = true;
    }

    // Restarts the calibration window here and now, discarding whatever was
    // accumulated. Used both after a successful fit and when a window turns
    // out to be unusable.
    auto restartCalibrationWindow = [&]() {
        stepCalibrationCheckpointPosition_ = {local.east, local.north, local.up};
        haveStepCalibrationCheckpoint_ = true;
        accumulatedRawStepLength_ = 0.0;
        calibrationWindowTotalTurnRad_ = 0.0;
        haveCalibrationWindowBearing_ = false;
    };

    if (haveStepCalibrationCheckpoint_) {
        double dx = local.east - stepCalibrationCheckpointPosition_[0];
        double dy = local.north - stepCalibrationCheckpointPosition_[1];
        double gpsDistanceMeters = std::sqrt(dx * dx + dy * dy);
        double pdrDistanceAtCurrentScale =
            accumulatedRawStepLength_ * kWeinbergStepLengthConstant * stepLengthScale_;

        if (calibrationWindowTotalTurnRad_ > kMaxCalibrationWindowTurnRad) {
            // Too much turning for a straight-line displacement to stand in
            // for distance walked. Start a fresh window rather than fitting
            // the stride to a ratio that understates it.
            restartCalibrationWindow();
        } else if (horiz < kMaxHorizontalAccuracyForStepCalibrationMeters &&
                   gpsDistanceMeters >= kMinCalibrationWindowDistanceMeters &&
                   accumulatedRawStepLength_ >= kMinCalibrationWindowStepSum &&
                   pdrDistanceAtCurrentScale > 1e-6) {
            double impliedScale = stepLengthScale_ * (gpsDistanceMeters / pdrDistanceAtCurrentScale);
            double blended = stepLengthScale_ + kStepLengthCalibrationGain * (impliedScale - stepLengthScale_);
            stepLengthScale_ = std::clamp(blended, kMinStepLengthScale, kMaxStepLengthScale);

            ++successfulCalibrationWindows_;
            if (successfulCalibrationWindows_ >= kCalibrationWindowsForConfidence) {
                haveCalibratedStepLength_ = true;
            }
            restartCalibrationWindow();
        }
        // Otherwise the window simply hasn't qualified yet -- keep
        // accumulating rather than restarting, so slow walking or sparse
        // fixes still eventually produce a usable window.
    } else {
        restartCalibrationWindow();
    }

    // Recorded for the GPS log below, so post-processing can tell an
    // origin-establishing fix and a gate-rejected fix apart from an ordinary
    // accepted one -- all three look identical in the raw coordinates.
    bool gateEvaluated = false;
    bool gateAccepted = false;

    if (!haveState_) {
        Vector9 initialState{position[0], position[1], position[2], 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        Matrix9 initialCovariance{};
        for (int i = 0; i < 3; ++i) initialCovariance[i][i] = positionStdDev[i] * positionStdDev[i];
        for (int i = 3; i < 6; ++i) initialCovariance[i][i] = 25.0; // 5 m/s 1-sigma, unknown initial velocity
        for (int i = 6; i < 9; ++i) initialCovariance[i][i] = kInitialAccelBiasStdDev * kInitialAccelBiasStdDev;
        kalman_.reset(initialState, initialCovariance);
        haveState_ = true;
        positionFixesSinceOrigin_ = 1; // the origin-establishing fix itself counts
    } else {
        ++positionFixesSinceOrigin_;
        bool warmingUp = positionFixesSinceOrigin_ <= kMinPositionFixesBeforeGating;
        bool forceThrough = warmingUp || consecutiveRejectedGpsPositionFixes_ >= kMaxConsecutiveRejectedGpsPositionFixes;
        bool accepted = kalman_.updatePosition(position, positionStdDev, /*gate=*/!forceThrough);
        gateEvaluated = true;
        gateAccepted = accepted;
        // Only an accurate, accepted fix counts as "GPS is healthy" for the
        // purpose of standing PDR down; a rejected or vague fix isn't
        // information PDR should defer to.
        if (accepted && horiz <= kMaxHorizontalAccuracyForPdrSuppressionMeters) {
            lastGoodGpsFixNs_ = monotonicNowNs();
        }
        if (accepted) {
            consecutiveRejectedGpsPositionFixes_ = 0;
        } else {
            ++consecutiveRejectedGpsPositionFixes_;
            LOGW("GPS fix rejected as a statistical outlier (%.1fm reported accuracy); "
                 "%d consecutive rejection(s)",
                 horiz, consecutiveRejectedGpsPositionFixes_);
        }
    }

    if (hasSpeed && hasBearing) {
        double bearingRad = bearingDeg * M_PI / 180.0;
        // Android bearing is degrees clockwise from true north -> ENU velocity.
        Vector3 velocity{
            speedMetersPerSecond * std::sin(bearingRad),
            speedMetersPerSecond * std::cos(bearingRad),
            0.0
        };

        // Recalibrate the attitude estimate's yaw against GPS
        // course-over-ground *before* this fix's velocity update below,
        // comparing GPS bearing to our own dead-reckoned heading as it
        // stood prior to this fix (using the post-update value would just
        // compare GPS to itself). Both this fix's speed and our own current
        // speed need to be high enough for their respective headings to be
        // meaningful rather than noise.
        if (speedMetersPerSecond >= kMinGpsSpeedForHeadingCorrectionMps) {
            // Anchor the gait heading estimator's 180-degree ambiguity to a
            // real course. PCA recovers the axis of travel but not which way
            // along it, so without this the estimator declines to report a
            // heading at all -- and once anchored, this also corrects an
            // estimate that has since flipped. Same speed gate as the yaw
            // recalibration below, for the same reason: course-over-ground
            // is only meaningful when actually moving.
            headingEstimator_.observeReferenceCourse(bearingRad);

            Vector3 currentVelocity = kalman_.velocity();
            double currentHorizontalSpeed =
                std::sqrt(currentVelocity[0] * currentVelocity[0] + currentVelocity[1] * currentVelocity[1]);
            if (currentHorizontalSpeed >= kPdrMinDirectionSpeedMps) {
                double estimatedHeadingRad = std::atan2(currentVelocity[0], currentVelocity[1]);
                double headingErrorRad = wrapAngleToPi(bearingRad - estimatedHeadingRad);
                attitude_.rotateYaw(kGpsHeadingCorrectionGain * headingErrorRad);
            }
        }

        double speedStd = std::max(0.3, static_cast<double>(speedAccuracyMetersPerSecond));
        Vector3 velocityStdDev{speedStd, speedStd, speedStd * 4.0}; // no vertical speed signal from GPS bearing/speed
        // Not gated (unlike updatePosition above): a bad bearing/speed
        // reading shows up as a brief, smoothly-integrated speed wobble
        // rather than the instantaneous position "teleport" a bad position
        // fix causes, so it doesn't need the same outlier defense.
        kalman_.updateVelocity(velocity, velocityStdDev, /*gate=*/false);
    }

    if (logger_.enabled(kLogGpsFix)) {
        GpsFixRecord record;
        // Location callbacks carry no sensor-clock timestamp, so stamp with
        // the same monotonic clock the IMU streams use; that's what makes
        // the files time-alignable against each other afterwards.
        record.timestampNs = monotonicNowNs();
        record.latitudeDeg = latitudeDeg;
        record.longitudeDeg = longitudeDeg;
        record.altitudeMeters = altitudeMeters;
        record.horizontalAccuracyMeters = horizontalAccuracyMeters;
        record.hasSpeed = hasSpeed;
        record.speedMps = speedMetersPerSecond;
        record.hasBearing = hasBearing;
        record.bearingDeg = bearingDeg;
        record.speedAccuracyMps = speedAccuracyMetersPerSecond;
        record.hasVerticalAccuracy = hasVerticalAccuracy;
        record.verticalAccuracyMeters = verticalAccuracyMeters;
        record.wasGateEvaluated = gateEvaluated;
        record.acceptedByGate = gateAccepted;
        logger_.logGpsFix(record);
    }
}

void SensorEngine::seedStepLengthCalibration(double scale, bool calibrated) {
    std::lock_guard<std::mutex> lock(mutex_);
    stepLengthScale_ = std::clamp(scale, kMinStepLengthScale, kMaxStepLengthScale);
    haveCalibratedStepLength_ = calibrated;
    // A seeded scale counts as already-confident, so a restart mid-walk
    // doesn't drop back to the wide uncalibrated uncertainty while it
    // re-earns windows it has effectively already earned.
    successfulCalibrationWindows_ = calibrated ? kCalibrationWindowsForConfidence : 0;
}

double SensorEngine::stepLengthScale() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stepLengthScale_;
}

bool SensorEngine::haveStepLengthCalibration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return haveCalibratedStepLength_;
}

Vector3 SensorEngine::pdrVelocityStdDev(double speedMps) const {
    double relative = haveCalibratedStepLength_ ? kPdrSpeedRelativeStdDev
                                                : kPdrSpeedRelativeStdDevUncalibrated;
    double speedStd = std::max(kPdrSpeedMinStdDev, speedMps * relative);
    // Vertical is left effectively unconstrained: a step model says nothing
    // about vertical speed, so claiming any knowledge of it would be false.
    return {speedStd, speedStd, 50.0};
}

bool SensorEngine::startLogging(const std::string& sessionDirectory, uint32_t streamMask) {
    return logger_.start(sessionDirectory, streamMask);
}

void SensorEngine::stopLogging() {
    logger_.stop();
}

bool SensorEngine::loggingActive() const {
    return logger_.active();
}

EngineSnapshot SensorEngine::snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    EngineSnapshot snap;
    snap.valid = haveState_;
    snap.originValid = origin_.valid;
    snap.originLatitudeDeg = origin_.latitudeDeg;
    snap.originLongitudeDeg = origin_.longitudeDeg;
    snap.originAltitudeMeters = origin_.altitudeMeters;
    snap.baroActive = haveBaroCalibration_;
    if (!haveState_) return snap;
    snap.position = kalman_.position();
    snap.velocity = kalman_.velocity();
    const Matrix9& p = kalman_.covariance();
    snap.positionUncertaintyMeters = std::sqrt(std::max(0.0, p[0][0] + p[1][1] + p[2][2]));
    return snap;
}

void SensorEngine::threadMain(std::string packageName, AttitudeSource attitudeSource) {
    elevateCurrentThreadPriority();

    ASensorManager* manager = ASensorManager_getInstanceForPackage(packageName.c_str());
    if (!manager) {
        LOGW("Failed to get ASensorManager");
        running_ = false;
        return;
    }

    const ASensor* accel = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_ACCELEROMETER);
    if (!accel) {
        LOGW("Missing accelerometer; dead reckoning requires it regardless of attitude source");
        running_ = false;
        return;
    }

    const ASensor* gyro = nullptr;
    const ASensor* mag = nullptr;
    const ASensor* rotationVector = nullptr;

    if (attitudeSource == AttitudeSource::kPlatformRotationVector) {
        rotationVector = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_ROTATION_VECTOR);
        if (!rotationVector) {
            LOGW("Platform rotation vector requested but unavailable on this device; "
                 "falling back to the complementary filter");
            attitudeSource = AttitudeSource::kComplementaryFilter;
        }
    }
    if (attitudeSource == AttitudeSource::kComplementaryFilter) {
        gyro = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_GYROSCOPE);
        mag = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_MAGNETIC_FIELD);
        if (!gyro) {
            LOGW("Missing gyroscope; the complementary-filter attitude source requires it");
            running_ = false;
            return;
        }
    }

    // Optional: used only to corroborate stationary detection for the ZUPT
    // below (suppress it if a step landed a moment ago even if variance
    // briefly dipped mid-stride). Not every device exposes this sensor.
    const ASensor* stepDetector = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_STEP_DETECTOR);
    // Optional: not every device has a barometer. Falls back to GPS-only
    // altitude (as before) when absent -- see the PRESSURE case below and
    // the recalibration logic in onGpsFix.
    const ASensor* pressure = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_PRESSURE);

    ALooper* looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
    ASensorEventQueue* queue = ASensorManager_createEventQueue(
        manager, looper, kSensorQueueIdent, nullptr, nullptr);

    // Request the fastest rate the device supports; HIGH_SAMPLING_RATE_SENSORS
    // in the manifest is what allows going past the default 200Hz cap on API 31+.
    ASensorEventQueue_enableSensor(queue, accel);
    ASensorEventQueue_setEventRate(queue, accel, sampleIntervalUs(accel));
    if (gyro) {
        ASensorEventQueue_enableSensor(queue, gyro);
        ASensorEventQueue_setEventRate(queue, gyro, sampleIntervalUs(gyro));
    }
    if (mag) {
        ASensorEventQueue_enableSensor(queue, mag);
        ASensorEventQueue_setEventRate(queue, mag, sampleIntervalUs(mag));
    }
    if (rotationVector) {
        ASensorEventQueue_enableSensor(queue, rotationVector);
        ASensorEventQueue_setEventRate(queue, rotationVector, sampleIntervalUs(rotationVector));
    }
    if (stepDetector) {
        ASensorEventQueue_enableSensor(queue, stepDetector);
        ASensorEventQueue_setEventRate(queue, stepDetector, sampleIntervalUs(stepDetector));
    }
    if (pressure) {
        ASensorEventQueue_enableSensor(queue, pressure);
        ASensorEventQueue_setEventRate(queue, pressure, sampleIntervalUs(pressure));
    }

    // The interval we actually requested for each sensor, used only as the
    // baseline for dropped-event gap detection above. Zero (disabled) when
    // the sensor isn't in use for the active attitude source.
    double accelNominalIntervalSeconds = sampleIntervalUs(accel) / 1e6;
    double gyroNominalIntervalSeconds = gyro ? sampleIntervalUs(gyro) / 1e6 : 0.0;

    Vector3 latestMag{1.0, 0.0, 0.0};
    bool haveMag = false;
    // Opportunistic hard-iron calibration: only matters in complementary-
    // filter mode (mag is only enabled there in the first place).
    MagnetometerCalibrator magnetometerCalibrator;

    // ZUPT state: purely internal to this thread's algorithm, never touched
    // from onGpsFix/snapshot(), so it doesn't need to live behind mutex_.
    double accelMagnitudeMean = kGravityMetersPerSecondSquared;
    double accelMagnitudeMeanSq = kGravityMetersPerSecondSquared * kGravityMetersPerSecondSquared;
    int64_t lastVarianceTimestampNs = 0;
    int64_t belowVarianceThresholdSinceNs = 0;
    int64_t lastStepTimestampNs = 0;
    int64_t lastZuptTimestampNs = 0;
    int64_t lastGapWarningNs = 0;

    // PDR state: the min/max vertical world-frame acceleration seen since
    // the last step, i.e. the current step's in-progress Weinberg swing
    // window. Reset on every STEP_DETECTOR event.
    double stepWindowMinVerticalAccel = 0.0;
    double stepWindowMaxVerticalAccel = 0.0;
    bool haveStepWindowSample = false;

    // Set by the ACCELEROMETER case (which already computes stationary
    // detection for ZUPT), read by the GYROSCOPE case to drive gyro bias
    // estimation -- see AttitudeEstimator::updateGyroBias. Both cases run
    // on this same thread, so no extra synchronization is needed beyond the
    // mutex_ already held for the whole event-processing block.
    bool isQuiescent = false;

    while (!stopRequested_.load()) {
        int ident = ALooper_pollOnce(1000 /* ms */, nullptr, nullptr, nullptr);
        if (ident < 0) continue; // timeout or transient error; loop back and check stopRequested_

        ASensorEvent event;
        while (ASensorEventQueue_getEvents(queue, &event, 1) > 0) {
            std::lock_guard<std::mutex> lock(mutex_);
            switch (event.type) {
                case ASENSOR_TYPE_GYROSCOPE: {
                    Vector3 gyroReading{event.vector.x, event.vector.y, event.vector.z};
                    // Raw, before any bias subtraction: post-processing wants
                    // what the sensor actually reported, so an independently
                    // computed bias can be compared against the filter's.
                    logger_.logVector3(kLogGyroscope, event.timestamp,
                                       gyroReading[0], gyroReading[1], gyroReading[2]);
                    double dt = lastGyroTimestampNs_ == 0
                        ? 0.0
                        : static_cast<double>(event.timestamp - lastGyroTimestampNs_) / 1e9;
                    lastGyroTimestampNs_ = event.timestamp;
                    if (dt > 0.0) {
                        warnIfGapSuggestsDroppedEvents(
                            "gyroscope", dt, gyroNominalIntervalSeconds, event.timestamp, lastGapWarningNs);
                    }
                    if (dt > 0.0 && dt < kMaxPlausibleDtSeconds) {
                        attitude_.predict(gyroReading, dt);
                    }
                    // ZARU: the device is confirmed stationary, so true
                    // angular velocity is known to be zero -- this reading
                    // (raw, not bias-corrected) is itself a bias sample.
                    if (isQuiescent) {
                        attitude_.updateGyroBias(gyroReading, kGyroBiasCorrectionGain);
                    }
                    break;
                }
                case ASENSOR_TYPE_MAGNETIC_FIELD: {
                    Vector3 rawMag{event.vector.x, event.vector.y, event.vector.z};
                    // Uncalibrated, so hard-iron offsets can be re-derived
                    // offline and checked against MagnetometerCalibrator's.
                    logger_.logVector3(kLogMagnetometer, event.timestamp,
                                       rawMag[0], rawMag[1], rawMag[2]);
                    magnetometerCalibrator.observe(rawMag);
                    latestMag = magnetometerCalibrator.apply(rawMag);
                    haveMag = true;
                    break;
                }
                case ASENSOR_TYPE_ROTATION_VECTOR: {
                    // data[0..3] = x, y, z, w; only delivered when
                    // attitudeSource == kPlatformRotationVector (that's the
                    // only mode that enables this sensor), so no separate
                    // guard is needed here.
                    Quaternion q{event.data[0], event.data[1], event.data[2], event.data[3]};
                    logger_.logRotationVector(event.timestamp, q.x, q.y, q.z, q.w);
                    attitude_.setRotationDirectly(toRotationMatrix(q));
                    break;
                }
                case ASENSOR_TYPE_STEP_DETECTOR: {
                    logger_.logEvent(kLogStepDetector, event.timestamp);
                    double stepDt = lastStepTimestampNs == 0
                        ? 0.0
                        : static_cast<double>(event.timestamp - lastStepTimestampNs) / 1e9;

                    if (haveState_ && haveStepWindowSample &&
                        stepDt >= kMinStepIntervalSeconds && stepDt <= kMaxStepIntervalSeconds) {
                        double swing = stepWindowMaxVerticalAccel - stepWindowMinVerticalAccel;
                        // Unscaled/unclamped "shape" of the swing, for the
                        // GPS-anchored calibration bookkeeping in onGpsFix.
                        double swingFactor = weinbergSwingFactor(swing);
                        double stepLength =
                            weinbergStepLengthMeters(swing, kWeinbergStepLengthConstant * stepLengthScale_);
                        double impliedSpeed = stepLength / stepDt;

                        if (impliedSpeed > kMaxPlausiblePdrSpeedMps) {
                            // Treat the whole step as a misfire: skip both
                            // the velocity correction and the step-length
                            // calibration accumulation below, since folding
                            // a bad swing measurement into
                            // accumulatedRawStepLength_ would also corrupt
                            // GPS-anchored step-length calibration.
                            LOGW("PDR step implies %.2f m/s (swing=%.2fm/s^2, stepDt=%.2fs), exceeding the %.1f "
                                 "m/s plausibility ceiling; treating as a misfire and skipping",
                                 impliedSpeed, swing, stepDt, kMaxPlausiblePdrSpeedMps);
                        } else if (lastGoodGpsFixNs_ != 0 &&
                                   static_cast<double>(event.timestamp - lastGoodGpsFixNs_) / 1e9 <
                                       kPdrSuppressionAfterGpsSeconds) {
                            // GPS is healthy and recent, so it is strictly
                            // better information than PDR -- stand PDR's
                            // velocity correction down rather than let a
                            // possibly-miscalibrated stride or gait heading
                            // fight a working fix (see
                            // kPdrSuppressionAfterGpsSeconds for the measured
                            // cost of not doing this).
                            //
                            // The step still counts toward stride
                            // calibration below: those GPS-anchored windows
                            // are exactly how stepLengthScale_ gets fitted,
                            // so suppressing accumulation here would prevent
                            // PDR from ever becoming trustworthy for the gap
                            // it exists to cover.
                            accumulatedRawStepLength_ += swingFactor;
                        } else {
                            Vector3 velocity = kalman_.velocity();
                            // Not gated in either branch below: PDR exists
                            // specifically to correct an already-diverged
                            // dead-reckoned estimate during a GPS gap, so
                            // rejecting a correction for being "too
                            // different" from the current (drifted) state
                            // would defeat its purpose.
                            double gaitHeadingRad = 0.0;
                            bool haveGaitHeading = headingEstimator_.computeHeading(gaitHeadingRad);
                            haveLastGaitHeading_ = haveGaitHeading;
                            if (haveGaitHeading) lastGaitHeadingRad_ = gaitHeadingRad;
                            if (haveGaitHeading) {
                                // Preferred path: take direction from the
                                // gait itself and magnitude from the step
                                // model, so the whole velocity vector is
                                // built from independent evidence. Crucially
                                // this does NOT reuse the filter's own
                                // velocity direction, which is the drifted
                                // quantity -- reasserting it every step is a
                                // positive feedback loop on heading error
                                // (see heading_estimator.h).
                                Vector3 pdrVelocity{
                                    impliedSpeed * std::sin(gaitHeadingRad),
                                    impliedSpeed * std::cos(gaitHeadingRad),
                                    velocity[2]};
                                kalman_.updateVelocity(
                                    pdrVelocity, pdrVelocityStdDev(impliedSpeed), /*gate=*/false);
                            } else {
                                // Fallback while the gait heading is
                                // unavailable (window still filling, motion
                                // too isotropic to read a direction from, or
                                // the 180-degree ambiguity never resolved
                                // because GPS never saw us moving): rescale
                                // the existing velocity, keeping its
                                // direction, but never by more than
                                // kMaxPdrVelocityRescaleFactor in one step --
                                // see that constant for why an unbounded
                                // rescale produces position jumps rather than
                                // the correction it intends.
                                double horizontalSpeed =
                                    std::sqrt(velocity[0] * velocity[0] + velocity[1] * velocity[1]);
                                if (horizontalSpeed >= kPdrMinDirectionSpeedMps) {
                                    double scale = std::min(impliedSpeed / horizontalSpeed,
                                                            kMaxPdrVelocityRescaleFactor);
                                    Vector3 pdrVelocity{
                                        velocity[0] * scale, velocity[1] * scale, velocity[2]};
                                    // Sized against the speed actually being
                                    // asserted, not the raw implied speed, so
                                    // a clamped (partial) correction doesn't
                                    // claim more confidence than it's
                                    // entitled to.
                                    double appliedSpeed = horizontalSpeed * scale;
                                    kalman_.updateVelocity(
                                        pdrVelocity, pdrVelocityStdDev(appliedSpeed), /*gate=*/false);
                                }
                            }

                            accumulatedRawStepLength_ += swingFactor;
                        }
                    }

                    lastStepTimestampNs = event.timestamp;
                    haveStepWindowSample = false;
                    break;
                }
                case ASENSOR_TYPE_PRESSURE: {
                    // data[0] holds hPa, mirroring Java's SensorEvent.values[0]
                    // contract for TYPE_PRESSURE.
                    double pressureHpa = event.data[0];
                    logger_.logScalar(kLogPressure, event.timestamp, pressureHpa);
                    lastRawPressureAltitudeMeters_ = pressureAltitudeMeters(pressureHpa);
                    haveBaro_ = true;
                    if (haveState_ && haveBaroCalibration_) {
                        kalman_.updateAltitude(
                            lastRawPressureAltitudeMeters_ + baroOffsetMeters_, kBaroAltitudeStdDev);
                    }
                    break;
                }
                case ASENSOR_TYPE_ACCELEROMETER: {
                    Vector3 accelReading{event.vector.x, event.vector.y, event.vector.z};
                    // Raw body-frame reading: gravity still in it, bias not
                    // removed, not rotated -- exactly what predict() is fed,
                    // so an offline reimplementation can reproduce the filter
                    // bit for bit from these files.
                    logger_.logVector3(kLogAccelerometer, event.timestamp,
                                       accelReading[0], accelReading[1], accelReading[2]);
                    if (haveMag) {
                        attitude_.correct(accelReading, latestMag, kAttitudeCorrectionGain);
                    }

                    // Rolling |accel| variance / stationary detection: kept
                    // independent of haveState_ (it never touches the Kalman
                    // filter) so gyro bias calibration (ZARU, in the
                    // GYROSCOPE case) can start working immediately, rather
                    // than waiting on the first GPS fix the way ZUPT itself
                    // has to.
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
                    isQuiescent = quiescentLongEnough; // read by the GYROSCOPE case for ZARU

                    if (haveState_) {
                        // Only for the PDR window below: kalman_.predict() now
                        // does its own rotation/gravity-removal internally,
                        // using its own bias estimate, subtracted before
                        // rotating -- see kalman_filter.h.
                        Vector3 worldAccel = attitude_.rotateToWorld(accelReading);
                        worldAccel[2] -= kGravityMetersPerSecondSquared;

                        // Feed the gait-based heading estimator its horizontal
                        // components. World frame is what makes this robust to
                        // the phone being pocketed or reoriented: device pose
                        // has already been divided out by rotateToWorld, so
                        // the axis this recovers is the body's actual
                        // direction of travel -- see heading_estimator.h.
                        headingEstimator_.addSample(worldAccel[0], worldAccel[1]);

                        // Track this step's vertical-acceleration swing for
                        // the Weinberg step-length model (see the
                        // STEP_DETECTOR case, which consumes and resets this).
                        if (haveStepWindowSample) {
                            stepWindowMinVerticalAccel = std::min(stepWindowMinVerticalAccel, worldAccel[2]);
                            stepWindowMaxVerticalAccel = std::max(stepWindowMaxVerticalAccel, worldAccel[2]);
                        } else {
                            stepWindowMinVerticalAccel = worldAccel[2];
                            stepWindowMaxVerticalAccel = worldAccel[2];
                            haveStepWindowSample = true;
                        }

                        double dt = lastAccelTimestampNs_ == 0
                            ? 0.0
                            : static_cast<double>(event.timestamp - lastAccelTimestampNs_) / 1e9;
                        lastAccelTimestampNs_ = event.timestamp;
                        if (dt > 0.0) {
                            warnIfGapSuggestsDroppedEvents(
                                "accelerometer", dt, accelNominalIntervalSeconds, event.timestamp, lastGapWarningNs);
                        }
                        if (dt > 0.0 && dt < kMaxPlausibleDtSeconds) {
                            kalman_.predict(accelReading, attitude_.rotationBodyToWorld(), dt, kAccelNoiseStdDev,
                                             kAccelBiasRandomWalkStdDev, kGravityMetersPerSecondSquared);
                        }

                        bool recentStep = lastStepTimestampNs != 0 &&
                            static_cast<double>(event.timestamp - lastStepTimestampNs) / 1e9 <
                                kStationaryMinDurationSeconds;
                        bool zuptDue = lastZuptTimestampNs == 0 ||
                            static_cast<double>(event.timestamp - lastZuptTimestampNs) / 1e9 >= kZuptIntervalSeconds;

                        if (quiescentLongEnough && !recentStep && zuptDue) {
                            // Not gated: ZUPT exists specifically to snap an
                            // already-diverged velocity estimate back to
                            // zero using independent evidence (confirmed
                            // stationary) outside the state itself -- gating
                            // it would reject the correction exactly when
                            // the drift it's meant to fix is largest.
                            kalman_.updateVelocity(
                                {0.0, 0.0, 0.0},
                                {kZuptVelocityStdDev, kZuptVelocityStdDev, kZuptVelocityStdDev},
                                /*gate=*/false);
                            lastZuptTimestampNs = event.timestamp;
                        }

                        // Fused output, throttled -- see
                        // kFilterStateLogIntervalSeconds. Emitted last in
                        // this case so it reflects every correction this
                        // sample produced rather than the pre-update state.
                        if (logger_.enabled(kLogFilterState) &&
                            (lastFilterStateLogNs_ == 0 ||
                             static_cast<double>(event.timestamp - lastFilterStateLogNs_) / 1e9 >=
                                 kFilterStateLogIntervalSeconds)) {
                            lastFilterStateLogNs_ = event.timestamp;

                            Vector3 statePosition = kalman_.position();
                            Vector3 stateVelocity = kalman_.velocity();
                            Vector3 accelBias = kalman_.accelBiasBody();

                            FilterStateRecord record;
                            record.timestampNs = event.timestamp;
                            record.east = statePosition[0];
                            record.north = statePosition[1];
                            record.up = statePosition[2];
                            record.velocityEast = stateVelocity[0];
                            record.velocityNorth = stateVelocity[1];
                            record.velocityUp = stateVelocity[2];
                            record.accelBiasX = accelBias[0];
                            record.accelBiasY = accelBias[1];
                            record.accelBiasZ = accelBias[2];
                            // Same definition snapshot() reports, so the log
                            // and the live API never disagree.
                            const Matrix9& covariance = kalman_.covariance();
                            record.positionUncertaintyMeters = std::sqrt(std::max(
                                0.0, covariance[0][0] + covariance[1][1] + covariance[2][2]));
                            record.haveOrigin = origin_.valid;
                            if (origin_.valid) {
                                GeoPosition current =
                                    toGeodetic(origin_, statePosition[0], statePosition[1]);
                                record.latitudeDeg = current.latitudeDeg;
                                record.longitudeDeg = current.longitudeDeg;
                            }
                            record.haveGaitHeading = haveLastGaitHeading_;
                            record.gaitHeadingRad = lastGaitHeadingRad_;
                            // Logged alongside the gait heading specifically
                            // so the two can be differenced offline: their
                            // disagreement is the heading error that used to
                            // feed back into PDR.
                            double horizontal = std::sqrt(stateVelocity[0] * stateVelocity[0] +
                                                          stateVelocity[1] * stateVelocity[1]);
                            record.haveVelocityHeading = horizontal >= kPdrMinDirectionSpeedMps;
                            if (record.haveVelocityHeading) {
                                record.velocityHeadingRad =
                                    std::atan2(stateVelocity[0], stateVelocity[1]);
                            }
                            record.stepLengthScale = stepLengthScale_;
                            record.baroActive = haveBaroCalibration_;
                            logger_.logFilterState(record);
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
