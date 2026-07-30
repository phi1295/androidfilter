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
// Process noise: how far the acceleration actually driving the *pedestrian*
// can differ from the acceleration this phone measured.
//
// An earlier version set this to a fixed 0.08 m/s^2 on the reasoning that
// KalmanFilter9D estimates the bias separately, so what is left is pure
// sensor noise. That reasoning describes the wrong quantity. Sensor noise is
// the smallest term here by an order of magnitude; the process noise that
// matters is the mismatch between the phone's motion and the body's. Walking
// bobs, swings and rotates a phone by several m/s^2 around a body that is
// translating smoothly at about 1.4 m/s, and none of that is the pedestrian
// accelerating. Attitude error adds to it: a 2-degree tilt error leaks
// 9.81 * sin(2 deg) = 0.34 m/s^2 of gravity straight into the horizontal
// plane, already four times the old figure on its own.
//
// Understating it is not a mild mistuning, because P feeds the innovation
// gate. At 0.08 the filter's claimed velocity uncertainty grew by 0.08 m/s
// per second of dead reckoning while its actual velocity error reached
// several m/s, so it ran ~20 m from truth while reporting +/-1 m. Every
// accurate fix then looked like a ~20-sigma outlier and was rejected, which
// removed the only thing that could have corrected it. On a logged 307 s
// walk that cost 180 of 308 fixes.
//
// So it is derived from the accelerometer instead of guessed: the rolling
// variance of |accel| that ZUPT already computes for stationary detection is
// exactly "how hard is this phone being shaken right now", which is the
// physical quantity wanted. That makes the filter tight when the device is
// still (where ZUPT should dominate) and appropriately humble while walking,
// and it adapts across carry positions on its own rather than needing a
// value tuned per device.
//
// (An earlier simulation appeared to rule process noise out, showing under
// 0.03 m of RMS change between 0.08 and 0.8. It modelled a filter that was
// already tracking, where Q only trades smoothing against responsiveness.
// It never reproduced this failure, in which Q sets the gate threshold and
// so decides whether corrections are admitted at all.)
constexpr double kMinAccelNoiseStdDev = 0.15; // m/s^2, floor: a still phone is not noiseless
constexpr double kMaxAccelNoiseStdDev = 1.0;  // m/s^2, ceiling -- see below

// The ceiling came down from 3.0 when the process-noise discretization was
// corrected (see processNoise in kalman_filter.cpp, which was understating Q
// by a factor of dt -- four hundred fold at 400 Hz). The old value was
// partly compensating for that, and left unchanged it would now make the
// filter far too loose in the opposite direction.
//
// 1.0 m/s^2 is where the physics puts it. The dominant term is gravity
// leaking through attitude error -- 2 degrees of tilt contributes
// 9.81 * sin(2 deg) = 0.34 m/s^2 -- not sensor noise, which is an order of
// magnitude smaller. Raw |accel| variance while walking reaches ~5 (m/s^2)^2,
// but most of that is gait: the phone bobs several m/s^2 around a body
// translating smoothly, and that motion is *oscillatory*, averaging to zero
// over each stride rather than accumulating as a random walk in velocity.
// Feeding its full amplitude in as white noise would overstate how fast
// velocity uncertainty really grows.
//
// This should be re-derived from logged innovations now that the
// discretization is right: the position innovation between 1 Hz GPS fixes
// measures exactly how far one second of dead reckoning drifts, and
// sigma_a = sigma_p * sqrt(3) / T^1.5 recovers the value from it. Until a
// session is recorded with the corrected filter there is nothing honest to
// fit against, since every logged innovation so far was produced by a
// covariance that was wrong by two orders of magnitude.

// Derives the process noise from the measured |accel| variance (see above).
double accelNoiseStdDevFromVariance(double accelVariance) {
    double stdDev = std::sqrt(std::max(0.0, accelVariance));
    return std::min(kMaxAccelNoiseStdDev, std::max(kMinAccelNoiseStdDev, stdDev));
}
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
// Sustained motion required to *leave* the stationary state, making the flag
// hysteretic rather than instantaneous. Shorter than the entry requirement --
// this only has to outlast a momentary spike, not confirm quiescence -- and
// far shorter than a stride, so it cannot delay recognising a real walk.
constexpr double kStationaryExitDurationSeconds = 0.4;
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

// 1-sigma heading uncertainty attached to a PDR velocity correction. The
// gait figure is what the PCA estimator measured against GPS course on a
// real walk (25.6 degrees median); the floor keeps a very steadily-carried
// phone from claiming a heading better than this pipeline has ever
// demonstrated.
constexpr double kGaitHeadingStdDevRad = 0.45; // ~26 degrees
constexpr double kMinHeadingStdDevRad = 0.15;  // ~9 degrees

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
// GPS-authoritative reporting. While GPS is present the reported position is
// driven onto the fixes rather than onto the filter's own prediction: a fused
// estimate only beats raw GPS while the inertial side is trustworthy, and
// when it isn't, fusion pulls a perfectly good fix away from the truth. This
// makes "GPS available" a case the output can be trusted in without first
// having to be right about the IMU.
//
// Applied as an offset on the *reported* position only -- the internal filter
// state keeps fusing normally, because the stride calibrator depends on the
// fused estimate's lower endpoint noise (~1-2 m against a raw fix's ~5 m),
// and calibration accuracy scales as sigma/sqrt(segmentLength*totalDistance).
// Letting GPS-authoritative reporting leak into calibration would roughly
// triple that noise and need 2-3x more walking for the same confidence.
//
// The gain is per accepted fix (so ~1 Hz), and trades convergence speed
// against how much raw GPS scatter the report inherits. Measured against a
// simulated walk with 5 m fixes: 0.15 gives 2.08 m mean error but takes ~7 s
// to converge, 0.3 gives ~2.4 m in ~3 s, 1.0 (snapping straight onto each
// fix) gives 3.76 m. 0.3 keeps the report demonstrably on GPS within a few
// seconds without turning every fix's noise into visible movement.
//
// Worth being clear that this is *insurance, not accuracy*: when the
// inertial side is behaving, pure fusion beats this (1.79 m vs 2.4 m in the
// same simulation, and better than raw GPS). What it buys is a bound -- the
// reported position cannot wander away from GPS on the strength of a bad
// inertial prediction, which is the failure this exists to rule out.
constexpr double kGpsAuthorityBlendGain = 0.3;

// Watchdog for a step detector that reports as present but never fires.
// TYPE_STEP_DETECTOR is gated behind ACTIVITY_RECOGNITION on Android 10+, and
// when that permission is missing the sensor still enumerates, still enables
// without error, and simply delivers nothing -- taking PDR and stride
// calibration offline while every other signal says the sensor is fine. That
// failure is invisible from the outside and makes all PDR tuning pointless,
// so it is called out explicitly: if the device has been non-quiescent this
// long with the sensor enabled and not one step has arrived, something is
// wrong with the sensor, not with the tuning.
constexpr double kStepDetectorSilenceWarningSeconds = 60.0;

// How long the platform's TYPE_STEP_DETECTOR may go quiet before our own
// accelerometer detector takes over driving PDR.
//
// Prefer the platform sensor *when it is actually delivering*. It is tuned
// by the OEM against that specific device's accelerometer and carry
// characteristics, which is work we cannot match from an app, and a logged
// walk with it working produced notably regular step intervals (median
// 0.56 s, p10 0.50, p90 0.64). Our detector exists because it frequently
// delivers nothing at all -- silently, for reasons an app cannot see (see
// step_detector.h) -- not because it is bad when it works.
//
// So: whichever is producing steps drives PDR, with the platform winning
// while both are. Both are always logged with their source, so a session
// still shows exactly what each one saw. Never both at once -- that would
// double-count every footfall, halving the step interval and doubling the
// implied speed.
//
// 3 s is several strides at any walking cadence, so an ordinary gap between
// footfalls never triggers a handover, while a sensor that has genuinely
// stopped is picked up within a few steps rather than a minute.
constexpr double kPlatformStepTrustSeconds = 3.0;

constexpr double kPdrSuppressionAfterGpsSeconds = 5.0;
// Deliberately generous. This is not "is the fix good?" but "is GPS present
// at all?", and the comparison that matters is against PDR rather than
// against perfection. An earlier 15 m bar was far too strict: real phone GPS
// routinely reports 15-25 m in a pocket, near buildings, or under cover, so
// suppression simply never engaged in ordinary use and uncalibrated PDR
// fought GPS the whole time -- visible as position drifting off as soon as
// walking started, while standing still looked fine (PDR only fires on
// steps). A 25 m fix still constrains position far better than a stride
// model that may be 30% wrong.
constexpr double kMaxHorizontalAccuracyForPdrSuppressionMeters = 40.0;

// Relative speed uncertainty to claim before GPS-anchored stride calibration
// has fitted a stride scale for this user. kWeinbergStepLengthConstant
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
// Turning is the difficulty. The GPS side of the ratio is a straight-line
// displacement while the PDR side is an accumulated path length, so a route
// that turns compares two different quantities and biases the fitted stride
// downwards -- an L-shaped 50 m + 50 m walk covers 100 m of path but only
// 71 m of displacement. Demanding the user walk a long straight line to
// avoid that is not a reasonable thing to require of them.
//
// Instead, turns *define the segments*: a segment ends when the direction of
// travel has changed appreciably, so every segment is straight by
// construction and its displacement genuinely equals its path length.
// Ordinary walking -- down a corridor, round a corner, down the next --
// produces usable segments on its own, with no special behaviour.
//
// Segments are then combined by least squares through the origin
// (scale = sum(pdr*gps) / sum(pdr*pdr)) rather than each one being applied
// separately. Fitting across accumulated evidence means individual segments
// need only be long enough to carry signal, not long enough to be accurate
// on their own, and the estimate keeps improving as more walking happens.
// Total accumulated straight-segment distance before the fit is used at all,
// and before it is trusted enough for PDR to claim its tighter uncertainty.
// Error in the fit falls as roughly sigma/sqrt(segmentLength * totalDistance),
// so ~100 m of accumulated segments against a filtered position good to a
// metre or two lands in the few-percent range -- and it accrues from any
// walking at all, rather than requiring one uninterrupted stretch.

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

// Velocity uncertainty asserted when that many rejections in a row identify
// the state as diverged. Comfortably above any pedestrian speed, because at
// that point the filter's velocity is the least trustworthy thing it holds:
// on the logged walk it was carrying 5-18 m/s against a true 1.3 m/s, and a
// stale claim of confidence in that is exactly what kept the position
// running away between fixes.
constexpr double kDivergedVelocityStdDev = 5.0; // m/s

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

    // Step counts are reported as "this session", and this object outlives a
    // stop/start, so clear them here rather than letting a previous run's
    // totals be read as the current one's.
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stepDetector_.reset();
        diagPlatformStepCount_ = 0;
        diagLastStepNs_ = 0;
    }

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
    diagLastGpsAccuracyMeters_ = horiz;
    double vert = hasVerticalAccuracy ? std::max(1.0, static_cast<double>(verticalAccuracyMeters)) : horiz * 2.5;
    Vector3 positionStdDev{horiz, horiz, vert};

    // Re-anchor the barometer's altitude offset against this fix, if we have
    // a recent pressure reading and this fix's vertical accuracy is good
    // enough to be worth trusting over whatever anchor we had before.
    if (haveBaro_ && vert < kMaxVerticalAccuracyForBaroCalibrationMeters) {
        baroOffsetMeters_ = local.up - lastRawPressureAltitudeMeters_;
        haveBaroCalibration_ = true;
    }

    // Stride calibration. Segment endpoints come from the *filtered* position
    // rather than the raw fix: it fuses many fixes, so endpoint error is a
    // metre or two instead of five, and calibration accuracy scales directly
    // with that. Not circular, because PDR stands down whenever GPS is
    // healthy (see kPdrSuppressionAfterGpsSeconds) -- during exactly the
    // periods that produce segments, the filtered track is GPS-driven.
    {
        Vector3 here = haveState_ ? kalman_.position() : Vector3{local.east, local.north, local.up};
        bool movingWithBearing =
            hasBearing && hasSpeed && speedMetersPerSecond >= kMinGpsSpeedForHeadingCorrectionMps;
        strideCalibrator_.onFix(here[0], here[1], horiz, movingWithBearing,
                                bearingDeg * M_PI / 180.0);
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
        // The filter is initialised exactly at this fix, so reported and
        // internal positions start out identical.
        reportOffset_ = Vector3{0.0, 0.0, 0.0};
        haveReportOffset_ = true;
    } else {
        ++positionFixesSinceOrigin_;
        bool warmingUp = positionFixesSinceOrigin_ <= kMinPositionFixesBeforeGating;
        bool diverged = consecutiveRejectedGpsPositionFixes_ >= kMaxConsecutiveRejectedGpsPositionFixes;
        bool forceThrough = warmingUp || diverged;

        if (diverged) {
            // A run of rejections is evidence about the *estimate*, not about
            // the fixes: several consecutive independent measurements do not
            // all go bad at once, and the one thing they have in common is
            // being compared against this filter. Say so in the covariance
            // before applying the fix.
            //
            // Disabling the gate alone is close to useless here, because the
            // Kalman gain is P/(P+R). A filter claiming 1 m accuracy while
            // sitting 20 m away moves about 2 m toward a 3 m fix and is
            // immediately outside the gate again -- which is precisely the
            // three-rejections-then-one-forced-fix sawtooth a logged walk
            // shows, repeating for five minutes without ever recovering.
            // Widening first is what lets the correction actually land.
            //
            // Sized off this fix's own accuracy so the filter ends up
            // trusting the fix roughly as much as the fix trusts itself,
            // and off a walking-scale velocity, since velocity error is what
            // put the estimate out there and it is the part no position fix
            // can observe directly.
            kalman_.inflateUncertainty(horiz, kDivergedVelocityStdDev);
            LOGW("%d consecutive GPS rejections: treating the filter state as diverged and "
                 "reopening it to this %.1fm fix rather than the fix as an outlier",
                 consecutiveRejectedGpsPositionFixes_, horiz);
        }

        bool accepted = kalman_.updatePosition(position, positionStdDev, /*gate=*/!forceThrough);
        gateEvaluated = true;
        gateAccepted = accepted;
        // Only an accurate, accepted fix counts as "GPS is healthy" for the
        // purpose of standing PDR down; a rejected or vague fix isn't
        // information PDR should defer to.
        if (accepted && horiz <= kMaxHorizontalAccuracyForPdrSuppressionMeters) {
            lastGoodGpsFixNs_ = monotonicNowNs();

            // Drive the reported position onto GPS. `desired` is the offset
            // that would place the report exactly on this fix; easing toward
            // it rather than snapping absorbs the metre-scale scatter between
            // consecutive fixes while still converging within a couple of
            // seconds. Deliberately does not touch the filter state itself --
            // see reportOffset_'s declaration.
            Vector3 desired = position - kalman_.position();
            reportOffset_ = haveReportOffset_
                ? reportOffset_ + kGpsAuthorityBlendGain * (desired - reportOffset_)
                : desired;
            haveReportOffset_ = true;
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

    diagLastGpsSpeedMps_ = hasSpeed ? static_cast<double>(speedMetersPerSecond) : -1.0;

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

            // Same observation, used for the other heading source: how far
            // the phone's own facing differs from the direction of travel.
            // The compass gives the first for free and never drifts; this
            // supplies what it cannot know.
            const Matrix3& bodyToWorld = attitude_.rotationBodyToWorld();
            deviceHeadingOffset_.observe(std::atan2(bodyToWorld[0][1], bodyToWorld[1][1]),
                                         bearingRad);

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
    strideCalibrator_.seed(scale, calibrated);
}

double SensorEngine::stepLengthScale() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return strideCalibrator_.scale();
}

bool SensorEngine::haveStepLengthCalibration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return strideCalibrator_.calibrated();
}

bool SensorEngine::stepLengthScalePinned() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return strideCalibrator_.scalePinnedAtLimit();
}

Vector3 SensorEngine::pdrVelocityStdDev(double speedMps) const {
    double relative = strideCalibrator_.calibrated() ? kPdrSpeedRelativeStdDev
                                                : kPdrSpeedRelativeStdDevUncalibrated;
    double speedStd = std::max(kPdrSpeedMinStdDev, speedMps * relative);
    // Vertical is left effectively unconstrained: a step model says nothing
    // about vertical speed, so claiming any knowledge of it would be false.
    return {speedStd, speedStd, 50.0};
}

Vector3 SensorEngine::reportedPosition() const {
    Vector3 p = kalman_.position();
    if (!haveReportOffset_) return p;
    return p + reportOffset_;
}

EngineDiagnostics SensorEngine::diagnostics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    EngineDiagnostics d;
    d.accelVariance = diagAccelVariance_;
    d.stationaryVarianceThreshold = kStationaryVarianceThreshold;
    d.stationary = diagStationary_;
    d.accelSampleIntervalSeconds = diagAccelSampleIntervalSeconds_;
    d.lastGpsSpeedMps = diagLastGpsSpeedMps_;
    d.lastGpsAccuracyMeters = diagLastGpsAccuracyMeters_;
    // lastGoodGpsFixNs_ is stamped with monotonicNowNs() (CLOCK_BOOTTIME) in
    // onGpsFix, not with an accelerometer event timestamp, so it's compared
    // against a fresh read of that same clock rather than diagNowNs_ (which
    // tracks the sensor-event timeline and could plausibly drift from it on
    // a device where sensor timestamps aren't true CLOCK_BOOTTIME).
    int64_t nowForGps = monotonicNowNs();
    d.secondsSinceGoodGpsFix = (lastGoodGpsFixNs_ == 0)
        ? -1.0
        : static_cast<double>(nowForGps - lastGoodGpsFixNs_) / 1e9;
    // Evaluated live rather than latched during step handling. Written only
    // when a step is processed, it went stale exactly when it was most worth
    // reading -- standing still produces no steps, so the flag would report
    // whatever an earlier walk had left behind.
    d.pdrSuppressed = lastGoodGpsFixNs_ != 0 &&
        d.secondsSinceGoodGpsFix < kPdrSuppressionAfterGpsSeconds &&
        !strideCalibrator_.calibrated();
    // Ages are measured against the newest accelerometer timestamp rather
    // than a fresh clock read, so they stay on the same timeline as the
    // events themselves even if the sensor thread has stalled.
    d.secondsSinceZupt = (diagLastZuptNs_ == 0 || diagNowNs_ == 0)
        ? -1.0
        : static_cast<double>(diagNowNs_ - diagLastZuptNs_) / 1e9;
    d.secondsSinceStep = (diagLastStepNs_ == 0 || diagNowNs_ == 0)
        ? -1.0
        : static_cast<double>(diagNowNs_ - diagLastStepNs_) / 1e9;
    d.stepCount = stepDetector_.stepCount();
    d.platformStepSensorPresent = diagPlatformStepSensorPresent_;
    d.platformStepCount = diagPlatformStepCount_;
    return d;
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
    // Reported position is GPS-authoritative while fixes are arriving, and
    // continues by dead reckoning from the last anchored point once they
    // stop -- see reportOffset_. Velocity stays the filtered estimate: it is
    // what ZUPT acts on, and GPS reports no usable bearing when slow.
    snap.position = reportedPosition();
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
    {
        std::lock_guard<std::mutex> lock(mutex_);
        diagPlatformStepSensorPresent_ = stepDetector != nullptr;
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
    // Counterpart used for the asymmetric exit below: how long the variance
    // has been continuously *above* the threshold.
    int64_t aboveVarianceThresholdSinceNs = 0;
    int64_t lastStepTimestampNs = 0;
    // Most recent platform step, for the handover in kPlatformStepTrustSeconds.
    int64_t lastPlatformStepNs = 0;
    int64_t lastZuptTimestampNs = 0;
    int64_t lastGapWarningNs = 0;

    // PDR state: the min/max vertical world-frame acceleration seen since
    // the last step, i.e. the current step's in-progress Weinberg swing
    // window. Reset on every STEP_DETECTOR event.
    double stepWindowMinVerticalAccel = 0.0;
    double stepWindowMaxVerticalAccel = 0.0;
    bool haveStepWindowSample = false;

    // Silent-step-detector watchdog state: how long the device has been
    // detected as moving, and whether the warning has already been issued.
    // See kStepDetectorSilenceWarningSeconds.
    int64_t movingSinceNs = 0;
    bool warnedStepDetectorSilent = false;

    // Set by the ACCELEROMETER case (which already computes stationary
    // detection for ZUPT), read by the GYROSCOPE case to drive gyro bias
    // estimation -- see AttitudeEstimator::updateGyroBias. Both cases run
    // on this same thread, so no extra synchronization is needed beyond the
    // mutex_ already held for the whole event-processing block.
    bool isQuiescent = false;

    // Everything PDR does with a footfall: derive its Weinberg step length
    // from the swing window, sanity-check the speed that implies, and either
    // feed the velocity correction, defer to GPS, or discard it. Factored out
    // of the event switch because it is now invoked from the ACCELEROMETER
    // case (where our own detector fires) rather than from a sensor case of
    // its own; keeping it a lambda over threadMain's locals leaves the swing
    // window and step-interval bookkeeping exactly where they were.
    //
    // Called with mutex_ held (every event is processed under it).
    auto handleStep = [&](int64_t stepTimestampNs) {
        diagLastStepNs_ = stepTimestampNs;
        double stepDt = lastStepTimestampNs == 0
            ? 0.0
            : static_cast<double>(stepTimestampNs - lastStepTimestampNs) / 1e9;

        if (haveState_ && haveStepWindowSample &&
            stepDt >= kMinStepIntervalSeconds && stepDt <= kMaxStepIntervalSeconds) {
            double swing = stepWindowMaxVerticalAccel - stepWindowMinVerticalAccel;
            // Unscaled/unclamped "shape" of the swing, for the
            // GPS-anchored calibration bookkeeping in onGpsFix.
            double swingFactor = weinbergSwingFactor(swing);
            double stepLength =
                weinbergStepLengthMeters(swing, kWeinbergStepLengthConstant * strideCalibrator_.scale());
            double impliedSpeed = stepLength / stepDt;
            // The plausibility check below deliberately uses the *unscaled*
            // step length, not the one above.
            //
            // Testing the scaled length makes the rejection depend on the
            // very quantity being fitted, which closes a positive feedback
            // loop: a rejected step never reaches addStepSwing, so its swing
            // is missing from the fit while the ground it covered still
            // appears in the GPS displacement. That inflates the fitted
            // scale, which raises every subsequent step's implied speed,
            // which rejects more of them. A real walk shows exactly that
            // runaway -- the scale climbed to 2.66 and stopped at 2.78,
            // precisely where the 4 m/s ceiling begins rejecting steps at
            // that walk's cadence and swing. A direct least-squares fit on
            // the same logged data gives 0.98.
            //
            // Unscaled, the check still does its real job -- catching a
            // swing too large to be a footfall -- and cannot be dragged
            // around by the calibration it is supposed to protect.
            double unscaledImpliedSpeed =
                weinbergStepLengthMeters(swing, kWeinbergStepLengthConstant) / stepDt;

            // Evaluated on every step, not only on the steps that end up
            // driving a velocity correction. The estimator is fed samples
            // continuously but used to be *queried* only in the final branch
            // below, which is skipped for as long as PDR is standing down to
            // GPS -- that is, for the whole period GPS is available. A logged
            // walk shows the cost exactly: not one gait heading existed
            // before the stride calibrated at t=190 s, and all 945 of them
            // appeared afterwards. The estimator was therefore blind through
            // the entire stretch where GPS could have anchored its
            // 180-degree ambiguity, and had nothing ready for the moment GPS
            // went away -- which is the only moment it exists for. Querying
            // it here also makes it visible in the logs from the first step,
            // so its accuracy can be measured against GPS course rather than
            // inferred.
            double gaitHeadingRad = 0.0;
            bool haveGaitHeading = headingEstimator_.computeHeading(gaitHeadingRad);
            haveLastGaitHeading_ = haveGaitHeading;
            if (haveGaitHeading) lastGaitHeadingRad_ = gaitHeadingRad;

            // Prefer the compass over the gait estimator when the carry
            // offset has been learned. That ordering is measured, not
            // assumed: on a logged walk, device yaw corrected by this offset
            // sat 11.1 degrees from GPS course at the median (held out --
            // each fix predicted before it was learned from), against the
            // gait PCA's 25.6 on the same walk. The compass is also
            // available continuously, where the gait heading appears only
            // when the motion is anisotropic enough to read an axis from.
            //
            // 1-sigma heading uncertainty travels with it, because heading
            // error is now the dominant term in a GPS-free stretch and the
            // velocity update below has no other way to express that the
            // direction is the weak part of what PDR is asserting.
            double headingRad = gaitHeadingRad;
            bool haveHeading = haveGaitHeading;
            double headingStdDevRad = kGaitHeadingStdDevRad;
            if (deviceHeadingOffset_.confident()) {
                const Matrix3& bodyToWorld = attitude_.rotationBodyToWorld();
                double deviceYaw = std::atan2(bodyToWorld[0][1], bodyToWorld[1][1]);
                headingRad = deviceHeadingOffset_.headingRad(deviceYaw);
                haveHeading = true;
                headingStdDevRad = std::max(deviceHeadingOffset_.spreadRad(),
                                            kMinHeadingStdDevRad);
            }

            if (isQuiescent) {
                // The accelerometer has been quiet enough for long enough
                // that the device is confirmed stationary, so this "step" is
                // a false positive -- handling the phone while standing still
                // is enough to produce them. Acting on it would assert
                // walking speed while the owner is standing, which is exactly
                // the "stopped but still shows movement" failure. Drop it
                // entirely, including from stride calibration, where it would
                // contribute steps against no distance.
            } else if (unscaledImpliedSpeed > kMaxPlausiblePdrSpeedMps) {
                // Treat the whole step as a misfire: skip both the velocity
                // correction and the stride calibration accumulation below,
                // since folding a bad swing into the calibrator would corrupt
                // the fitted stride too.
                LOGW("PDR step implies %.2f m/s unscaled (swing=%.2fm/s^2, stepDt=%.2fs), exceeding the %.1f "
                     "m/s plausibility ceiling; treating as a misfire and skipping",
                     unscaledImpliedSpeed, swing, stepDt, kMaxPlausiblePdrSpeedMps);
            } else if (lastGoodGpsFixNs_ != 0 &&
                       static_cast<double>(monotonicNowNs() - lastGoodGpsFixNs_) / 1e9 <
                           kPdrSuppressionAfterGpsSeconds &&
                       !strideCalibrator_.calibrated()) {
                // GPS is present and PDR has not yet earned the right to
                // argue with it. Whether to defer turns on how trustworthy
                // PDR is, not on GPS being pristine: measured with GPS at
                // 1 Hz while walking, a *calibrated* PDR improves RMS
                // position error from 1.0 m to 0.5 m, while an uncalibrated
                // one degrades it to 6 m at a 15% stride error and 15 m at
                // 30%. So an uncalibrated PDR always yields to GPS, and a
                // calibrated one is allowed to help.
                //
                // The step still counts toward stride calibration below:
                // those GPS-anchored segments are exactly how the stride gets
                // fitted, so suppressing accumulation here would keep PDR
                // permanently untrustworthy for the gap it exists to cover.
                strideCalibrator_.addStepSwing(swingFactor);
            } else {
                Vector3 velocity = kalman_.velocity();
                // Not gated in either branch below: PDR exists specifically
                // to correct an already-diverged dead-reckoned estimate
                // during a GPS gap, so rejecting a correction for being "too
                // different" from the current (drifted) state would defeat
                // its purpose.
                if (haveHeading) {
                    // Preferred path: take direction from the gait itself and
                    // magnitude from the step model, so the whole velocity
                    // vector is built from independent evidence. Crucially
                    // this does NOT reuse the filter's own velocity
                    // direction, which is the drifted quantity -- reasserting
                    // it every step is a positive feedback loop on heading
                    // error (see heading_estimator.h).
                    Vector3 pdrVelocity{
                        impliedSpeed * std::sin(headingRad),
                        impliedSpeed * std::cos(headingRad),
                        velocity[2]};
                    // The across-track component of the velocity error is
                    // speed * sin(heading error), which at walking pace and
                    // a 10-degree heading is comparable to the speed error
                    // itself -- so the update must not claim the speed
                    // uncertainty alone, or the filter will absorb a
                    // confidently wrong direction.
                    Vector3 stdDev = pdrVelocityStdDev(impliedSpeed);
                    double acrossTrack = impliedSpeed * std::sin(headingStdDevRad);
                    stdDev[0] = std::max(stdDev[0], acrossTrack);
                    stdDev[1] = std::max(stdDev[1], acrossTrack);
                    kalman_.updateVelocity(pdrVelocity, stdDev, /*gate=*/false);
                } else {
                    // Fallback while the gait heading is unavailable (window
                    // still filling, motion too isotropic to read a direction
                    // from, or the 180-degree ambiguity never resolved
                    // because GPS never saw us moving): rescale the existing
                    // velocity, keeping its direction, but never by more than
                    // kMaxPdrVelocityRescaleFactor in one step -- see that
                    // constant for why an unbounded rescale produces position
                    // jumps rather than the correction it intends.
                    double horizontalSpeed =
                        std::sqrt(velocity[0] * velocity[0] + velocity[1] * velocity[1]);
                    if (horizontalSpeed >= kPdrMinDirectionSpeedMps) {
                        double scale = std::min(impliedSpeed / horizontalSpeed,
                                                kMaxPdrVelocityRescaleFactor);
                        Vector3 pdrVelocity{
                            velocity[0] * scale, velocity[1] * scale, velocity[2]};
                        // Sized against the speed actually being asserted,
                        // not the raw implied speed, so a clamped (partial)
                        // correction doesn't claim more confidence than it's
                        // entitled to.
                        double appliedSpeed = horizontalSpeed * scale;
                        kalman_.updateVelocity(
                            pdrVelocity, pdrVelocityStdDev(appliedSpeed), /*gate=*/false);
                    }
                }

                strideCalibrator_.addStepSwing(swingFactor);
            }
        }

        lastStepTimestampNs = stepTimestampNs;
        haveStepWindowSample = false;
    };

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
                    // The preferred source while it is delivering -- see
                    // kPlatformStepTrustSeconds. Always logged, whether or
                    // not it is the one driving PDR.
                    logger_.logStepEvent(event.timestamp, "platform");
                    ++diagPlatformStepCount_;
                    lastPlatformStepNs = event.timestamp;
                    handleStep(event.timestamp);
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

                    // Our own footfall detection, off the same |accel| stream
                    // the variance estimator below uses. Run before the
                    // haveState_ guard so the step count is meaningful even
                    // before the first GPS fix anchors the filter; the PDR
                    // correction itself still waits for state, and is applied
                    // further down once this sample has been folded into the
                    // swing window.
                    bool stepDetected = stepDetector_.addSample(event.timestamp, magnitude);
                    if (stepDetected) logger_.logStepEvent(event.timestamp, "accel");
                    // Drives PDR only while the platform sensor is silent, so
                    // the two can never both count the same footfall. Logged
                    // either way, so a session shows what both saw.
                    bool platformStepsFlowing =
                        lastPlatformStepNs != 0 &&
                        static_cast<double>(event.timestamp - lastPlatformStepNs) / 1e9 <
                            kPlatformStepTrustSeconds;
                    bool driveFromOurDetector = stepDetected && !platformStepsFlowing;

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
                        aboveVarianceThresholdSinceNs = 0;
                    } else {
                        // Leaving the stationary state is deliberately harder
                        // than entering it. A single variance spike is not
                        // evidence of walking: shifting grip, or glancing at
                        // the screen, briefly clears the threshold while its
                        // owner has not moved at all. Treating each of those
                        // as motion is what let false steps through -- on a
                        // logged 9 s standstill only 140 of 180 rows were
                        // flagged stationary, and the 4 spurious steps that
                        // drove the position 4.6 m landed in the 22% of rows
                        // that were not. Real walking clears the threshold
                        // continuously, so requiring it to persist costs
                        // nothing there.
                        if (aboveVarianceThresholdSinceNs == 0) {
                            aboveVarianceThresholdSinceNs = event.timestamp;
                        }
                        if (static_cast<double>(event.timestamp - aboveVarianceThresholdSinceNs) / 1e9 >=
                            kStationaryExitDurationSeconds) {
                            belowVarianceThresholdSinceNs = 0;
                        }
                    }

                    bool quiescentLongEnough = belowVarianceThresholdSinceNs != 0 &&
                        static_cast<double>(event.timestamp - belowVarianceThresholdSinceNs) / 1e9 >=
                            kStationaryMinDurationSeconds;
                    isQuiescent = quiescentLongEnough; // read by the GYROSCOPE case for ZARU

                    // Watchdog: accumulate non-quiescent time and complain if
                    // the step detector has been enabled yet silent throughout.
                    if (!quiescentLongEnough) {
                        if (movingSinceNs == 0) movingSinceNs = event.timestamp;
                        double movingFor = static_cast<double>(event.timestamp - movingSinceNs) / 1e9;
                        if (!warnedStepDetectorSilent && diagLastStepNs_ == 0 &&
                            movingFor >= kStepDetectorSilenceWarningSeconds) {
                            warnedStepDetectorSilent = true;
                            // Now a genuine anomaly rather than a
                            // configuration problem: this detector reads the
                            // same accelerometer stream that just reported
                            // motion, so sustained movement with no footfall
                            // means the motion isn't gait-shaped (a vehicle,
                            // say) or the threshold is wrong for how this
                            // device is being carried.
                            LOGW("No steps detected after %.0fs of detected motion, from %d "
                                 "accelerometer samples. PDR and stride calibration are idle; "
                                 "dead reckoning is running on the IMU alone. Platform "
                                 "TYPE_STEP_DETECTOR: %s, %d events.",
                                 movingFor, stepDetector_.stepCount(),
                                 diagPlatformStepSensorPresent_ ? "present" : "ABSENT",
                                 diagPlatformStepCount_);
                        }
                    } else {
                        movingSinceNs = 0;
                    }

                    // Mirror the stationary-detection inputs for diagnostics().
                    // These are the numbers that answer "why isn't ZUPT
                    // firing", which is otherwise unanswerable from outside.
                    diagAccelVariance_ = variance;
                    diagStationary_ = quiescentLongEnough;
                    diagNowNs_ = event.timestamp;
                    if (varianceDt > 0.0 && varianceDt < kMaxPlausibleDtSeconds) {
                        diagAccelSampleIntervalSeconds_ = varianceDt;
                    }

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

                        // After the window update above, so the swing this
                        // step is measured from includes the sample that
                        // completed it. handleStep resets the window, so the
                        // next step's swing starts accumulating cleanly from
                        // the following sample.
                        if (driveFromOurDetector) handleStep(event.timestamp);

                        double dt = lastAccelTimestampNs_ == 0
                            ? 0.0
                            : static_cast<double>(event.timestamp - lastAccelTimestampNs_) / 1e9;
                        lastAccelTimestampNs_ = event.timestamp;
                        if (dt > 0.0) {
                            warnIfGapSuggestsDroppedEvents(
                                "accelerometer", dt, accelNominalIntervalSeconds, event.timestamp, lastGapWarningNs);
                        }
                        if (dt > 0.0 && dt < kMaxPlausibleDtSeconds) {
                            kalman_.predict(accelReading, attitude_.rotationBodyToWorld(), dt,
                                             accelNoiseStdDevFromVariance(variance),
                                             kAccelBiasRandomWalkStdDev, kGravityMetersPerSecondSquared);
                        }

                        bool zuptDue = lastZuptTimestampNs == 0 ||
                            static_cast<double>(event.timestamp - lastZuptTimestampNs) / 1e9 >= kZuptIntervalSeconds;

                        // Deliberately NOT also requiring "no recent step".
                        // An earlier version blocked ZUPT for
                        // kStationaryMinDurationSeconds after any step
                        // detector event, which sounds prudent and is
                        // actively harmful: step detectors chatter when a
                        // phone is handled while its owner stands still, and
                        // a single false-positive step every 0.75 s vetoed
                        // ZUPT indefinitely -- velocity then never got zeroed
                        // and integrated straight into position error.
                        //
                        // It was also redundant. Sustained low accelerometer
                        // variance for kStationaryMinDurationSeconds cannot
                        // coexist with walking, since a real stride produces
                        // large swings well inside that window; the variance
                        // test already excludes the case the step guard was
                        // meant to catch, and does it from a signal that
                        // can't false-positive the same way.
                        if (quiescentLongEnough && zuptDue) {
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
                            diagLastZuptNs_ = event.timestamp;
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

                            // Reported (GPS-authoritative) position, so the
                            // logged lat/lon is directly comparable against
                            // gps_fix.csv and against what the UI shows.
                            Vector3 statePosition = reportedPosition();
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
                            // Body +Y expressed in world ENU is column 1 of
                            // the body-to-world rotation, so its heading is
                            // atan2(east, north) of that column.
                            const Matrix3& bodyToWorld = attitude_.rotationBodyToWorld();
                            record.deviceYawRad =
                                std::atan2(bodyToWorld[0][1], bodyToWorld[1][1]);
                            record.stepLengthScale = strideCalibrator_.scale();
                            record.baroActive = haveBaroCalibration_;
                            record.stationary = quiescentLongEnough;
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
