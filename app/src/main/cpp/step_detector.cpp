#include "step_detector.h"

#include <cmath>

namespace androidfilter {

namespace {
// A gap this long means samples went missing (or the sensor was just
// enabled). Feeding it to the exponential smoothers would give them an alpha
// near 1, snapping both the smoothed signal and the baseline onto the new
// sample -- and a snap can manufacture a threshold crossing that the actual
// motion never contained. Restarting is the honest response: a step that
// straddles a data gap is not observable, so none is reported.
constexpr double kMaxPlausibleGapSeconds = 0.5;

// Exponential smoothing coefficient for a time constant `tau` over an
// interval `dt`. Computed from the true exponential rather than a fixed
// per-sample alpha because the accelerometer's actual interval varies with
// device and load; a fixed alpha would silently change both filters'
// bandwidth with the sample rate.
double smoothingAlpha(double dt, double tau) {
    return 1.0 - std::exp(-dt / tau);
}
} // namespace

double StepDetector::thresholdMps2() const {
    double scaled = kThresholdFractionOfDeviation * meanAbsDeviation_;
    if (scaled < kMinThresholdMps2) return kMinThresholdMps2;
    if (scaled > kMaxThresholdMps2) return kMaxThresholdMps2;
    return scaled;
}

bool StepDetector::addSample(int64_t timestampNs, double magnitude) {
    if (!haveSample_) {
        haveSample_ = true;
        lastSampleNs_ = timestampNs;
        smoothed_ = magnitude;
        baseline_ = magnitude;
        meanAbsDeviation_ = 0.0;
        return false;
    }

    double dt = static_cast<double>(timestampNs - lastSampleNs_) / 1e9;
    lastSampleNs_ = timestampNs;
    // Duplicate or out-of-order timestamps carry no new information about
    // the passage of time, and a negative dt would invert the smoothers.
    if (dt <= 0.0) return false;
    if (dt > kMaxPlausibleGapSeconds) {
        smoothed_ = magnitude;
        baseline_ = magnitude;
        armed_ = false;
        return false;
    }

    smoothed_ += smoothingAlpha(dt, kSmoothingTimeConstantSeconds) * (magnitude - smoothed_);
    // Tracks the smoothed signal rather than the raw one: the baseline is
    // meant to follow gravity plus carry posture, and there is no reason to
    // feed it noise the peak detector has already removed.
    baseline_ += smoothingAlpha(dt, kBaselineTimeConstantSeconds) * (smoothed_ - baseline_);

    double deviation = smoothed_ - baseline_;
    // Updated from every sample, including those inside an excursion: this is
    // meant to measure the prevailing motion, and excluding the peaks would
    // bias it toward the quiet part of each stride.
    meanAbsDeviation_ +=
        smoothingAlpha(dt, kDeviationTimeConstantSeconds) * (std::fabs(deviation) - meanAbsDeviation_);
    double threshold = thresholdMps2();

    // A footfall is an excursion, not a level: require the signal to go above
    // the threshold and then come back below its negative. Requiring both
    // halves is what rejects a slow drift or a one-way bump -- either can
    // cross a single threshold, neither can cross both in sequence.
    if (!armed_) {
        if (deviation > threshold) {
            armed_ = true;
            armedAtNs_ = timestampNs;
        }
        return false;
    }

    // Too slow to be an impact. Handling a phone clears any threshold, but it
    // does so over seconds; disarming here is what keeps that from reading as
    // a stride. Disarm rather than reset, so a genuine step starting from
    // this elevated state still has to make its own upward crossing.
    if (static_cast<double>(timestampNs - armedAtNs_) / 1e9 > kMaxExcursionSeconds) {
        armed_ = false;
        return false;
    }

    if (deviation > -threshold) return false;

    armed_ = false;
    // The step is timestamped at the down-crossing, which trails the impact
    // peak slightly. That lag is essentially constant, so it cancels in the
    // step-to-step interval PDR actually uses to derive speed.
    if (lastStepNs_ != 0 &&
        static_cast<double>(timestampNs - lastStepNs_) / 1e9 < kMinStepIntervalSeconds) {
        // Too soon to be a separate footfall -- this is the same impact
        // ringing. Disarming (above) means the next genuine excursion still
        // has to re-arm, so a suppressed step cannot leave the detector
        // primed to fire on the very next dip.
        return false;
    }

    lastStepNs_ = timestampNs;
    ++stepCount_;
    return true;
}

void StepDetector::reset() {
    haveSample_ = false;
    lastSampleNs_ = 0;
    smoothed_ = 0.0;
    baseline_ = 0.0;
    meanAbsDeviation_ = 0.0;
    armed_ = false;
    armedAtNs_ = 0;
    lastStepNs_ = 0;
    stepCount_ = 0;
}

} // namespace androidfilter
