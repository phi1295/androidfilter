#pragma once

#include <cstdint>

namespace androidfilter {

// Detects footfalls directly from accelerometer magnitude, so PDR does not
// depend on the platform's TYPE_STEP_DETECTOR.
//
// That dependency turned out to be untenable. TYPE_STEP_DETECTOR is gated
// behind ACTIVITY_RECOGNITION on Android 10+, and it is implemented in vendor
// sensor-hub firmware, so it can also be absent or inert for reasons an app
// cannot observe. Every one of those failures looks identical from here, and
// all of them are *silent*: the sensor enumerates, getDefaultSensor returns
// it, enabling it succeeds, and no events ever arrive -- which takes PDR and
// stride calibration offline while every other signal claims the sensor is
// healthy. Three logged walks on a stock Pixel, two of them with the
// permission granted, produced zero step events across ~19 minutes of
// confirmed walking. Chasing the cause is not worth it when the signal is
// already in hand.
//
// The signal itself is not hard to work with: walking modulates |accel|
// around gravity by roughly 2-4 m/s^2 at 1.5-2.5 Hz, which a hysteresis peak
// detector picks out reliably regardless of how the phone is carried (the
// magnitude is orientation-independent, so pocket vs hand vs bag does not
// change the algorithm).
//
// Deliberately magnitude-based rather than vertical-axis based: using the
// world-frame vertical component would make step detection depend on the
// attitude estimate, and a heading/tilt error would then corrupt the one
// signal PDR needs to stay independent of it.
class StepDetector {
public:
    // Feeds one accelerometer sample. `magnitude` is |accel| in m/s^2 (raw,
    // gravity included). Returns true when this sample completes a step.
    bool addSample(int64_t timestampNs, double magnitude);

    // Steps detected since construction or the last reset().
    int stepCount() const { return stepCount_; }

    // Timestamp of the most recent detected step, or 0 if none.
    int64_t lastStepTimestampNs() const { return lastStepNs_; }

    void reset();

    // The detection threshold adapts to how strongly this phone is currently
    // being shaken, as a fraction of the signal's own mean absolute deviation
    // from baseline. A fixed absolute threshold does not survive contact with
    // real carry positions: the swing reaching the device varies several-fold
    // between a hand, a trouser pocket, and a bag, and a threshold set for one
    // either misses the others entirely or fires on their noise. Simulated
    // against a damped carry, a fixed 0.8 m/s^2 threshold detected *zero*
    // steps across three minutes of walking.
    //
    // For a roughly sinusoidal gait of amplitude A the mean absolute
    // deviation is about 0.64A, so this puts the threshold near 0.38A --
    // comfortably inside each cycle, far from its extremes.
    static constexpr double kThresholdFractionOfDeviation = 0.6;
    // Floor, so that a device sitting still cannot adapt its way down onto
    // its own noise.
    //
    // Set from the *smoothed* signal, not the raw one, which is what an
    // earlier 0.35 got wrong. A stationary phone shows ~0.05 m/s^2 of raw
    // noise, but the kSmoothingTimeConstantSeconds low-pass already cuts
    // that by roughly six-fold before the threshold ever sees it, so 0.35
    // was around twenty times higher than it needed to be -- and that
    // mattered, because the swing reaching a phone held steady in front of
    // its owner and watched while walking (the way this app is actually
    // tested, and the most damped carry there is) does not clear it at all.
    // Simulated at that carry, a 0.35 floor detected zero steps across three
    // minutes of walking; 0.18 detects them within 1%.
    //
    // The floor was swept rather than argued: from 0.35 down to 0.08, ten
    // minutes of simulated stationary noise produced no false step at any
    // value, at sensor noise from 0.03 to 0.25 m/s^2 -- the smoothing, not
    // the floor, is what rejects a still phone. 0.18 keeps a wide margin
    // over the highest of those while detecting every carry position tested.
    static constexpr double kMinThresholdMps2 = 0.18;
    // Ceiling, so a violent transient (a drop, a car door) cannot raise the
    // threshold so far that ordinary walking stops registering afterwards.
    static constexpr double kMaxThresholdMps2 = 2.0;
    // Averaging window for that deviation estimate. Long relative to a stride
    // so it measures the prevailing motion rather than tracking within a
    // single step, short enough to follow a change of carry position.
    static constexpr double kDeviationTimeConstantSeconds = 3.0;

    // Rejects double-triggering on a single footfall's acceleration ringing.
    // 0.25 s allows up to 4 steps/second, comfortably above a sprint cadence.
    static constexpr double kMinStepIntervalSeconds = 0.25;
    // Longest an excursion may take from its upward crossing to its downward
    // one and still count as a footfall. This is what separates a step from
    // slow handling: picking a phone up and setting it down swings |accel| by
    // several m/s^2 -- easily past any threshold -- but over seconds, not the
    // fraction of a second an impact takes. Without this bound, simulated
    // handling at 0.15 Hz produced 18 false steps in two minutes. At 0.6 s
    // the bound still admits cadences down to roughly 0.8 steps/second, well
    // below any real walk.
    static constexpr double kMaxExcursionSeconds = 0.6;

    // Smoothing applied to |accel| before peak detection: short enough to
    // preserve the footfall peak, long enough to suppress sensor noise.
    static constexpr double kSmoothingTimeConstantSeconds = 0.05;
    // Tracks the gravity baseline. Much slower than a stride so the baseline
    // does not chase the very peaks being detected, but fast enough to follow
    // a change in carry position.
    static constexpr double kBaselineTimeConstantSeconds = 2.0;

    // The threshold currently in force, in m/s^2. Exposed for diagnostics and
    // tests; it moves with the carry position.
    double thresholdMps2() const;

private:
    bool haveSample_ = false;
    int64_t lastSampleNs_ = 0;
    double smoothed_ = 0.0;
    double baseline_ = 0.0;
    // Smoothed |smoothed_ - baseline_|, the scale the threshold adapts to.
    double meanAbsDeviation_ = 0.0;
    // True once the signal has risen above the threshold and is awaiting the
    // corresponding fall -- the pair is what makes a step, so noise that only
    // crosses one way never counts.
    bool armed_ = false;
    // When the current excursion armed, for the kMaxExcursionSeconds bound.
    int64_t armedAtNs_ = 0;
    int64_t lastStepNs_ = 0;
    int stepCount_ = 0;
};

} // namespace androidfilter
