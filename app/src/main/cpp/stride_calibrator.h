#pragma once

namespace androidfilter {

// Fits the per-user stride scale that PDR's step-length model needs, from
// ordinary walking with GPS -- no special behaviour asked of the user.
//
// The difficulty is that the GPS side of the comparison is a straight-line
// displacement while the PDR side is an accumulated path length. Comparing
// them over a route that turns biases the fitted stride downwards: an
// L-shaped 50 m + 50 m walk covers 100 m of path but only 71 m of
// displacement, understating stride by 29%. Requiring the user to walk a long
// straight line to avoid that is not a reasonable thing to demand.
//
// So turns *define the segments* instead of disqualifying them. A segment
// ends when the direction of travel has swung past a threshold, which makes
// every segment straight by construction and its displacement a valid stand-in
// for its path length. Walking down a corridor, round a corner, and down the
// next produces usable segments by itself.
//
// Segments are then combined by least squares through the origin rather than
// each being applied on its own, so an individual segment only has to carry
// signal -- not be accurate alone -- and the estimate keeps sharpening with
// any further walking, from any route.
//
// Accuracy scales as roughly sigma / sqrt(segmentLength * totalDistance),
// where sigma is the error on a segment endpoint. Feeding *filtered*
// positions rather than raw fixes therefore matters a great deal: a metre or
// two of endpoint error instead of five is a direct multiplier on how much
// walking is needed to reach a given confidence.
class StrideCalibrator {
public:
    // Accumulates the unscaled Weinberg swing factor for steps taken since
    // the last fix. See pdr_utils.h -- this is the "shape" of the step before
    // any per-user scaling, which is precisely what is being fitted. Also
    // counts the step, so a segment can be checked against the distance it
    // covered -- see kMaxPlausibleMetresPerStep.
    void addStepSwing(double swingFactor);

    // Offers one GPS fix. `east`/`north` should be the *filtered* position
    // (see the accuracy note above). `bearingRad` is course over ground,
    // supplied only when moving fast enough for it to be meaningful --
    // `haveBearing` false simply means this fix contributes no turn
    // information. Returns true when this fix closed a segment that was
    // accepted as evidence.
    bool onFix(double east, double north, double horizontalAccuracyMeters,
               bool haveBearing, double bearingRad);

    // The fitted scale, multiplying the population-average step-length
    // constant. Stays at 1.0 until enough evidence has accumulated to move
    // it, and returns to 1.0 if the fit ends up pinned at a clamp -- see
    // scalePinnedAtLimit().
    double scale() const { return pinned_ ? 1.0 : scale_; }

    // The raw fitted value, clamped but without the pinned fallback. For
    // diagnostics and tests only; nothing in the filter should use it.
    double fittedScale() const { return scale_; }

    // Whether enough straight-segment distance has accumulated for `scale` to
    // be trusted -- which also governs how much confidence PDR may claim for
    // the speed it derives from it.
    bool calibrated() const { return calibrated_; }

    // Whether the least-squares fit wants a scale outside [kMinScale,
    // kMaxScale] and is being clamped to the limit.
    //
    // A pinned fit is not a calibration, it is the model failing. A real
    // logged walk pinned at 2.0 after 45 s, and because that still counted as
    // "calibrated", PDR was trusted to argue with GPS and drove the filter to
    // 14 m/s against a true 1.3 for the next 27 s.
    //
    // A pinned scale is also no longer *applied*: scale() falls back to the
    // population default while pinned. An earlier version returned the
    // clamped value, reasoning that a fit asking for more than the ceiling is
    // better served by the ceiling than by 1.0. That reasoning holds only if
    // the fit is honest and merely clipped, and the field disagreed -- a
    // scale driven to the 3.0 ceiling by non-walking segments put the step
    // length at 2.49 m against a stride the same walk measured at 0.77, and
    // cost 119 m over one GPS gap. A fit that wants a stride outside every
    // plausible human value is not a slightly-clipped truth; it is evidence
    // the input was wrong, and the population average is the safer answer.
    bool scalePinnedAtLimit() const { return pinned_; }

    // Mean per-step swing factor over the steps that produced the current
    // fit, and over recent steps. Their ratio is what detects a change of
    // carry position -- see kCarryChangeSwingRatio.
    double calibrationSwingMean() const { return calibrationSwingMean_; }
    double recentSwingMean() const { return recentSwingMean_; }

    // Straight-segment distance accepted as evidence so far, in metres.
    double totalDistanceMeters() const { return totalDistanceMeters_; }

    // Restores a scale fitted in an earlier session, weighted as though it
    // had been earned over the confidence threshold's worth of walking, so
    // further segments refine it rather than the first short one yanking it
    // around.
    void seed(double scale, bool calibrated);

    void reset();

    // Tuning, exposed so callers and tests can reason about the thresholds
    // rather than rediscovering them.
    // A segment closes when the direction of travel has changed by this much
    // *net*, measured from the bearing the segment started at.
    //
    // Net, not the sum of per-fix changes, which is what this used to
    // accumulate. GPS course jitters by a median of 3.4 degrees per fix while
    // walking in a straight line, so a running total of absolute changes
    // reaches 20 degrees in under three fixes -- roughly 4 m -- and closes a
    // segment that then fails kMinSegmentDistanceMeters and is discarded. It
    // was measuring noise, not turns: on a logged walk, 81 of 82 segments
    // closed on a "turn" while the walker went straight, 79 of 82 were thrown
    // away for being too short, and the median segment ran 5.8 m.
    //
    // Net change is immune to zero-mean jitter and still captures a real
    // turn, which by definition changes the bearing and keeps it changed.
    // Replayed across three logged walks it raises the accepted distance from
    // 36/19/165 m to 88/133/470 m -- the difference between never reaching
    // the confidence threshold and reaching it several times over.
    static constexpr double kSegmentTurnThresholdRad = 0.35;   // ~20 degrees closes a segment
    static constexpr double kMinSegmentDistanceMeters = 15.0;  // below this it's noise, not signal
    static constexpr double kMaxSegmentDistanceMeters = 60.0;  // bounds un-noticed curvature
    static constexpr double kMinDistanceToApplyMeters = 30.0;
    static constexpr double kMinDistanceForConfidenceMeters = 100.0;
    static constexpr double kMaxHorizontalAccuracyMeters = 15.0;

    // A segment is only evidence about a stride if it was actually *walked*.
    // Nothing else in this class checks that: a segment qualifies on
    // displacement, fix accuracy and a non-zero swing, all of which a car
    // journey satisfies. Travelling 17 km by road while the step detector
    // fires a handful of times gives a colossal
    // gpsDistance / pdrDistance ratio, and the fit runs to the ceiling.
    //
    // That is not hypothetical. After the filter had been running for a few
    // hours -- including a 17 km drive -- a walk began with the scale pinned
    // at 3.0, which puts the Weinberg step length at 2.49 m against a stride
    // the same walk measures at 0.77 m. Over a 133 s GPS gap PDR reported a
    // 326 m path for 156 m of real walking and ended 119 m out.
    //
    // Comparing the segment's own distance against the steps taken in it
    // rejects that outright: a vehicle covers tens of metres per step, a
    // walker well under two. The bounds are deliberately generous -- this is
    // a plausibility check on the *mode of travel*, not on the stride being
    // fitted, and squeezing them would start discarding the unusual gaits
    // the calibration exists to learn.
    static constexpr double kMinPlausibleMetresPerStep = 0.25;
    static constexpr double kMaxPlausibleMetresPerStep = 1.6;
    static constexpr double kMinScale = 0.5;
    // Raised from 2.0 once a real walk fitted 1.923 -- a legitimate value
    // that had all but reached the old ceiling. A phone held steady and
    // watched transmits so little of each footfall that the Weinberg
    // constant genuinely needs roughly doubling, and a bag would need more
    // still, so 2.0 was clamping honest fits rather than catching absurd
    // ones. 3.0 still bounds the nonsense (a scale that high means the swing
    // measurement has broken down, not that the stride is long) while
    // leaving damped carries room to fit.
    static constexpr double kMaxScale = 3.0;

    // A fitted stride is only valid for the carry position it was fitted in.
    // The Weinberg model reads step length from the vertical acceleration
    // swing, and how much of each footfall reaches the device varies
    // several-fold between a hand held steady, a swinging arm, a trouser
    // pocket and a bag. Moving the phone mid-walk therefore invalidates the
    // fit outright -- and silently, since nothing else about the signal
    // changes.
    //
    // The per-step swing factor is itself the fingerprint of the carry, so a
    // sustained shift in it is the detection. Because the factor is a fourth
    // root, it compresses hard: a 2.4x change in raw swing shows up as only
    // 1.25x here, which is why the threshold is set where it is. That is far
    // above ordinary step-to-step variation once averaged over
    // kSwingRegimeSteps, and comfortably below the gap between real carry
    // positions.
    //
    // On detection the fit is discarded rather than adjusted: there is no
    // way to map a scale from one carry onto another, and continuing to
    // apply a stale one is the failure this exists to prevent. PDR then
    // stands down to GPS until a fresh fit is earned.
    static constexpr double kCarryChangeSwingRatio = 1.25;
    static constexpr int kSwingRegimeSteps = 30; // averaging window, ~15 s of walking
    // How long the shift must persist before the fit is discarded.
    //
    // Without this, the detector thrashes for anyone who handles their phone
    // while walking -- which is the normal case, not an edge case. A logged
    // walk where the phone was deliberately turned and swung showed the
    // swing regime shifting past the ratio in 13 of 15 consecutive 20-second
    // windows, with a 22x dynamic range end to end. Resetting on each of
    // those would leave the stride permanently unfitted, so PDR would
    // permanently defer to GPS and have nothing calibrated for the gap it
    // exists to cover -- strictly worse than keeping a slightly stale fit.
    //
    // A genuine change of carry (into a pocket, out of a bag) persists;
    // gesturing with the phone does not. Requiring the shift to hold for
    // this many consecutive steps keeps the first and discards the second.
    static constexpr int kCarryChangePersistenceSteps = 40;
    // Must match kWeinbergStepLengthConstant in sensor_engine.cpp: the swing
    // factors fed in here are unscaled, so this converts them to metres.
    static constexpr double kStepLengthConstant = 0.5;

private:
    void startSegment(double east, double north, bool haveBearing);

    bool haveSegment_ = false;
    double segmentStartEast_ = 0.0;
    double segmentStartNorth_ = 0.0;
    bool haveSegmentBearing_ = false;
    // The bearing the current segment began at; the turn is measured against
    // this rather than accumulated fix to fix.
    double segmentStartBearingRad_ = 0.0;
    double segmentRawSwing_ = 0.0;
    int segmentSteps_ = 0;

    // Least squares through the origin: gpsDistance = scale * pdrDistance.
    double sumPdrTimesGps_ = 0.0;
    double sumPdrSquared_ = 0.0;
    double totalDistanceMeters_ = 0.0;

    double scale_ = 1.0;
    bool calibrated_ = false;
    bool pinned_ = false;

    // Carry-position tracking (see kCarryChangeSwingRatio).
    double recentSwingMean_ = 0.0;
    int recentSwingSteps_ = 0;
    double calibrationSwingMean_ = 0.0;
    // Consecutive steps for which the regime has sat past the ratio.
    int carryShiftSteps_ = 0;
};

} // namespace androidfilter
