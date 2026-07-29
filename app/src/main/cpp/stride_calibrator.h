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
    // any per-user scaling, which is precisely what is being fitted.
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
    // constant. Stays at 1.0 until enough evidence has accumulated to move it.
    double scale() const { return scale_; }

    // Whether enough straight-segment distance has accumulated for `scale` to
    // be trusted -- which also governs how much confidence PDR may claim for
    // the speed it derives from it.
    bool calibrated() const { return calibrated_; }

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
    static constexpr double kSegmentTurnThresholdRad = 0.35;   // ~20 degrees closes a segment
    static constexpr double kMinSegmentDistanceMeters = 15.0;  // below this it's noise, not signal
    static constexpr double kMaxSegmentDistanceMeters = 60.0;  // bounds un-noticed curvature
    static constexpr double kMinDistanceToApplyMeters = 30.0;
    static constexpr double kMinDistanceForConfidenceMeters = 100.0;
    static constexpr double kMaxHorizontalAccuracyMeters = 15.0;
    static constexpr double kMinScale = 0.5;
    static constexpr double kMaxScale = 2.0;
    // Must match kWeinbergStepLengthConstant in sensor_engine.cpp: the swing
    // factors fed in here are unscaled, so this converts them to metres.
    static constexpr double kStepLengthConstant = 0.5;

private:
    void startSegment(double east, double north, bool haveBearing);

    bool haveSegment_ = false;
    double segmentStartEast_ = 0.0;
    double segmentStartNorth_ = 0.0;
    bool haveSegmentBearing_ = false;
    double segmentLastBearingRad_ = 0.0;
    double segmentTurnRad_ = 0.0;
    double segmentRawSwing_ = 0.0;

    // Least squares through the origin: gpsDistance = scale * pdrDistance.
    double sumPdrTimesGps_ = 0.0;
    double sumPdrSquared_ = 0.0;
    double totalDistanceMeters_ = 0.0;

    double scale_ = 1.0;
    bool calibrated_ = false;
};

} // namespace androidfilter
