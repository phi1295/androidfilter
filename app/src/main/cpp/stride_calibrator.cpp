#include "stride_calibrator.h"

#include <algorithm>
#include <cmath>

#include "linear_algebra.h" // wrapAngleToPi

namespace androidfilter {

void StrideCalibrator::addStepSwing(double swingFactor) {
    if (swingFactor > 0.0) segmentRawSwing_ += swingFactor;
}

void StrideCalibrator::startSegment(double east, double north, bool haveBearing) {
    segmentStartEast_ = east;
    segmentStartNorth_ = north;
    haveSegment_ = true;
    haveSegmentBearing_ = haveBearing;
    segmentTurnRad_ = 0.0;
    segmentRawSwing_ = 0.0;
}

bool StrideCalibrator::onFix(double east, double north, double horizontalAccuracyMeters,
                             bool haveBearing, double bearingRad) {
    if (!haveSegment_) {
        startSegment(east, north, haveBearing);
        if (haveBearing) segmentLastBearingRad_ = bearingRad;
        return false;
    }

    if (haveBearing) {
        if (haveSegmentBearing_) {
            segmentTurnRad_ += std::fabs(wrapAngleToPi(bearingRad - segmentLastBearingRad_));
        }
        segmentLastBearingRad_ = bearingRad;
        haveSegmentBearing_ = true;
    }

    double dx = east - segmentStartEast_;
    double dy = north - segmentStartNorth_;
    double segmentDistance = std::sqrt(dx * dx + dy * dy);

    // The turn is the segment boundary -- that is the whole point of the
    // scheme, and why no straight-line walking has to be requested. The
    // distance cap catches gradual curvature that never trips the turn
    // threshold on any single fix.
    bool turned = segmentTurnRad_ >= kSegmentTurnThresholdRad;
    bool capped = segmentDistance >= kMaxSegmentDistanceMeters;
    if (!turned && !capped) return false;

    double pdrDistance = segmentRawSwing_ * kStepLengthConstant;
    bool accepted = segmentDistance >= kMinSegmentDistanceMeters &&
                    horizontalAccuracyMeters < kMaxHorizontalAccuracyMeters &&
                    pdrDistance > 1e-6;

    if (accepted) {
        sumPdrTimesGps_ += pdrDistance * segmentDistance;
        sumPdrSquared_ += pdrDistance * pdrDistance;
        totalDistanceMeters_ += segmentDistance;

        if (totalDistanceMeters_ >= kMinDistanceToApplyMeters && sumPdrSquared_ > 1e-9) {
            scale_ = std::clamp(sumPdrTimesGps_ / sumPdrSquared_, kMinScale, kMaxScale);
            if (totalDistanceMeters_ >= kMinDistanceForConfidenceMeters) calibrated_ = true;
        }
    }

    // A rejected segment is still a boundary: whatever made it unusable (a
    // stop, a poor fix, a turn taken in a few steps) has no bearing on the
    // next stretch of walking.
    startSegment(east, north, haveBearing);
    if (haveBearing) segmentLastBearingRad_ = bearingRad;
    return accepted;
}

void StrideCalibrator::seed(double scale, bool calibrated) {
    scale_ = std::clamp(scale, kMinScale, kMaxScale);
    calibrated_ = calibrated;
    if (calibrated) {
        // Weight the restored value as though it had been fitted over the
        // confidence threshold's worth of walking, so new segments refine it
        // instead of replacing it outright.
        double impliedPdrDistance = kMinDistanceForConfidenceMeters / scale_;
        sumPdrSquared_ = impliedPdrDistance * impliedPdrDistance;
        sumPdrTimesGps_ = sumPdrSquared_ * scale_;
        totalDistanceMeters_ = kMinDistanceForConfidenceMeters;
    } else {
        sumPdrSquared_ = 0.0;
        sumPdrTimesGps_ = 0.0;
        totalDistanceMeters_ = 0.0;
    }
}

void StrideCalibrator::reset() {
    *this = StrideCalibrator();
}

} // namespace androidfilter
