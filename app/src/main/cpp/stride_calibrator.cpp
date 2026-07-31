#include "stride_calibrator.h"

#include <algorithm>
#include <cmath>

#include "linear_algebra.h" // wrapAngleToPi

namespace androidfilter {

void StrideCalibrator::addStepSwing(double swingFactor) {
    if (swingFactor <= 0.0) return;
    segmentRawSwing_ += swingFactor;
    ++segmentSteps_;

    // Running mean of the per-step swing, the fingerprint of how the phone is
    // currently being carried. Averaged over steps rather than seconds so the
    // window means the same thing at any cadence.
    if (recentSwingSteps_ == 0) {
        recentSwingMean_ = swingFactor;
    } else {
        recentSwingMean_ += (swingFactor - recentSwingMean_) / kSwingRegimeSteps;
    }
    if (recentSwingSteps_ < kSwingRegimeSteps) ++recentSwingSteps_;

    // Only meaningful once there is a fit to invalidate and enough steps for
    // the mean to be worth comparing.
    if (!calibrated_) return;
    if (recentSwingSteps_ < kSwingRegimeSteps) return;

    // A scale restored from a previous session arrives with no record of the
    // carry it was fitted in. Seeding it is already a bet that the carry is
    // unchanged, so adopt this session's opening regime as its reference --
    // otherwise calibrationSwingMean_ stays zero and carry-change detection
    // is silently disabled for exactly the sessions that start out trusting
    // a stale fit.
    if (calibrationSwingMean_ <= 0.0) {
        calibrationSwingMean_ = recentSwingMean_;
        return;
    }

    double ratio = recentSwingMean_ / calibrationSwingMean_;
    if (ratio < 1.0) ratio = 1.0 / ratio;
    if (ratio < kCarryChangeSwingRatio) {
        carryShiftSteps_ = 0;
        return;
    }
    // Momentary handling clears the ratio constantly; only a sustained shift
    // is a change of carry. See kCarryChangePersistenceSteps.
    if (++carryShiftSteps_ < kCarryChangePersistenceSteps) return;

    // The carry changed. Discard the fit and the evidence behind it, but keep
    // the new regime's running mean -- it is already measuring the carry that
    // the next fit will be made in, and throwing it away would just delay
    // detecting a second change.
    double newRegimeMean = recentSwingMean_;
    reset();
    recentSwingMean_ = newRegimeMean;
    recentSwingSteps_ = kSwingRegimeSteps;
    carryShiftSteps_ = 0;
}

void StrideCalibrator::startSegment(double east, double north, bool haveBearing) {
    segmentStartEast_ = east;
    segmentStartNorth_ = north;
    haveSegment_ = true;
    haveSegmentBearing_ = haveBearing;
    segmentRawSwing_ = 0.0;
    segmentSteps_ = 0;
}

bool StrideCalibrator::onFix(double east, double north, double horizontalAccuracyMeters,
                             bool haveBearing, double bearingRad) {
    if (!haveSegment_) {
        startSegment(east, north, haveBearing);
        if (haveBearing) segmentStartBearingRad_ = bearingRad;
        return false;
    }

    // Net turn since the segment began -- see kSegmentTurnThresholdRad for
    // why this is not accumulated fix to fix.
    double segmentTurnRad = 0.0;
    if (haveBearing) {
        if (haveSegmentBearing_) {
            segmentTurnRad = std::fabs(wrapAngleToPi(bearingRad - segmentStartBearingRad_));
        } else {
            // First bearing this segment has seen: it defines the reference,
            // and contributes no turn of its own.
            segmentStartBearingRad_ = bearingRad;
            haveSegmentBearing_ = true;
        }
    }

    double dx = east - segmentStartEast_;
    double dy = north - segmentStartNorth_;
    double segmentDistance = std::sqrt(dx * dx + dy * dy);

    // The turn is the segment boundary -- that is the whole point of the
    // scheme, and why no straight-line walking has to be requested. The
    // distance cap catches gradual curvature that never trips the turn
    // threshold on any single fix.
    bool turned = segmentTurnRad >= kSegmentTurnThresholdRad;
    bool capped = segmentDistance >= kMaxSegmentDistanceMeters;
    if (!turned && !capped) return false;

    double pdrDistance = segmentRawSwing_ * kStepLengthConstant;
    // Metres per step over the segment: the check that it was walked at all,
    // rather than driven. See kMaxPlausibleMetresPerStep.
    double metresPerStep = segmentSteps_ > 0
                               ? segmentDistance / static_cast<double>(segmentSteps_)
                               : kMaxPlausibleMetresPerStep + 1.0;
    bool accepted = segmentDistance >= kMinSegmentDistanceMeters &&
                    horizontalAccuracyMeters < kMaxHorizontalAccuracyMeters &&
                    pdrDistance > 1e-6 &&
                    metresPerStep >= kMinPlausibleMetresPerStep &&
                    metresPerStep <= kMaxPlausibleMetresPerStep;

    if (accepted) {
        sumPdrTimesGps_ += pdrDistance * segmentDistance;
        sumPdrSquared_ += pdrDistance * pdrDistance;
        totalDistanceMeters_ += segmentDistance;

        if (totalDistanceMeters_ >= kMinDistanceToApplyMeters && sumPdrSquared_ > 1e-9) {
            double fitted = sumPdrTimesGps_ / sumPdrSquared_;
            scale_ = std::clamp(fitted, kMinScale, kMaxScale);
            // A fit the clamp had to rescue is the model failing for this
            // carry, not a calibration -- see scalePinnedAtLimit().
            pinned_ = fitted <= kMinScale || fitted >= kMaxScale;
            calibrated_ = !pinned_ && totalDistanceMeters_ >= kMinDistanceForConfidenceMeters;
            // Snapshot the carry this fit belongs to, once, so a later
            // change can be recognised as one. Deliberately not refreshed on
            // every accepted segment: segments close every 15-60 m, so a
            // reference that followed them would track the very drift it is
            // meant to detect and the ratio would never open up.
            if (calibrated_ && calibrationSwingMean_ <= 0.0) {
                calibrationSwingMean_ = recentSwingMean_;
            }
        }
    }

    // A rejected segment is still a boundary: whatever made it unusable (a
    // stop, a poor fix, a turn taken in a few steps) has no bearing on the
    // next stretch of walking.
    startSegment(east, north, haveBearing);
    if (haveBearing) segmentStartBearingRad_ = bearingRad;
    return accepted;
}

void StrideCalibrator::seed(double scale, bool calibrated) {
    scale_ = std::clamp(scale, kMinScale, kMaxScale);
    calibrated_ = calibrated;
    pinned_ = false;
    // A restored scale carries no record of the carry it was fitted in, so
    // there is nothing to compare against yet. The first steps of this
    // session establish the regime, and calibrationSwingMean_ is adopted from
    // them below rather than left at zero, which would disable carry-change
    // detection for the whole session.
    calibrationSwingMean_ = 0.0;
    recentSwingMean_ = 0.0;
    recentSwingSteps_ = 0;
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
