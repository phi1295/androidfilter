#include "heading_estimator.h"

#include <algorithm>
#include <cmath>

#include "linear_algebra.h" // wrapAngleToPi

namespace androidfilter {

namespace {

// The dominant axis must carry at least this many times the variance of the
// perpendicular one before the window is treated as having a real direction
// of travel. Walking's fore-aft acceleration substantially exceeds its
// lateral component, so a genuine walking window clears this comfortably;
// near-isotropic motion (fidgeting, riding in a vehicle, standing) does not
// and is rejected rather than yielding an arbitrary axis.
constexpr double kMinAnisotropyRatio = 2.0;

// ...and must itself exceed this much variance, so that stationary sensor
// noise -- which is near-isotropic but can still produce a nominally
// "dominant" axis by chance on a short window -- can't masquerade as a
// direction of travel. Walking horizontal acceleration swings on the order
// of 1-3 m/s^2, so its variance sits well above this floor.
constexpr double kMinDominantVariance = 0.10; // (m/s^2)^2

// Fraction of the window that must be filled before any estimate is
// produced. A partially-filled window is dominated by whatever fragment of
// a stride it happens to contain, which is not representative of the gait.
constexpr double kMinFillFraction = 0.5;

} // namespace

HeadingEstimator::HeadingEstimator(std::size_t windowCapacity)
    : capacity_(windowCapacity < 2 ? 2 : windowCapacity),
      east_(capacity_, 0.0),
      north_(capacity_, 0.0) {}

void HeadingEstimator::addSample(double eastAccel, double northAccel) {
    if (count_ == capacity_) {
        // Window is full: retire the sample this write is about to overwrite.
        double oldEast = east_[writeIndex_];
        double oldNorth = north_[writeIndex_];
        sumEast_ -= oldEast;
        sumNorth_ -= oldNorth;
        sumEastEast_ -= oldEast * oldEast;
        sumNorthNorth_ -= oldNorth * oldNorth;
        sumEastNorth_ -= oldEast * oldNorth;
    } else {
        ++count_;
    }

    east_[writeIndex_] = eastAccel;
    north_[writeIndex_] = northAccel;
    sumEast_ += eastAccel;
    sumNorth_ += northAccel;
    sumEastEast_ += eastAccel * eastAccel;
    sumNorthNorth_ += northAccel * northAccel;
    sumEastNorth_ += eastAccel * northAccel;

    writeIndex_ = (writeIndex_ + 1) % capacity_;
}

void HeadingEstimator::observeReferenceCourse(double courseRad) {
    lastHeadingRad_ = wrapAngleToPi(courseRad);
    haveResolvedHeading_ = true;
}

bool HeadingEstimator::computeHeading(double& headingRadOut) {
    if (count_ < 2) return false;
    if (static_cast<double>(count_) < kMinFillFraction * static_cast<double>(capacity_)) return false;

    // A direction can't be resolved from the principal axis alone (it's a
    // line, not a ray), and guessing risks being exactly 180 degrees wrong,
    // which is worse than reporting nothing. Bail before doing the work.
    if (!haveResolvedHeading_) return false;

    double n = static_cast<double>(count_);
    double meanEast = sumEast_ / n;
    double meanNorth = sumNorth_ / n;

    // Covariance matrix of the window, [[a, b], [b, c]].
    double a = sumEastEast_ / n - meanEast * meanEast;
    double c = sumNorthNorth_ / n - meanNorth * meanNorth;
    double b = sumEastNorth_ / n - meanEast * meanNorth;

    // Closed-form eigenvalues of a symmetric 2x2: the discriminant is
    // sqrt(((a-c)/2)^2 + b^2), guarded against a tiny negative from rounding.
    double halfTrace = 0.5 * (a + c);
    double discriminant = std::sqrt(std::max(0.0, 0.25 * (a - c) * (a - c) + b * b));
    double dominantVariance = halfTrace + discriminant;
    double perpendicularVariance = halfTrace - discriminant;

    if (dominantVariance < kMinDominantVariance) return false;
    // A perpendicular variance at/below zero means a perfectly degenerate
    // (rank-1) window: the axis is maximally dominant, so it passes rather
    // than dividing by ~zero.
    if (perpendicularVariance > 1e-12 &&
        dominantVariance / perpendicularVariance < kMinAnisotropyRatio) {
        return false;
    }

    // Eigenvector for the dominant eigenvalue. From (a - lambda)vE + b*vN = 0,
    // (b, lambda - a) is a solution; when b vanishes the covariance is
    // diagonal and the axis lies along whichever component carries more
    // variance.
    double axisEast;
    double axisNorth;
    if (std::fabs(b) > 1e-12) {
        axisEast = b;
        axisNorth = dominantVariance - a;
    } else if (a >= c) {
        axisEast = 1.0;
        axisNorth = 0.0;
    } else {
        axisEast = 0.0;
        axisNorth = 1.0;
    }

    // Same convention as the rest of the project: clockwise from north.
    double axisHeadingRad = std::atan2(axisEast, axisNorth);

    // Resolve which end of the axis is "forward" by taking whichever of the
    // two opposed candidates sits closer to the last resolved heading. At
    // step cadence, successive updates are far less than a quarter turn
    // apart even through a deliberate turn, so continuity tracks real
    // turning without ever flipping.
    double candidate = axisHeadingRad;
    double opposite = wrapAngleToPi(axisHeadingRad + M_PI);
    if (std::fabs(wrapAngleToPi(candidate - lastHeadingRad_)) >
        std::fabs(wrapAngleToPi(opposite - lastHeadingRad_))) {
        candidate = opposite;
    }

    lastHeadingRad_ = candidate;
    headingRadOut = candidate;
    return true;
}

void HeadingEstimator::reset() {
    std::fill(east_.begin(), east_.end(), 0.0);
    std::fill(north_.begin(), north_.end(), 0.0);
    writeIndex_ = 0;
    count_ = 0;
    sumEast_ = 0.0;
    sumNorth_ = 0.0;
    sumEastEast_ = 0.0;
    sumNorthNorth_ = 0.0;
    sumEastNorth_ = 0.0;
    haveResolvedHeading_ = false;
    lastHeadingRad_ = 0.0;
}

} // namespace androidfilter
