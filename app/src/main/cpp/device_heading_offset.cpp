#include "device_heading_offset.h"

#include <cmath>

#include "linear_algebra.h" // wrapAngleToPi

namespace androidfilter {

void DeviceHeadingOffset::observe(double deviceYawRad, double courseRad) {
    // Mid-turn observations pair an averaged course with an instantaneous
    // yaw and describe the turn rather than the carry angle -- see
    // kMaxCourseChangeForObservationRad.
    bool turning = havePreviousCourse_ &&
                   std::fabs(wrapAngleToPi(courseRad - previousCourseRad_)) >
                       kMaxCourseChangeForObservationRad;
    previousCourseRad_ = courseRad;
    havePreviousCourse_ = true;

    double observed = wrapAngleToPi(deviceYawRad - courseRad);

    if (turning) {
        // Not learned from, but still watched: a disagreement no turn rate
        // can explain means the carry angle changed, and waiting for the turn
        // to finish before noticing is exactly the window in which a wrong
        // heading is applied. See kDiscreditingDisagreementRad.
        if (observations_ > 0) {
            double residual = std::fabs(wrapAngleToPi(observed - offsetRad_));
            if (residual > kDiscreditingDisagreementRad && residual > spreadRad_) {
                spreadRad_ = residual;
            }
        }
        return;
    }

    if (observations_ == 0) {
        offsetRad_ = observed;
        spreadRad_ = 0.0;
        observations_ = 1;
        return;
    }

    // Averaged as an angle, not a number: the offset can sit near +/-180
    // degrees, where a plain running mean of the raw values would average two
    // nearly-identical headings into one pointing the opposite way. Working
    // on the wrapped *error* from the current estimate keeps every update
    // local and avoids the wrap entirely.
    double error = wrapAngleToPi(observed - offsetRad_);
    double alpha = 1.0 - std::exp(-1.0 / kOffsetTimeConstantObservations);
    offsetRad_ = wrapAngleToPi(offsetRad_ + alpha * error);
    // Fast attack, slow decay: a single disagreeing observation raises this
    // at once, while it only settles back over kOffsetTimeConstantObservations
    // of agreement. Averaging both directions equally makes the confidence
    // signal lag the corruption it exists to detect -- see spreadRad().
    double absError = std::fabs(error);
    if (absError > spreadRad_) {
        spreadRad_ = absError;
    } else {
        spreadRad_ += alpha * (absError - spreadRad_);
    }

    if (observations_ < kMinObservations) ++observations_;
}

double DeviceHeadingOffset::headingRad(double deviceYawRad) const {
    return wrapAngleToPi(deviceYawRad - offsetRad_);
}

bool DeviceHeadingOffset::confident() const {
    return observations_ >= kMinObservations && spreadRad_ <= kMaxUsableSpreadRad;
}

void DeviceHeadingOffset::reset() {
    offsetRad_ = 0.0;
    spreadRad_ = 0.0;
    observations_ = 0;
    havePreviousCourse_ = false;
    previousCourseRad_ = 0.0;
}

} // namespace androidfilter
