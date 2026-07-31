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

    // Watched whether or not it is learned from: a cluster of large residuals
    // means the carry angle changed, and a walker shifting their grip while
    // turning would otherwise hide in the skipped window.
    if (observations_ > 0) {
        double residual = std::fabs(wrapAngleToPi(observed - offsetRad_));
        recentDisagreements_ = (recentDisagreements_ << 1) |
                               (residual > kDiscreditingDisagreementRad ? 1u : 0u);
        recentDisagreements_ &= (1u << kDisagreementWindow) - 1u;
        int disagreements = 0;
        for (unsigned bits = recentDisagreements_; bits != 0; bits >>= 1) {
            disagreements += static_cast<int>(bits & 1u);
        }
        if (disagreements >= kDisagreementsToDiscredit) {
            // The old offset described a grip the walker no longer has, so
            // easing towards the new one would spend the next twenty
            // observations averaging two unrelated angles. Restart from the
            // observation that proved it wrong instead, and go back to
            // declining until the fresh estimate has earned its confidence.
            offsetRad_ = observed;
            spreadRad_ = 0.0;
            observations_ = 1;
            recentDisagreements_ = 0;
            return;
        }
    }

    if (turning) return;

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
    // Tracked on the same schedule as the offset so the two describe the same
    // stretch of walking -- see spreadRad() for why this stays a smooth
    // average rather than a fast-attack envelope.
    spreadRad_ += alpha * (std::fabs(error) - spreadRad_);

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
    recentDisagreements_ = 0;
}

} // namespace androidfilter
