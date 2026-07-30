#include "device_heading_offset.h"

#include <cmath>

#include "linear_algebra.h" // wrapAngleToPi

namespace androidfilter {

void DeviceHeadingOffset::observe(double deviceYawRad, double courseRad) {
    double observed = wrapAngleToPi(deviceYawRad - courseRad);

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
    // stretch of walking. This is what tells a caller whether the phone is
    // being held steadily enough for one offset to mean anything.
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
}

} // namespace androidfilter
