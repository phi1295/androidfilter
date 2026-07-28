#include "magnetometer_calibrator.h"

#include <algorithm>

namespace androidfilter {

namespace {
// Same plausible-Earth-field-magnitude bounds as
// AttitudeEstimator::correct() (duplicated rather than shared across a
// header, consistent with how similar small physics constants are
// duplicated per-file elsewhere in this codebase): wide enough to admit an
// uncalibrated baseline shift, tight enough to reject gross disturbances
// that would otherwise permanently poison the min/max range.
constexpr double kMinPlausibleMagneticFieldMicroTesla = 15.0;
constexpr double kMaxPlausibleMagneticFieldMicroTesla = 90.0;
} // namespace

MagnetometerCalibrator::MagnetometerCalibrator() = default;

void MagnetometerCalibrator::observe(const Vector3& rawMagBody) {
    double magnitude = norm(rawMagBody);
    if (magnitude < kMinPlausibleMagneticFieldMicroTesla || magnitude > kMaxPlausibleMagneticFieldMicroTesla) {
        return; // looks like acute local interference; don't let it poison the range permanently
    }

    if (!haveSample_) {
        minObserved_ = rawMagBody;
        maxObserved_ = rawMagBody;
        haveSample_ = true;
        return;
    }

    for (int i = 0; i < 3; ++i) {
        minObserved_[i] = std::min(minObserved_[i], rawMagBody[i]);
        maxObserved_[i] = std::max(maxObserved_[i], rawMagBody[i]);
    }
}

Vector3 MagnetometerCalibrator::biasEstimate() const {
    if (!haveSample_) return {0.0, 0.0, 0.0};
    return {
        (minObserved_[0] + maxObserved_[0]) / 2.0,
        (minObserved_[1] + maxObserved_[1]) / 2.0,
        (minObserved_[2] + maxObserved_[2]) / 2.0
    };
}

Vector3 MagnetometerCalibrator::apply(const Vector3& rawMagBody) const {
    return rawMagBody - biasEstimate();
}

} // namespace androidfilter
