#pragma once

#include "linear_algebra.h"

namespace androidfilter {

// Opportunistic hard-iron magnetometer calibration: tracks the running
// min/max of each raw magnetometer axis as the device naturally rotates
// through different orientations during use, and estimates the hard-iron
// bias as the midpoint of that range per axis -- a standard, simple
// technique. Does not correct soft-iron distortion (which would need a
// full ellipsoid fit) or environmental/external magnetic disturbances
// (a building's steel frame, a specific room's rebar) -- only the
// device's own fixed offset (from its speaker magnet, camera actuator,
// etc.), which would otherwise persist as a "stable but wrong" heading
// bias for as long as a session runs.
//
// Readings far outside Earth's plausible field magnitude are ignored, so a
// single acute disturbance (a speaker magnet, an elevator) can't
// permanently poison the range -- unlike an average, min/max can never
// "forget" an outlier once recorded.
//
// Accuracy depends entirely on how much of its orientation range the
// device has actually rotated through since the estimate started; with
// little rotation the estimate stays near zero -- a safe no-op, not
// harmful, just not useful yet.
class MagnetometerCalibrator {
public:
    MagnetometerCalibrator();

    // Feeds one raw magnetometer reading (uT) into the running min/max
    // tracker. Silently ignored if its magnitude looks implausible for
    // Earth's field.
    void observe(const Vector3& rawMagBody);

    // The current hard-iron bias estimate (uT): subtract this from a raw
    // reading to get a calibrated one. Zero until the first plausible
    // sample is observed.
    Vector3 biasEstimate() const;

    // Convenience: rawMagBody - biasEstimate().
    Vector3 apply(const Vector3& rawMagBody) const;

private:
    Vector3 minObserved_{0.0, 0.0, 0.0};
    Vector3 maxObserved_{0.0, 0.0, 0.0};
    bool haveSample_ = false;
};

} // namespace androidfilter
