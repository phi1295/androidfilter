#pragma once

namespace androidfilter {

// Weinberg (2002) empirical step-length model: stepLength = K * (aMax -
// aMin)^(1/4), where aMax/aMin are the maximum and minimum vertical
// acceleration observed during a single step, in g's. Widely used in
// pedestrian dead reckoning because it needs no training data, only a
// per-user scale constant K (population-average default ~0.5m; a real
// per-user calibration would improve on this but isn't implemented here).
//
// `verticalAccelSwingMetersPerSecondSquared` is aMax - aMin in m/s^2 (this
// function does the g-unit conversion internally). The result is clamped
// to a plausible human stride range, since a bad accelerometer swing
// reading (e.g. a spurious step trigger) would otherwise produce nonsense
// via the fractional power.
double weinbergStepLengthMeters(double verticalAccelSwingMetersPerSecondSquared, double kConstant);

} // namespace androidfilter
