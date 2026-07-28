#pragma once

namespace androidfilter {

// The Weinberg (2002) swing factor: (aMax - aMin)^(1/4) in g's, the
// dimensionless "shape" of a step's vertical acceleration swing before any
// per-user step-length scaling (K) or safety clamping is applied. Exposed
// separately from weinbergStepLengthMeters so callers can calibrate K
// (e.g. against GPS-implied distance -- see SensorEngine::onGpsFix) without
// weinbergStepLengthMeters's clamping distorting that comparison: clamping
// after multiplying by a not-yet-calibrated K would behave differently
// than clamping after the real K, breaking the simple linear relationship
// a calibration needs.
double weinbergSwingFactor(double verticalAccelSwingMetersPerSecondSquared);

// Weinberg (2002) empirical step-length model: stepLength = K *
// weinbergSwingFactor(swing). Widely used in pedestrian dead reckoning
// because it needs no training data, only a per-user scale constant K
// (population-average default ~0.5m; SensorEngine refines this toward the
// actual user via GPS when available).
//
// `verticalAccelSwingMetersPerSecondSquared` is aMax - aMin in m/s^2 (this
// function does the g-unit conversion internally, via
// weinbergSwingFactor). The result is clamped to a plausible human stride
// range, since a bad accelerometer swing reading (e.g. a spurious step
// trigger) would otherwise produce nonsense via the fractional power.
double weinbergStepLengthMeters(double verticalAccelSwingMetersPerSecondSquared, double kConstant);

} // namespace androidfilter
