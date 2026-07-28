#include "pdr_utils.h"

#include <algorithm>
#include <cmath>

namespace androidfilter {

namespace {
constexpr double kGravityMetersPerSecondSquared = 9.80665;
constexpr double kMinStepLengthMeters = 0.2;
constexpr double kMaxStepLengthMeters = 2.0;
} // namespace

double weinbergSwingFactor(double verticalAccelSwingMetersPerSecondSquared) {
    double swingG = std::max(0.0, verticalAccelSwingMetersPerSecondSquared) / kGravityMetersPerSecondSquared;
    return std::pow(swingG, 0.25);
}

double weinbergStepLengthMeters(double verticalAccelSwingMetersPerSecondSquared, double kConstant) {
    double stepLength = kConstant * weinbergSwingFactor(verticalAccelSwingMetersPerSecondSquared);
    return std::clamp(stepLength, kMinStepLengthMeters, kMaxStepLengthMeters);
}

} // namespace androidfilter
