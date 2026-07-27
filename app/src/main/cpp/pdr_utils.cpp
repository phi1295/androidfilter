#include "pdr_utils.h"

#include <algorithm>
#include <cmath>

namespace androidfilter {

namespace {
constexpr double kGravityMetersPerSecondSquared = 9.80665;
constexpr double kMinStepLengthMeters = 0.2;
constexpr double kMaxStepLengthMeters = 2.0;
} // namespace

double weinbergStepLengthMeters(double verticalAccelSwingMetersPerSecondSquared, double kConstant) {
    double swingG = std::max(0.0, verticalAccelSwingMetersPerSecondSquared) / kGravityMetersPerSecondSquared;
    double stepLength = kConstant * std::pow(swingG, 0.25);
    return std::clamp(stepLength, kMinStepLengthMeters, kMaxStepLengthMeters);
}

} // namespace androidfilter
