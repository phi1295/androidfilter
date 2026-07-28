#include "attitude_estimator.h"

#include <cmath>

namespace androidfilter {

namespace {
// Earth's magnetic field strength is roughly 25-65 uT globally (weakest
// near the equator/South Atlantic Anomaly, strongest near the magnetic
// poles). These bounds are deliberately wider than that -- this class does
// no hard/soft-iron calibration, so an uncalibrated reading's *baseline*
// magnitude can already be shifted somewhat even with no local
// interference at all; the goal here is only to catch genuinely gross
// disturbances (being right next to a speaker magnet, a steel desk, an
// elevator), not to substitute for real calibration.
constexpr double kMinPlausibleMagneticFieldMicroTesla = 15.0;
constexpr double kMaxPlausibleMagneticFieldMicroTesla = 90.0;
} // namespace

AttitudeEstimator::AttitudeEstimator() : r_(identity3()) {}

void AttitudeEstimator::predict(const Vector3& gyroRadPerSec, double dtSeconds) {
    if (dtSeconds <= 0.0) return;

    Vector3 correctedGyro = gyroRadPerSec - gyroBias_;

    // First-order integration of the rigid-body kinematics equation
    // dR/dt = R * skew(omega_body), then re-orthonormalize since the
    // linearization drifts away from a true rotation matrix over time.
    Matrix3 skew{{
        {0.0, -correctedGyro[2], correctedGyro[1]},
        {correctedGyro[2], 0.0, -correctedGyro[0]},
        {-correctedGyro[1], correctedGyro[0], 0.0}
    }};
    Matrix3 delta = scale(dtSeconds, multiply(r_, skew));
    r_ = orthonormalizeRows(add(r_, delta));
}

void AttitudeEstimator::updateGyroBias(const Vector3& gyroReadingWhileStationary, double gain) {
    gyroBias_ = gyroBias_ + gain * (gyroReadingWhileStationary - gyroBias_);
}

void AttitudeEstimator::correct(const Vector3& accelBody, const Vector3& magBody, double gain) {
    if (norm(accelBody) < 1e-6) return; // no usable gravity reference

    double magMagnitude = norm(magBody);
    if (magMagnitude < kMinPlausibleMagneticFieldMicroTesla || magMagnitude > kMaxPlausibleMagneticFieldMicroTesla) {
        return; // looks like local magnetic interference, not Earth's field; coast on gyro instead
    }

    Vector3 up = normalized(accelBody);

    // East = normalize(mag x up): the component of the magnetic field
    // perpendicular to gravity, rotated 90 degrees. Degenerate if the
    // magnetometer reading is (anti)parallel to gravity.
    Vector3 eastRaw = cross(magBody, up);
    if (norm(eastRaw) < 1e-6) return;
    Vector3 east = normalized(eastRaw);

    Vector3 north = cross(up, east);

    Matrix3 reference{{
        {east[0], east[1], east[2]},
        {north[0], north[1], north[2]},
        {up[0], up[1], up[2]}
    }};

    Matrix3 blended = add(scale(1.0 - gain, r_), scale(gain, reference));
    r_ = orthonormalizeRows(blended);
}

void AttitudeEstimator::rotateYaw(double deltaRad) {
    // Left-multiplying by a rotation about the world Up axis re-rotates the
    // *output* (world-frame) side of r_'s mapping, which leaves r_'s Up row
    // completely unchanged: for any body vector v, ((correction * r_) * v)
    // has the same Up/Z component as (r_ * v), since a rotation about Z
    // never touches a vector's Z component. Everything else (East/North)
    // does rotate, by deltaRad -- that's the correction.
    //
    // The sign here matches "bearing" convention (clockwise from North,
    // i.e. heading = atan2(east, north)) rather than the standard
    // mathematical CCW-about-Z convention, so that
    // rotateYaw(bearingRad - currentHeadingRad) moves the estimate directly
    // toward bearingRad -- see SensorEngine::onGpsFix, the only caller.
    double c = std::cos(deltaRad);
    double s = std::sin(deltaRad);
    Matrix3 correction{{
        {c, s, 0.0},
        {-s, c, 0.0},
        {0.0, 0.0, 1.0}
    }};
    r_ = orthonormalizeRows(multiply(correction, r_));
}

void AttitudeEstimator::setRotationDirectly(const Matrix3& rotationBodyToWorld) {
    // Defensive re-orthonormalization: a platform-supplied rotation matrix
    // (converted from a quaternion that's only approximately unit length)
    // may not be perfectly orthonormal.
    r_ = orthonormalizeRows(rotationBodyToWorld);
}

Vector3 AttitudeEstimator::rotateToWorld(const Vector3& bodyVector) const {
    return multiply(r_, bodyVector);
}

} // namespace androidfilter
