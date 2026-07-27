#include "attitude_estimator.h"

namespace androidfilter {

AttitudeEstimator::AttitudeEstimator() : r_(identity3()) {}

void AttitudeEstimator::predict(const Vector3& gyroRadPerSec, double dtSeconds) {
    if (dtSeconds <= 0.0) return;

    // First-order integration of the rigid-body kinematics equation
    // dR/dt = R * skew(omega_body), then re-orthonormalize since the
    // linearization drifts away from a true rotation matrix over time.
    Matrix3 skew{{
        {0.0, -gyroRadPerSec[2], gyroRadPerSec[1]},
        {gyroRadPerSec[2], 0.0, -gyroRadPerSec[0]},
        {-gyroRadPerSec[1], gyroRadPerSec[0], 0.0}
    }};
    Matrix3 delta = scale(dtSeconds, multiply(r_, skew));
    r_ = orthonormalizeRows(add(r_, delta));
}

void AttitudeEstimator::correct(const Vector3& accelBody, const Vector3& magBody, double gain) {
    if (norm(accelBody) < 1e-6) return; // no usable gravity reference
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
