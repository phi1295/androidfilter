#pragma once

#include "linear_algebra.h"

namespace androidfilter {

// Direction-cosine-matrix complementary filter that tracks the rotation
// from the phone's body frame to a local East-North-Up world frame, by
// fusing the gyroscope (fast, drift-prone) with accelerometer + magnetometer
// (slow, absolute but noisy). Used to rotate body-frame accelerometer
// readings into the world frame and strip gravity before they drive the
// position Kalman filter.
class AttitudeEstimator {
public:
    AttitudeEstimator();

    // Integrates the gyroscope reading (rad/s, body frame) over dtSeconds.
    void predict(const Vector3& gyroRadPerSec, double dtSeconds);

    // Nudges the integrated orientation toward the absolute reference frame
    // derived from gravity + magnetic field. `gain` in (0,1] sets the
    // complementary filter's correction strength for this call; small values
    // (~0.01-0.05) trust the gyro more and reject brief accelerometer
    // disturbances (e.g. the phone itself accelerating) at the cost of
    // slower convergence toward the absolute reference. A no-op (the whole
    // call, including the accelerometer/roll-pitch part) if `magBody`'s
    // magnitude falls outside Earth's plausible field range -- see
    // attitude_estimator.cpp -- since that's a strong signal of local
    // magnetic interference the gyro should just coast through instead.
    void correct(const Vector3& accelBody, const Vector3& magBody, double gain);

    // Overwrites the tracked orientation directly, e.g. from a pre-fused
    // platform attitude source (Android's TYPE_ROTATION_VECTOR) instead of
    // this class's own predict()/correct() complementary filter. Callers
    // should pick one path or the other consistently per session -- mixing
    // both per sample isn't meaningful.
    void setRotationDirectly(const Matrix3& rotationBodyToWorld);

    // Rotates the tracked orientation about the world Up axis by `deltaRad`
    // (positive = "bearing-style" clockwise, matching GPS bearing/course),
    // leaving roll/pitch (i.e. which body direction currently maps to world
    // Up) exactly unchanged -- gravity already constrains those well, this
    // is for correcting yaw/heading bias specifically (e.g. from GPS
    // course-over-ground when moving; see SensorEngine::onGpsFix).
    void rotateYaw(double deltaRad);

    // Rotates a body-frame vector into the world (ENU) frame.
    Vector3 rotateToWorld(const Vector3& bodyVector) const;

    const Matrix3& rotationBodyToWorld() const { return r_; }

private:
    // Rows are the world-frame East/North/Up axes, each expressed in body
    // coordinates; rotateToWorld(v) = r_ * v.
    Matrix3 r_;
};

} // namespace androidfilter
