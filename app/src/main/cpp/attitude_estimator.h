#pragma once

#include "linear_algebra.h"

namespace androidfilter {

// Direction-cosine-matrix complementary filter that tracks the rotation
// from the phone's body frame to a local East-North-Up world frame, by
// fusing the gyroscope (fast, drift-prone) with accelerometer + magnetometer
// (slow, absolute but noisy). Used to rotate body-frame accelerometer
// readings into the world frame and strip gravity before they drive the
// position Kalman filter.
//
// Also tracks its own gyroscope bias estimate, subtracted internally
// before every integration: while the device is confirmed stationary (see
// updateGyroBias), the true angular velocity is known to be zero, so any
// nonzero reading in that window *is* bias. This matters most precisely
// when the accel+mag correction itself is untrustworthy -- a sustained
// environmental magnetic disturbance that still passes the plausibility
// gate, or a long indoor stretch before hard-iron calibration has
// converged -- since gyro bias would otherwise be the only remaining
// unchecked drift source for heading.
class AttitudeEstimator {
public:
    AttitudeEstimator();

    // Integrates the gyroscope reading (rad/s, body frame) over dtSeconds.
    // Internally subtracts the current gyro bias estimate first.
    void predict(const Vector3& gyroRadPerSec, double dtSeconds);

    // Nudges the gyro bias estimate toward `gyroReadingWhileStationary`.
    // Call only when the device is confirmed stationary by some independent
    // signal (e.g. the accelerometer-magnitude quiescence detector already
    // used for ZUPT) -- true angular velocity is then known to be zero, so
    // whatever this reading is *is* bias. Blended via `gain`, not snapped,
    // to reject brief false-stationary detections or noise spikes.
    void updateGyroBias(const Vector3& gyroReadingWhileStationary, double gain);

    Vector3 gyroBias() const { return gyroBias_; }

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
    Vector3 gyroBias_{0.0, 0.0, 0.0};
};

} // namespace androidfilter
