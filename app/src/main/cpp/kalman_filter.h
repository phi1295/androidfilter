#pragma once

#include "linear_algebra.h"

namespace androidfilter {

// 6-state constant-acceleration Kalman filter for 3D position/velocity dead
// reckoning in a local East-North-Up (ENU) frame (meters, meters/second).
// State: [px, py, pz, vx, vy, vz].
//
// Acceleration is not part of the state; instead the caller (SensorEngine)
// feeds gravity-compensated, world-frame accelerometer readings in as a
// control input on every predict() call, so the accelerometer effectively
// drives the filter between the much slower absolute position/velocity
// corrections from GPS.
class KalmanFilter6D {
public:
    KalmanFilter6D();

    void reset(const Vector6& initialState, const Matrix6& initialCovariance);

    // Time update: propagates state using world-frame acceleration (gravity
    // already removed) as a control input, plus process noise sized by the
    // accelerometer's noise density (m/s^2 per sqrt(Hz), i.e. its 1-sigma
    // reading noise).
    void predict(const Vector3& worldAcceleration, double dtSeconds, double accelStdDev);

    // Measurement update with an absolute position fix (e.g. GPS), meters, ENU.
    void updatePosition(const Vector3& position, const Vector3& positionStdDev);

    // Measurement update with a velocity fix (e.g. GPS speed/bearing), m/s, ENU.
    void updateVelocity(const Vector3& velocity, const Vector3& velocityStdDev);

    // Measurement update for the Up axis alone (e.g. barometer-derived
    // altitude, GPS-anchored -- see SensorEngine), meters.
    void updateAltitude(double altitudeMeters, double altitudeStdDev);

    const Vector6& state() const { return x_; }
    const Matrix6& covariance() const { return P_; }

    Vector3 position() const { return {x_[0], x_[1], x_[2]}; }
    Vector3 velocity() const { return {x_[3], x_[4], x_[5]}; }

private:
    void updateGeneric3(const Vector3& z, const Vector3& stdDev, int stateOffset);
    void updateScalar(int stateIndex, double measurement, double stdDev);

    Vector6 x_{};
    Matrix6 P_{};
};

} // namespace androidfilter
