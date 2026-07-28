#pragma once

#include "linear_algebra.h"

namespace androidfilter {

// 9-state constant-acceleration Kalman filter for 3D position/velocity dead
// reckoning in a local East-North-Up (ENU) frame (meters, meters/second),
// with an augmented accelerometer bias estimate.
// State: [px, py, pz, vx, vy, vz, bx, by, bz].
//
// The bias (bx,by,bz) is tracked in the accelerometer's own BODY frame,
// not world frame, because that's where it's physically real: an
// accelerometer's bias is a property of the sensor package itself and
// stays roughly constant as the device rotates, unlike a world-frame
// quantity would (rotating the device would make a body-fixed bias look
// like it "moved" if expressed in world coordinates). Consequently
// predict() takes the RAW, un-rotated body-frame accelerometer reading
// plus the current body-to-world rotation matrix, and does bias
// subtraction and rotation internally -- in that order, since the bias
// must be removed before rotating.
//
// Everything but predict()'s inputs and the addition of accelBiasBody()
// works the same as before: ZUPT, PDR, and GPS position/velocity/altitude
// corrections are unchanged and, because bias is now part of the jointly
// estimated state, those same corrections also refine the bias estimate
// itself over time rather than just correcting its symptoms each time.
class KalmanFilter9D {
public:
    KalmanFilter9D();

    void reset(const Vector9& initialState, const Matrix9& initialCovariance);

    // Time update. `rawAccelBody` is the accelerometer reading as reported
    // by the sensor -- NOT bias-corrected, NOT rotated to world frame, NOT
    // gravity-compensated; this filter does all three internally using its
    // own bias estimate; `bodyToWorldRotation` is supplied by the attitude
    // estimator (rotateToWorld's underlying matrix). `accelNoiseStdDev` is
    // the remaining (post-bias-removal) sensor noise density; the bias
    // itself is modeled as a slow random walk sized by
    // `accelBiasRandomWalkStdDev` (per sqrt(second)).
    void predict(const Vector3& rawAccelBody, const Matrix3& bodyToWorldRotation, double dtSeconds,
                 double accelNoiseStdDev, double accelBiasRandomWalkStdDev, double gravityMetersPerSecondSquared);

    // Measurement update with an absolute position fix (e.g. GPS), meters, ENU.
    void updatePosition(const Vector3& position, const Vector3& positionStdDev);

    // Measurement update with a velocity fix (e.g. GPS speed/bearing, ZUPT,
    // or PDR), m/s, ENU.
    void updateVelocity(const Vector3& velocity, const Vector3& velocityStdDev);

    // Measurement update for the Up axis alone (e.g. barometer-derived
    // altitude, GPS-anchored -- see SensorEngine), meters.
    void updateAltitude(double altitudeMeters, double altitudeStdDev);

    const Vector9& state() const { return x_; }
    const Matrix9& covariance() const { return P_; }

    Vector3 position() const { return {x_[0], x_[1], x_[2]}; }
    Vector3 velocity() const { return {x_[3], x_[4], x_[5]}; }
    Vector3 accelBiasBody() const { return {x_[6], x_[7], x_[8]}; }

private:
    void updateGeneric3(const Vector3& z, const Vector3& stdDev, int stateOffset);
    void updateScalar(int stateIndex, double measurement, double stdDev);

    Vector9 x_{};
    Matrix9 P_{};
};

} // namespace androidfilter
