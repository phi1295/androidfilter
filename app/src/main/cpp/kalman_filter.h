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

    // Measurement update with an absolute position fix (e.g. GPS), meters,
    // ENU. Returns true if the update was applied, false if `gate` rejected
    // it (no state change in that case).
    //
    // `gate`: no default, deliberately -- every caller has to choose. Pass
    // true for an *external* measurement that could itself be wrong (e.g.
    // GPS position: multipath/urban-canyon error can report a deceptively
    // tight accuracy while actually being tens of meters off, and without
    // gating the filter just snaps to it). Pass false for a pseudo-
    // measurement whose entire job is correcting an *already-diverged*
    // filter state using independent evidence outside the state itself --
    // ZUPT ("we detected the device is stationary, so true velocity is
    // zero regardless of what the filter currently thinks") and PDR are
    // exactly this shape, and gating them would reject the correction
    // precisely when the drift it's meant to fix is largest.
    bool updatePosition(const Vector3& position, const Vector3& positionStdDev, bool gate);

    // Measurement update with a velocity fix (e.g. GPS speed/bearing, ZUPT,
    // or PDR), m/s, ENU. Same `gate` contract as updatePosition.
    bool updateVelocity(const Vector3& velocity, const Vector3& velocityStdDev, bool gate);

    // Measurement update for the Up axis alone (e.g. barometer-derived
    // altitude, GPS-anchored -- see SensorEngine), meters.
    void updateAltitude(double altitudeMeters, double altitudeStdDev);

    // Raises the position and velocity uncertainty to at least the given
    // 1-sigma values, leaving the state estimate itself untouched.
    //
    // This is the response to evidence that the *state* is wrong rather than
    // the measurements -- a run of consecutive gate rejections being the
    // clearest such evidence. Forcing a fix through without this
    // accomplishes very little: the Kalman gain is P/(P+R), so a filter that
    // has convinced itself it is accurate to a metre while sitting twenty
    // metres away moves only about a tenth of the way toward the fix, and is
    // straight back outside the gate on the next one. Real logged walks show
    // exactly that sawtooth -- three rejections, one forced fix, repeat --
    // with the position never actually recovering. Inflating first restores
    // the gain the correction needs.
    void inflateUncertainty(double minPositionStdDev, double minVelocityStdDev);

    const Vector9& state() const { return x_; }
    const Matrix9& covariance() const { return P_; }

    Vector3 position() const { return {x_[0], x_[1], x_[2]}; }
    Vector3 velocity() const { return {x_[3], x_[4], x_[5]}; }
    Vector3 accelBiasBody() const { return {x_[6], x_[7], x_[8]}; }

private:
    bool updateGeneric3(const Vector3& z, const Vector3& stdDev, int stateOffset, bool gate);
    void updateScalar(int stateIndex, double measurement, double stdDev);

    Vector9 x_{};
    Matrix9 P_{};
};

} // namespace androidfilter
