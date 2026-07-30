#include "kalman_filter.h"

namespace androidfilter {

namespace {

using ControlMatrix = std::array<std::array<double, 3>, 9>; // 9x3

// Constant-acceleration state transition matrix for time step dt, coupling
// the bias states into position/velocity via the current body-to-world
// rotation `r` -- see the class comment on why bias lives in body frame
// while position/velocity live in world frame.
Matrix9 stateTransition(double dt, const Matrix3& r) {
    Matrix9 f{};
    for (int i = 0; i < 9; ++i) f[i][i] = 1.0;
    f[0][3] = dt;
    f[1][4] = dt;
    f[2][5] = dt;

    double halfDt2 = 0.5 * dt * dt;
    for (int col = 0; col < 3; ++col) {
        f[0][6 + col] = -halfDt2 * r[0][col];
        f[1][6 + col] = -halfDt2 * r[1][col];
        f[2][6 + col] = -halfDt2 * r[2][col];
        f[3][6 + col] = -dt * r[0][col];
        f[4][6 + col] = -dt * r[1][col];
        f[5][6 + col] = -dt * r[2][col];
    }
    return f;
}

// Maps the raw body-frame accelerometer reading to the state delta over dt,
// rotated into world frame for the position/velocity rows; the bias rows
// get no direct contribution from the control input (their dynamics are
// pure random walk, driven only by process noise).
ControlMatrix controlInput(double dt, const Matrix3& r) {
    ControlMatrix b{};
    double halfDt2 = 0.5 * dt * dt;
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            b[row][col] = halfDt2 * r[row][col];
            b[row + 3][col] = dt * r[row][col];
        }
    }
    return b;
}

Vector9 applyF(const Matrix9& f, const Vector9& x) {
    Vector9 r{};
    for (int i = 0; i < 9; ++i) {
        double sum = 0.0;
        for (int j = 0; j < 9; ++j) sum += f[i][j] * x[j];
        r[i] = sum;
    }
    return r;
}

Vector9 applyB(const ControlMatrix& b, const Vector3& u) {
    Vector9 r{};
    for (int i = 0; i < 9; ++i)
        r[i] = b[i][0] * u[0] + b[i][1] * u[1] + b[i][2] * u[2];
    return r;
}

Matrix9 fPfT(const Matrix9& f, const Matrix9& p) {
    Matrix9 fp{};
    for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 9; ++j) {
            double sum = 0.0;
            for (int k = 0; k < 9; ++k) sum += f[i][k] * p[k][j];
            fp[i][j] = sum;
        }
    Matrix9 r{};
    for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 9; ++j) {
            double sum = 0.0;
            for (int k = 0; k < 9; ++k) sum += fp[i][k] * f[j][k]; // times F^T
            r[i][j] = sum;
        }
    return r;
}

// Process noise: position/velocity driven by the (post-bias-removal)
// accelerometer noise through the same control mapping as predict()'s
// dynamics, same as the old 6-state filter's process noise; the bias
// states get their own, independent, much smaller random-walk noise, so
// the bias estimate can track real (very slow) sensor drift instead of
// being frozen in place by early corrections. Cross terms between the two
// groups are left at zero -- a standard simplifying independence
// assumption for the injected process noise itself (the *state
// transition* F already couples them; only the stochastic driving noise
// is treated as independent here).
Matrix9 processNoise(double accelNoiseStdDev, double accelBiasRandomWalkStdDev, double dt) {
    // Exact discretization of continuous white acceleration noise over dt:
    //
    //   Q_pp = sigma^2 * dt^3 / 3
    //   Q_pv = sigma^2 * dt^2 / 2
    //   Q_vv = sigma^2 * dt
    //
    // NOT B * sigma^2 * B^T, which is what this used to compute and which is
    // wrong by a factor of dt on every block. That form treats the noise as a
    // single acceleration *impulse* held constant across the step, so its
    // contribution accumulates as N * (sigma*dt)^2 = sigma^2 * dt * T instead
    // of sigma^2 * T. At this engine's 400 Hz that understated the growth of
    // velocity uncertainty four hundred fold, and -- worse -- made it depend
    // on the sample rate, so the same filter was differently confident on
    // different hardware.
    //
    // It is the root cause of a long run of "the filter is sure and wrong"
    // symptoms: the innovation gate rejecting 58% of good GPS fixes as
    // outliers, GPS velocity updates moving the estimate by 0.06 m/s when
    // they disagreed by 0.64, and PDR corrections producing no measurable
    // change at all. All three are the same thing -- a P so small that the
    // Kalman gain on every correction was near zero. Measured on a logged
    // walk, the filter carried 0.73 m/s against a GPS-reported 1.31 while
    // claiming roughly +/-0.13 m/s of velocity uncertainty.
    //
    // The world-frame rotation drops out rather than being applied: the noise
    // is isotropic across the three body axes, and R * (c * I) * R^T = c * I
    // for any scalar c, since R is orthogonal.
    double accelVar = accelNoiseStdDev * accelNoiseStdDev;
    double qpp = accelVar * dt * dt * dt / 3.0;
    double qpv = accelVar * dt * dt / 2.0;
    double qvv = accelVar * dt;

    Matrix9 q{};
    for (int i = 0; i < 3; ++i) {
        q[i][i] = qpp;
        q[i][i + 3] = qpv;
        q[i + 3][i] = qpv;
        q[i + 3][i + 3] = qvv;
    }
    double biasVar = accelBiasRandomWalkStdDev * accelBiasRandomWalkStdDev * dt;
    q[6][6] = biasVar;
    q[7][7] = biasVar;
    q[8][8] = biasVar;
    return q;
}

// Innovation-gating threshold for updateGeneric3's outlier rejection: the
// 99.9th percentile of a chi-squared distribution with 3 degrees of freedom.
// A correctly-modeled, genuine measurement should only exceed this by chance
// about 1 time in 1000, so a rejection is a strong signal the fix itself is
// implausible (e.g. GPS multipath) rather than just being on the noisy tail
// of a real one.
constexpr double kInnovationGateChiSquared3Dof = 16.27;

} // namespace

KalmanFilter9D::KalmanFilter9D() {
    x_.fill(0.0);
    for (int i = 0; i < 9; ++i) P_[i][i] = 1.0;
}

void KalmanFilter9D::reset(const Vector9& initialState, const Matrix9& initialCovariance) {
    x_ = initialState;
    P_ = initialCovariance;
}

void KalmanFilter9D::predict(const Vector3& rawAccelBody, const Matrix3& bodyToWorldRotation, double dtSeconds,
                              double accelNoiseStdDev, double accelBiasRandomWalkStdDev,
                              double gravityMetersPerSecondSquared) {
    if (dtSeconds <= 0.0) return;

    Matrix9 f = stateTransition(dtSeconds, bodyToWorldRotation);
    ControlMatrix b = controlInput(dtSeconds, bodyToWorldRotation);

    // Known constant offset from gravity (world Up only), independent of
    // the state and the accelerometer reading.
    Vector9 gravityTerm{};
    double halfDt2 = 0.5 * dtSeconds * dtSeconds;
    gravityTerm[2] = -halfDt2 * gravityMetersPerSecondSquared;
    gravityTerm[5] = -dtSeconds * gravityMetersPerSecondSquared;

    Vector9 predicted = applyF(f, x_);
    Vector9 controlled = applyB(b, rawAccelBody);
    for (int i = 0; i < 9; ++i) x_[i] = predicted[i] + controlled[i] + gravityTerm[i];

    Matrix9 q = processNoise(accelNoiseStdDev, accelBiasRandomWalkStdDev, dtSeconds);
    Matrix9 propagated = fPfT(f, P_);
    for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 9; ++j)
            P_[i][j] = propagated[i][j] + q[i][j];
}

bool KalmanFilter9D::updatePosition(const Vector3& position, const Vector3& positionStdDev, bool gate) {
    return updateGeneric3(position, positionStdDev, 0, gate);
}

bool KalmanFilter9D::updateVelocity(const Vector3& velocity, const Vector3& velocityStdDev, bool gate) {
    return updateGeneric3(velocity, velocityStdDev, 3, gate);
}

void KalmanFilter9D::updateAltitude(double altitudeMeters, double altitudeStdDev) {
    updateScalar(2, altitudeMeters, altitudeStdDev);
}

void KalmanFilter9D::inflateUncertainty(double minPositionStdDev, double minVelocityStdDev) {
    double minPositionVariance = minPositionStdDev * minPositionStdDev;
    double minVelocityVariance = minVelocityStdDev * minVelocityStdDev;
    for (int i = 0; i < 3; ++i) {
        // Only the diagonal is raised, and only upward. Zeroing the
        // off-diagonal terms would throw away the position/velocity/bias
        // correlations that let a position fix correct the bias driving the
        // divergence -- which is most of why the correction is worth making.
        // Lowering an entry would be a claim to more knowledge than before,
        // which is never what this is called to express.
        if (P_[i][i] < minPositionVariance) P_[i][i] = minPositionVariance;
        if (P_[3 + i][3 + i] < minVelocityVariance) P_[3 + i][3 + i] = minVelocityVariance;
    }
}

bool KalmanFilter9D::updateGeneric3(const Vector3& z, const Vector3& stdDev, int offset, bool gate) {
    // Innovation: y = z - H x, where H selects the 3 state components at `offset`.
    Vector3 y{};
    for (int i = 0; i < 3; ++i) y[i] = z[i] - x_[offset + i];

    // Innovation covariance: S = H P H^T + R = P[offset:offset+3, offset:offset+3] + R.
    Matrix3 s{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            s[i][j] = P_[offset + i][offset + j];
    for (int i = 0; i < 3; ++i) s[i][i] += stdDev[i] * stdDev[i];

    Matrix3 sInv = invert(s);

    if (gate) {
        // Mahalanobis distance squared: y^T S^-1 y. Normalized by the
        // filter's own uncertainty plus the measurement's claimed noise, so
        // (unlike a fixed-distance threshold) this scales correctly whether
        // the filter is confident (right after a good fix) or already wide
        // open (after a long GPS gap).
        double mahalanobisSquared = 0.0;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                mahalanobisSquared += y[i] * sInv[i][j] * y[j];
        if (mahalanobisSquared > kInnovationGateChiSquared3Dof) return false;
    }

    // Kalman gain: K = P H^T S^-1 (9x3); H^T selects columns [offset:offset+3] of P.
    // Because bias shares covariance with position/velocity through F, this
    // gain has nonzero entries in the bias rows too -- position/velocity
    // corrections refine the bias estimate, not just the symptom of it.
    std::array<std::array<double, 3>, 9> k{};
    for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 3; ++j) {
            double sum = 0.0;
            for (int c = 0; c < 3; ++c) sum += P_[i][offset + c] * sInv[c][j];
            k[i][j] = sum;
        }

    for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 3; ++j)
            x_[i] += k[i][j] * y[j];

    // Covariance update: P = P - K H P = P - K * P[offset:offset+3, :].
    Matrix9 newP = P_;
    for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 9; ++j) {
            double sum = 0.0;
            for (int c = 0; c < 3; ++c) sum += k[i][c] * P_[offset + c][j];
            newP[i][j] -= sum;
        }
    P_ = newP;
    return true;
}

void KalmanFilter9D::updateScalar(int stateIndex, double measurement, double stdDev) {
    // Scalar specialization of the same update: H selects a single state
    // component, so S, K, and the covariance correction collapse to a
    // 1x1/9x1/9x9 form instead of updateGeneric3's 3x3/9x3/9x9.
    double y = measurement - x_[stateIndex];
    double s = P_[stateIndex][stateIndex] + stdDev * stdDev;
    if (s < 1e-12) return; // degenerate zero-noise call; nothing sane to do

    Vector9 k{};
    for (int i = 0; i < 9; ++i) k[i] = P_[i][stateIndex] / s;

    for (int i = 0; i < 9; ++i) x_[i] += k[i] * y;

    Matrix9 newP = P_;
    for (int i = 0; i < 9; ++i)
        for (int j = 0; j < 9; ++j)
            newP[i][j] -= k[i] * P_[stateIndex][j];
    P_ = newP;
}

} // namespace androidfilter
