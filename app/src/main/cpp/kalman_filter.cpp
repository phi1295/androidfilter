#include "kalman_filter.h"

namespace androidfilter {

namespace {

Matrix6 add6(const Matrix6& a, const Matrix6& b) {
    Matrix6 r{};
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
            r[i][j] = a[i][j] + b[i][j];
    return r;
}

Vector6 addV(const Vector6& a, const Vector6& b) {
    Vector6 r{};
    for (int i = 0; i < 6; ++i) r[i] = a[i] + b[i];
    return r;
}

// Constant-acceleration state transition matrix for time step dt.
Matrix6 stateTransition(double dt) {
    Matrix6 f{};
    for (int i = 0; i < 6; ++i) f[i][i] = 1.0;
    f[0][3] = dt;
    f[1][4] = dt;
    f[2][5] = dt;
    return f;
}

using ControlMatrix = std::array<std::array<double, 3>, 6>;

// Maps world-frame acceleration to the state delta over dt under a
// constant-acceleration assumption.
ControlMatrix controlInput(double dt) {
    ControlMatrix b{};
    double halfDt2 = 0.5 * dt * dt;
    b[0][0] = halfDt2; b[1][1] = halfDt2; b[2][2] = halfDt2;
    b[3][0] = dt;      b[4][1] = dt;      b[5][2] = dt;
    return b;
}

Vector6 applyF(const Matrix6& f, const Vector6& x) {
    Vector6 r{};
    for (int i = 0; i < 6; ++i) {
        double sum = 0.0;
        for (int j = 0; j < 6; ++j) sum += f[i][j] * x[j];
        r[i] = sum;
    }
    return r;
}

Vector6 applyB(const ControlMatrix& b, const Vector3& u) {
    Vector6 r{};
    for (int i = 0; i < 6; ++i)
        r[i] = b[i][0] * u[0] + b[i][1] * u[1] + b[i][2] * u[2];
    return r;
}

Matrix6 fPfT(const Matrix6& f, const Matrix6& p) {
    Matrix6 fp{};
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) {
            double sum = 0.0;
            for (int k = 0; k < 6; ++k) sum += f[i][k] * p[k][j];
            fp[i][j] = sum;
        }
    Matrix6 r{};
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) {
            double sum = 0.0;
            for (int k = 0; k < 6; ++k) sum += fp[i][k] * f[j][k]; // times F^T
            r[i][j] = sum;
        }
    return r;
}

// Process noise from a discretized piecewise-constant white-noise
// acceleration model: Q = B * diag(sigma^2, sigma^2, sigma^2) * B^T.
Matrix6 processNoise(const ControlMatrix& b, double accelStdDev) {
    double var = accelStdDev * accelStdDev;
    Matrix6 q{};
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) {
            double sum = 0.0;
            for (int k = 0; k < 3; ++k) sum += b[i][k] * var * b[j][k];
            q[i][j] = sum;
        }
    return q;
}

} // namespace

KalmanFilter6D::KalmanFilter6D() {
    x_.fill(0.0);
    for (int i = 0; i < 6; ++i) P_[i][i] = 1.0;
}

void KalmanFilter6D::reset(const Vector6& initialState, const Matrix6& initialCovariance) {
    x_ = initialState;
    P_ = initialCovariance;
}

void KalmanFilter6D::predict(const Vector3& worldAcceleration, double dtSeconds, double accelStdDev) {
    if (dtSeconds <= 0.0) return;
    Matrix6 f = stateTransition(dtSeconds);
    ControlMatrix b = controlInput(dtSeconds);
    x_ = addV(applyF(f, x_), applyB(b, worldAcceleration));
    P_ = add6(fPfT(f, P_), processNoise(b, accelStdDev));
}

void KalmanFilter6D::updatePosition(const Vector3& position, const Vector3& positionStdDev) {
    updateGeneric3(position, positionStdDev, 0);
}

void KalmanFilter6D::updateVelocity(const Vector3& velocity, const Vector3& velocityStdDev) {
    updateGeneric3(velocity, velocityStdDev, 3);
}

void KalmanFilter6D::updateAltitude(double altitudeMeters, double altitudeStdDev) {
    updateScalar(2, altitudeMeters, altitudeStdDev);
}

void KalmanFilter6D::updateGeneric3(const Vector3& z, const Vector3& stdDev, int offset) {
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

    // Kalman gain: K = P H^T S^-1 (6x3); H^T selects columns [offset:offset+3] of P.
    std::array<std::array<double, 3>, 6> k{};
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 3; ++j) {
            double sum = 0.0;
            for (int c = 0; c < 3; ++c) sum += P_[i][offset + c] * sInv[c][j];
            k[i][j] = sum;
        }

    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 3; ++j)
            x_[i] += k[i][j] * y[j];

    // Covariance update: P = P - K H P = P - K * P[offset:offset+3, :].
    Matrix6 newP = P_;
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) {
            double sum = 0.0;
            for (int c = 0; c < 3; ++c) sum += k[i][c] * P_[offset + c][j];
            newP[i][j] -= sum;
        }
    P_ = newP;
}

void KalmanFilter6D::updateScalar(int stateIndex, double measurement, double stdDev) {
    // Scalar specialization of the same update: H selects a single state
    // component, so S, K, and the covariance correction collapse to a
    // 1x1/6x1/6x6 form instead of updateGeneric3's 3x3/6x3/6x6.
    double y = measurement - x_[stateIndex];
    double s = P_[stateIndex][stateIndex] + stdDev * stdDev;
    if (s < 1e-12) return; // degenerate zero-noise call; nothing sane to do

    Vector6 k{};
    for (int i = 0; i < 6; ++i) k[i] = P_[i][stateIndex] / s;

    for (int i = 0; i < 6; ++i) x_[i] += k[i] * y;

    Matrix6 newP = P_;
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
            newP[i][j] -= k[i] * P_[stateIndex][j];
    P_ = newP;
}

} // namespace androidfilter
