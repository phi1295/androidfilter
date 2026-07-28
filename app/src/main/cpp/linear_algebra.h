#pragma once

#include <array>
#include <cmath>

namespace androidfilter {

using Vector3 = std::array<double, 3>;
using Vector9 = std::array<double, 9>;
using Matrix3 = std::array<std::array<double, 3>, 3>;
using Matrix9 = std::array<std::array<double, 9>, 9>;

inline Vector3 operator+(const Vector3& a, const Vector3& b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

inline Vector3 operator-(const Vector3& a, const Vector3& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

inline Vector3 operator*(double s, const Vector3& a) {
    return {s * a[0], s * a[1], s * a[2]};
}

inline double dot(const Vector3& a, const Vector3& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline Vector3 cross(const Vector3& a, const Vector3& b) {
    return {
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]
    };
}

inline double norm(const Vector3& a) {
    return std::sqrt(dot(a, a));
}

inline Vector3 normalized(const Vector3& a) {
    double n = norm(a);
    if (n < 1e-12) return {0.0, 0.0, 0.0};
    return {a[0] / n, a[1] / n, a[2] / n};
}

inline Matrix3 identity3() {
    return {{ {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0} }};
}

inline Matrix3 multiply(const Matrix3& a, const Matrix3& b) {
    Matrix3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            double sum = 0.0;
            for (int k = 0; k < 3; ++k) sum += a[i][k] * b[k][j];
            r[i][j] = sum;
        }
    return r;
}

inline Vector3 multiply(const Matrix3& m, const Vector3& v) {
    return {
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]
    };
}

inline Matrix3 add(const Matrix3& a, const Matrix3& b) {
    Matrix3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) r[i][j] = a[i][j] + b[i][j];
    return r;
}

inline Matrix3 scale(double s, const Matrix3& a) {
    Matrix3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) r[i][j] = s * a[i][j];
    return r;
}

// Inverse of a 3x3 matrix via the adjugate method. Falls back to the
// identity for (near-)singular input; callers only ever invert innovation
// covariances that are positive definite as long as measurement noise is
// nonzero, so this only guards against a degenerate zero-noise call.
inline Matrix3 invert(const Matrix3& m) {
    double det =
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
        m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
        m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (std::fabs(det) < 1e-12) return identity3();
    double invDet = 1.0 / det;
    Matrix3 r{};
    r[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * invDet;
    r[0][1] = -(m[0][1] * m[2][2] - m[0][2] * m[2][1]) * invDet;
    r[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * invDet;
    r[1][0] = -(m[1][0] * m[2][2] - m[1][2] * m[2][0]) * invDet;
    r[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * invDet;
    r[1][2] = -(m[0][0] * m[1][2] - m[0][2] * m[1][0]) * invDet;
    r[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * invDet;
    r[2][1] = -(m[0][0] * m[2][1] - m[0][1] * m[2][0]) * invDet;
    r[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * invDet;
    return r;
}

// Re-orthonormalizes a near-orthogonal matrix (rows treated as axes) via
// Gram-Schmidt. Needed after integrating/blending rotation matrices, neither
// of which preserves orthonormality on its own.
inline Matrix3 orthonormalizeRows(const Matrix3& m) {
    Vector3 r0 = normalized({m[0][0], m[0][1], m[0][2]});
    Vector3 r1 = {m[1][0], m[1][1], m[1][2]};
    r1 = r1 - dot(r1, r0) * r0;
    r1 = normalized(r1);
    Vector3 r2 = cross(r0, r1);
    return {{ {r0[0], r0[1], r0[2]}, {r1[0], r1[1], r1[2]}, {r2[0], r2[1], r2[2]} }};
}

// Wraps an angle in radians to (-pi, pi], with the boundary case (an exact
// odd multiple of pi) always resolving to +pi rather than -pi, so it's
// deterministic to test/compare against.
inline double wrapAngleToPi(double angleRad) {
    double twoPi = 2.0 * M_PI;
    double wrapped = std::fmod(angleRad, twoPi);
    if (wrapped > M_PI) wrapped -= twoPi;
    if (wrapped <= -M_PI) wrapped += twoPi;
    return wrapped;
}

// A rotation quaternion (x, y, z, w): applying it to a vector expressed in
// frame A yields that vector's representation in frame B. Matches the
// layout Android's TYPE_ROTATION_VECTOR sensor reports in its first four
// values (x, y, z, w=cos(theta/2)).
struct Quaternion {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
};

inline Quaternion normalized(const Quaternion& q) {
    double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (n < 1e-12) return {0.0, 0.0, 0.0, 1.0};
    return {q.x / n, q.y / n, q.z / n, q.w / n};
}

// Converts a rotation quaternion to the equivalent rotation matrix, in the
// same "rows are the target frame's axes expressed in the source frame"
// convention as the rest of this file (multiply(R, v) transforms a
// source-frame vector to the target frame). Normalizes defensively, since a
// platform sensor's reported quaternion is only approximately unit length.
// Matches AOSP's SensorManager.getRotationMatrixFromVector() element for
// element.
inline Matrix3 toRotationMatrix(const Quaternion& q) {
    Quaternion n = normalized(q);
    double x = n.x, y = n.y, z = n.z, w = n.w;
    return {{
        {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)},
        {2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)},
        {2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)}
    }};
}

} // namespace androidfilter
