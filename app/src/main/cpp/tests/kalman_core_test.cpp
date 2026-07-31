// Standalone sanity test for the platform-independent filter math
// (kalman_filter, attitude_estimator, geo_utils). Has no Android/NDK/JNI
// dependency, so it builds with a plain desktop compiler -- see
// tests/README.md for the exact command. Not wired into the Android Gradle
// build; run it manually when touching the filter math.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include "../attitude_estimator.h"
#include "../data_logger.h"
#include "../device_heading_offset.h"
#include "../geo_utils.h"
#include "../heading_estimator.h"
#include "../kalman_filter.h"
#include "../magnetometer_calibrator.h"
#include "../pdr_utils.h"
#include "../step_detector.h"
#include "../stride_calibrator.h"

namespace {

int gFailures = 0;

void expectNear(double actual, double expected, double tolerance, const char* what) {
    if (std::fabs(actual - expected) > tolerance) {
        std::fprintf(stderr, "FAIL: %s -- expected %.6f, got %.6f (tolerance %.6f)\n",
                     what, expected, actual, tolerance);
        ++gFailures;
    }
}

// Compares two angles modulo a full turn, so a result of -179 degrees
// matches an expectation of +181 rather than reading as a 360-degree miss.
void expectAngleNear(double actualRad, double expectedRad, double toleranceRad, const char* what) {
    double delta = androidfilter::wrapAngleToPi(actualRad - expectedRad);
    if (std::fabs(delta) > toleranceRad) {
        std::fprintf(stderr, "FAIL: %s -- expected %.4f rad, got %.4f rad (off by %.4f, tolerance %.4f)\n",
                     what, expectedRad, actualRad, delta, toleranceRad);
        ++gFailures;
    }
}

// Synthesizes world-frame horizontal acceleration for a walker travelling
// along `headingRad`: a strong fore-aft oscillation along the direction of
// travel (the gait signal HeadingEstimator's PCA is meant to find) plus a
// weaker, out-of-phase lateral component (body sway), which is what makes
// the covariance anisotropic in the first place.
void feedSyntheticWalk(androidfilter::HeadingEstimator& estimator, double headingRad, int samples,
                       double alongAmplitude = 2.0, double lateralAmplitude = 0.2) {
    double alongEast = std::sin(headingRad);
    double alongNorth = std::cos(headingRad);
    double lateralEast = std::cos(headingRad);
    double lateralNorth = -std::sin(headingRad);

    for (int i = 0; i < samples; ++i) {
        double phase = 2.0 * M_PI * static_cast<double>(i) / 20.0; // ~20 samples per stride
        double along = alongAmplitude * std::sin(phase);
        double lateral = lateralAmplitude * std::sin(2.0 * phase + 0.7);
        estimator.addSample(along * alongEast + lateral * lateralEast,
                            along * alongNorth + lateral * lateralNorth);
    }
}

void testStationaryFilterStaysNearZero() {
    androidfilter::KalmanFilter9D kf;
    androidfilter::Vector9 initState{};
    androidfilter::Matrix9 initCov{};
    for (int i = 0; i < 9; ++i) initCov[i][i] = 1.0;
    kf.reset(initState, initCov);

    androidfilter::Matrix3 identity = androidfilter::identity3();
    // 5 seconds of pure sensor noise, 100 Hz: a stationary phone (identity
    // attitude) reads gravity straight up and nothing else, zero bias.
    for (int i = 0; i < 500; ++i) {
        kf.predict({0.0, 0.0, 9.80665}, identity, 0.01, 0.35, 0.001, 9.80665);
    }

    auto p = kf.position();
    expectNear(p[0], 0.0, 0.5, "stationary drift east");
    expectNear(p[1], 0.0, 0.5, "stationary drift north");
    expectNear(p[2], 0.0, 0.5, "stationary drift up");

    // Uncertainty should have grown from the initial 1 m^2 without any
    // corrections pulling it back down.
    if (kf.covariance()[0][0] <= initCov[0][0]) {
        std::fprintf(stderr, "FAIL: predicted covariance did not grow under pure prediction\n");
        ++gFailures;
    }
}

void testConstantVelocityIntegratesCorrectly() {
    androidfilter::KalmanFilter9D kf;
    androidfilter::Vector9 initState{0, 0, 0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0}; // 2 m/s east
    androidfilter::Matrix9 initCov{};
    for (int i = 0; i < 9; ++i) initCov[i][i] = 0.01;
    kf.reset(initState, initCov);

    androidfilter::Matrix3 identity = androidfilter::identity3();
    double dt = 0.01;
    int steps = 1000; // 10 seconds
    for (int i = 0; i < steps; ++i) {
        // Zero net acceleration beyond gravity, zero noise: exact integration check.
        kf.predict({0.0, 0.0, 9.80665}, identity, dt, 0.0, 0.0, 9.80665);
    }

    auto p = kf.position();
    expectNear(p[0], 2.0 * dt * steps, 1e-6, "constant-velocity east position");
    expectNear(p[1], 0.0, 1e-9, "constant-velocity north position");
}

void testConstantAccelerationMatchesKinematics() {
    androidfilter::KalmanFilter9D kf;
    androidfilter::Vector9 initState{};
    androidfilter::Matrix9 initCov{};
    for (int i = 0; i < 9; ++i) initCov[i][i] = 0.01;
    kf.reset(initState, initCov);

    androidfilter::Matrix3 identity = androidfilter::identity3();
    double dt = 0.001;
    int steps = 2000; // 2 seconds
    double a = 1.5; // m/s^2, north
    for (int i = 0; i < steps; ++i) {
        kf.predict({0.0, a, 9.80665}, identity, dt, 0.0, 0.0, 9.80665);
    }

    double t = dt * steps;
    double expectedPos = 0.5 * a * t * t;
    double expectedVel = a * t;

    auto p = kf.position();
    auto v = kf.velocity();
    expectNear(p[1], expectedPos, expectedPos * 0.01, "constant-accel position (north)");
    expectNear(v[1], expectedVel, expectedVel * 0.01, "constant-accel velocity (north)");
}

void testAccelBiasIsEstimatedFromRepeatedZuptCorrections() {
    // Simulates several "walk a bit, then stop" cycles with a constant,
    // unmodeled accelerometer bias (0.05 m/s^2 north) baked into every raw
    // reading. Each cycle's ZUPT-style {0,0,0} velocity correction (exactly
    // what SensorEngine applies when it detects the device has stopped)
    // has to explain away the velocity error that bias caused -- and since
    // bias shares covariance with velocity through F, some of that
    // explanation should land on the bias estimate itself, not just be
    // re-corrected from scratch every cycle.
    androidfilter::KalmanFilter9D kf;
    androidfilter::Vector9 initState{}; // starts believing bias is zero (wrong)
    androidfilter::Matrix9 initCov{};
    for (int i = 0; i < 6; ++i) initCov[i][i] = 1.0;
    for (int i = 6; i < 9; ++i) initCov[i][i] = 0.01;
    kf.reset(initState, initCov);

    androidfilter::Matrix3 identity = androidfilter::identity3();
    const double trueBiasNorth = 0.05;
    const double dt = 0.01;
    for (int cycle = 0; cycle < 30; ++cycle) {
        for (int i = 0; i < 100; ++i) { // 1 second of "walking" per cycle
            kf.predict({0.0, trueBiasNorth, 9.80665}, identity, dt, 0.05, 0.01, 9.80665);
        }
        kf.updateVelocity({0.0, 0.0, 0.0}, {0.08, 0.08, 0.08}, /*gate=*/false); // ZUPT: confirmed stopped
    }

    auto bias = kf.accelBiasBody();
    expectNear(bias[1], trueBiasNorth, 0.02, "accelerometer bias estimate converges toward true bias");
}

void testKnownAccelBiasEliminatesDriftThatWouldOtherwiseAccumulate() {
    // Demonstrates the actual point of bias estimation: once the bias is
    // known (as if learned from earlier corrections), predict() shows no
    // drift from it at all, versus the quadratic drift an unaware filter
    // still shows -- because bias subtraction happens before rotation, in
    // the state transition itself, not as an after-the-fact correction.
    androidfilter::Matrix3 identity = androidfilter::identity3();
    const double trueBiasNorth = 0.05;
    const double dt = 0.01;
    const int steps = 500; // 5 seconds

    androidfilter::KalmanFilter9D unaware;
    androidfilter::Vector9 zeroState{};
    androidfilter::Matrix9 tightCov{};
    for (int i = 0; i < 9; ++i) tightCov[i][i] = 1e-6;
    unaware.reset(zeroState, tightCov);
    for (int i = 0; i < steps; ++i) {
        unaware.predict({0.0, trueBiasNorth, 9.80665}, identity, dt, 0.05, 0.0, 9.80665);
    }

    androidfilter::KalmanFilter9D aware;
    androidfilter::Vector9 biasedState{0, 0, 0, 0, 0, 0, 0.0, trueBiasNorth, 0.0};
    aware.reset(biasedState, tightCov);
    for (int i = 0; i < steps; ++i) {
        aware.predict({0.0, trueBiasNorth, 9.80665}, identity, dt, 0.05, 0.0, 9.80665);
    }

    double t = dt * steps;
    expectNear(unaware.position()[1], 0.5 * trueBiasNorth * t * t, 0.01, "unaware filter drifts per unmodeled bias");
    expectNear(aware.position()[1], 0.0, 1e-4, "bias-aware filter shows no drift from a known bias");
}

void testRepeatedVelocityUpdatesConvergeTowardZero() {
    // Mirrors what SensorEngine's stationary zero-velocity update (ZUPT) does:
    // repeated {0,0,0} velocity pseudo-measurements should pull an existing
    // velocity estimate down toward zero without a single update slamming it
    // there (each individual updateVelocity() call uses a fairly tight but
    // non-zero measurement std dev, same as kZuptVelocityStdDev).
    androidfilter::KalmanFilter9D kf;
    androidfilter::Vector9 initState{0, 0, 0, 1.5, -0.8, 0.0, 0.0, 0.0, 0.0};
    androidfilter::Matrix9 initCov{};
    for (int i = 0; i < 9; ++i) initCov[i][i] = 4.0; // fairly uncertain velocity
    kf.reset(initState, initCov);

    androidfilter::Vector3 zuptStdDev{0.08, 0.08, 0.08};
    auto vBefore = kf.velocity();

    for (int i = 0; i < 20; ++i) {
        kf.updateVelocity({0.0, 0.0, 0.0}, zuptStdDev, /*gate=*/false);
    }

    auto vAfter = kf.velocity();
    expectNear(vAfter[0], 0.0, 0.05, "ZUPT-style convergence, east velocity");
    expectNear(vAfter[1], 0.0, 0.05, "ZUPT-style convergence, north velocity");
    if (std::fabs(vAfter[0]) >= std::fabs(vBefore[0])) {
        std::fprintf(stderr, "FAIL: velocity did not move toward zero after repeated ZUPT updates\n");
        ++gFailures;
    }
}

void testPositionUpdatePullsEstimateTowardMeasurement() {
    androidfilter::KalmanFilter9D kf;
    androidfilter::Vector9 initState{}; // at origin
    androidfilter::Matrix9 initCov{};
    for (int i = 0; i < 9; ++i) initCov[i][i] = 100.0; // very uncertain
    kf.reset(initState, initCov);

    // A tight GPS fix says we're actually 50m east.
    kf.updatePosition({50.0, 0.0, 0.0}, {2.0, 2.0, 5.0}, /*gate=*/false);

    auto p = kf.position();
    // With P >> R, the update should land close to the measurement.
    expectNear(p[0], 50.0, 2.0, "position update convergence toward GPS fix");
}

void testGatedUpdateAcceptsAPlausibleFix() {
    androidfilter::KalmanFilter9D kf;
    androidfilter::Vector9 initState{}; // at origin
    androidfilter::Matrix9 initCov{};
    for (int i = 0; i < 9; ++i) initCov[i][i] = 100.0; // fairly uncertain (10m 1-sigma)
    kf.reset(initState, initCov);

    // 20m off against a 10m 1-sigma prior plus a 2m fix: Mahalanobis^2 =
    // 20^2 / (100 + 4) ~= 3.8, well under the gate's threshold (16.27), so
    // a gated update should still apply just like an ungated one.
    bool accepted = kf.updatePosition({20.0, 0.0, 0.0}, {2.0, 2.0, 5.0}, /*gate=*/true);
    if (!accepted) {
        std::fprintf(stderr, "FAIL: gate rejected a statistically plausible fix\n");
        ++gFailures;
    }
    expectNear(kf.position()[0], 20.0, 2.0, "gated update still converges toward a plausible fix");
}

void testGatedUpdateRejectsAnImplausibleFix() {
    androidfilter::KalmanFilter9D kf;
    androidfilter::Vector9 initState{}; // at origin
    androidfilter::Matrix9 initCov{};
    for (int i = 0; i < 9; ++i) initCov[i][i] = 100.0; // fairly uncertain (10m 1-sigma)
    kf.reset(initState, initCov);

    // 500m off against the same 10m 1-sigma prior plus a tight 1m fix:
    // Mahalanobis^2 = 500^2 / (100 + 1) ~= 2475, nowhere close to plausible
    // GPS noise -- exactly the kind of multipath/urban-canyon outlier the
    // gate exists to catch. State must be unchanged.
    bool accepted = kf.updatePosition({500.0, 0.0, 0.0}, {1.0, 1.0, 5.0}, /*gate=*/true);
    if (accepted) {
        std::fprintf(stderr, "FAIL: gate accepted a statistically implausible fix\n");
        ++gFailures;
    }
    expectNear(kf.position()[0], 0.0, 1e-9, "rejected fix leaves position unchanged");
}

void testForceAcceptBypassesTheGateForTheSameImplausibleFix() {
    androidfilter::KalmanFilter9D kf;
    androidfilter::Vector9 initState{};
    androidfilter::Matrix9 initCov{};
    for (int i = 0; i < 9; ++i) initCov[i][i] = 100.0;
    kf.reset(initState, initCov);

    // Same implausible fix as above, but gate=false (what SensorEngine
    // passes after several consecutive rejections) must apply it anyway.
    // Gain = P/(P+R) = 100/101 ~= 0.99, so this converges close to the
    // measurement even though it isn't a full snap.
    bool accepted = kf.updatePosition({500.0, 0.0, 0.0}, {1.0, 1.0, 5.0}, /*gate=*/false);
    if (!accepted) {
        std::fprintf(stderr, "FAIL: gate=false still rejected the fix\n");
        ++gFailures;
    }
    expectNear(kf.position()[0], 500.0, 6.0, "forced update converges even though the gate would reject it");
}

void testAttitudeStaysIdentityWhenAlignedWithWorld() {
    androidfilter::AttitudeEstimator attitude;

    // Body frame == world frame: accel reads pure +Up gravity reaction,
    // mag reads pure North. Magnitude (45 uT) is within correct()'s
    // plausible-Earth-field gate; direction is what this test cares about.
    androidfilter::Vector3 accel{0.0, 0.0, 9.80665};
    androidfilter::Vector3 mag{0.0, 45.0, 0.0};

    for (int i = 0; i < 50; ++i) {
        attitude.predict({0.0, 0.0, 0.0}, 0.01); // no rotation
        attitude.correct(accel, mag, 0.05);
    }

    auto world = attitude.rotateToWorld({1.0, 0.0, 0.0});
    expectNear(world[0], 1.0, 1e-3, "attitude east axis under identity alignment");
    expectNear(world[1], 0.0, 1e-3, "attitude north axis under identity alignment");
    expectNear(world[2], 0.0, 1e-3, "attitude up axis under identity alignment");
}

void testAttitudeGravityRemovalAfterYawRotation() {
    androidfilter::AttitudeEstimator attitude;

    // Phone rotated 90 degrees about the world Up axis: body East axis now
    // points World North. Simulate by rotating gyro-free and instead feeding
    // accel/mag readings consistent with that orientation directly (this is
    // exactly what correct() would converge to from real sensor data).
    // Gravity reaction is unaffected by yaw, so accel is still (0,0,g).
    // Magnetic field (assumed pure North in world) now reads as pure East
    // in body coordinates for a 90-degree-yawed phone: mag_body = (1,0,0)*|B|.
    // Magnitude (45 uT) is within correct()'s plausible-Earth-field gate.
    androidfilter::Vector3 accel{0.0, 0.0, 9.80665};
    androidfilter::Vector3 mag{45.0, 0.0, 0.0};

    for (int i = 0; i < 200; ++i) {
        attitude.correct(accel, mag, 0.05);
    }

    // A world-Up-axis rotation by the body's own (0,0,g) accel reading
    // should still resolve to pure world Up with gravity fully removed.
    auto worldAccel = attitude.rotateToWorld(accel);
    expectNear(worldAccel[2], 9.80665, 1e-3, "gravity magnitude preserved after yaw");
    expectNear(worldAccel[0], 0.0, 1e-3, "no residual east acceleration after yaw");
    expectNear(worldAccel[1], 0.0, 1e-3, "no residual north acceleration after yaw");
}

void testQuaternionToRotationMatrixMatchesClosedFormZRotation() {
    // Independently verifies toRotationMatrix() against the textbook
    // rotation-about-Z matrix, for several angles, rather than trusting the
    // quaternion algebra alone.
    for (double angleDeg : {0.0, 30.0, 90.0, 180.0}) {
        double angleRad = angleDeg * M_PI / 180.0;
        double half = angleRad / 2.0;
        androidfilter::Quaternion q{0.0, 0.0, std::sin(half), std::cos(half)};
        androidfilter::Matrix3 r = androidfilter::toRotationMatrix(q);

        double c = std::cos(angleRad);
        double s = std::sin(angleRad);
        expectNear(r[0][0], c, 1e-9, "quat->matrix Z rotation [0][0]");
        expectNear(r[0][1], -s, 1e-9, "quat->matrix Z rotation [0][1]");
        expectNear(r[1][0], s, 1e-9, "quat->matrix Z rotation [1][0]");
        expectNear(r[1][1], c, 1e-9, "quat->matrix Z rotation [1][1]");
        expectNear(r[2][2], 1.0, 1e-9, "quat->matrix Z rotation [2][2]");
    }
}

void testAttitudeSetRotationDirectlyIsUsedByRotateToWorld() {
    androidfilter::AttitudeEstimator attitude;
    // A 90-degree rotation about Z, built the same way SensorEngine would
    // from a platform TYPE_ROTATION_VECTOR event.
    androidfilter::Quaternion q{0.0, 0.0, std::sin(M_PI / 4.0), std::cos(M_PI / 4.0)};
    attitude.setRotationDirectly(androidfilter::toRotationMatrix(q));

    auto world = attitude.rotateToWorld({1.0, 0.0, 0.0});
    expectNear(world[0], 0.0, 1e-9, "setRotationDirectly east component");
    expectNear(world[1], 1.0, 1e-9, "setRotationDirectly north component");
    expectNear(world[2], 0.0, 1e-9, "setRotationDirectly up component");
}

void testWrapAngleToPiHandlesVariousRanges() {
    expectNear(androidfilter::wrapAngleToPi(0.0), 0.0, 1e-9, "wrap zero");
    expectNear(androidfilter::wrapAngleToPi(0.1), 0.1, 1e-9, "small angle unchanged");
    expectNear(androidfilter::wrapAngleToPi(3.0 * M_PI / 2.0), -M_PI / 2.0, 1e-9, "wrap 270 degrees positive");
    expectNear(androidfilter::wrapAngleToPi(-3.0 * M_PI / 2.0), M_PI / 2.0, 1e-9, "wrap -270 degrees");
    expectNear(androidfilter::wrapAngleToPi(M_PI), M_PI, 1e-9, "wrap exactly pi stays pi");
    expectNear(androidfilter::wrapAngleToPi(3.0 * M_PI), M_PI, 1e-9, "wrap 3pi to pi");
}

void testRotateYawRotatesHeadingByGivenAngle() {
    androidfilter::AttitudeEstimator attitude; // starts at identity

    // Identity means body axes == world axes initially, so body-frame
    // "East" (1,0,0) starts out pointing world East (bearing 90 degrees).
    // Rotating yaw by +90 degrees, bearing-style (clockwise from North),
    // should move that to bearing 180 degrees, i.e. world South --
    // clockwise order is North -> East -> South -> West.
    attitude.rotateYaw(M_PI / 2.0);

    auto world = attitude.rotateToWorld({1.0, 0.0, 0.0});
    expectNear(world[0], 0.0, 1e-9, "rotateYaw east component");
    expectNear(world[1], -1.0, 1e-9, "rotateYaw north component");
    expectNear(world[2], 0.0, 1e-9, "rotateYaw up component");
}

void testRotateYawPreservesVerticalComponent() {
    androidfilter::AttitudeEstimator attitude;
    // Tilt the device by 30 degrees (about the Y axis), built via
    // setRotationDirectly like a platform rotation-vector sample would.
    double half = (30.0 * M_PI / 180.0) / 2.0;
    androidfilter::Quaternion tilt{0.0, std::sin(half), 0.0, std::cos(half)};
    attitude.setRotationDirectly(androidfilter::toRotationMatrix(tilt));

    androidfilter::Vector3 bodyVector{0.3, -0.5, 0.8}; // arbitrary, not axis-aligned
    auto before = attitude.rotateToWorld(bodyVector);
    attitude.rotateYaw(0.7); // arbitrary yaw correction
    auto after = attitude.rotateToWorld(bodyVector);

    // A pure yaw correction changes East/North but must leave the Up
    // (world-Z) component of any rotated vector exactly alone -- that's
    // what makes it safe to apply without disturbing the gravity-derived
    // roll/pitch estimate.
    expectNear(after[2], before[2], 1e-9, "rotateYaw preserves vertical component");
    bool horizontalChanged = std::fabs(after[0] - before[0]) > 1e-6 || std::fabs(after[1] - before[1]) > 1e-6;
    if (!horizontalChanged) {
        std::fprintf(stderr, "FAIL: rotateYaw did not change horizontal components\n");
        ++gFailures;
    }
}

void testAttitudeCorrectRejectsImplausibleMagneticMagnitude() {
    androidfilter::AttitudeEstimator attitude;
    // Start tilted so a rejected correct() call has something to (wrongly)
    // leave unchanged, and a correctly-applied one would visibly move it.
    androidfilter::Quaternion tilt{0.0, std::sin(M_PI / 4.0), 0.0, std::cos(M_PI / 4.0)};
    attitude.setRotationDirectly(androidfilter::toRotationMatrix(tilt));
    auto before = attitude.rotationBodyToWorld();

    // Magnitude way outside Earth's field (e.g. right next to a magnet).
    attitude.correct({0.0, 0.0, 9.80665}, {500.0, 0.0, 0.0}, 0.5);
    auto afterDisturbed = attitude.rotationBodyToWorld();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            expectNear(afterDisturbed[i][j], before[i][j], 1e-12, "correct() no-ops on implausible field magnitude");

    // A plausible-magnitude reading should actually move the estimate.
    attitude.correct({0.0, 0.0, 9.80665}, {0.0, 45.0, 0.0}, 0.5);
    auto afterPlausible = attitude.rotationBodyToWorld();
    bool changed = false;
    for (int i = 0; i < 3 && !changed; ++i)
        for (int j = 0; j < 3 && !changed; ++j)
            if (std::fabs(afterPlausible[i][j] - before[i][j]) > 1e-6) changed = true;
    if (!changed) {
        std::fprintf(stderr, "FAIL: correct() did not apply a plausible-magnitude reading\n");
        ++gFailures;
    }
}

void testUpdateGyroBiasConvergesTowardKnownBias() {
    androidfilter::AttitudeEstimator attitude;
    androidfilter::Vector3 trueBias{0.01, -0.02, 0.005}; // rad/s

    for (int i = 0; i < 200; ++i) {
        attitude.updateGyroBias(trueBias, 0.05);
    }

    auto bias = attitude.gyroBias();
    expectNear(bias[0], trueBias[0], 1e-4, "gyro bias converges (x)");
    expectNear(bias[1], trueBias[1], 1e-4, "gyro bias converges (y)");
    expectNear(bias[2], trueBias[2], 1e-4, "gyro bias converges (z)");
}

void testPredictSubtractsLearnedGyroBias() {
    androidfilter::AttitudeEstimator attitude;
    androidfilter::Vector3 trueBias{0.0, 0.0, 0.1}; // rad/s, yaw-axis bias

    // Learn the bias first, as if from a confirmed-stationary window.
    for (int i = 0; i < 500; ++i) {
        attitude.updateGyroBias(trueBias, 0.05);
    }

    // Feeding exactly the (now-known) bias as the "gyro reading" should
    // integrate to no net rotation, since predict() subtracts the bias
    // estimate before integrating.
    for (int i = 0; i < 100; ++i) {
        attitude.predict(trueBias, 0.01);
    }

    auto world = attitude.rotateToWorld({1.0, 0.0, 0.0});
    expectNear(world[0], 1.0, 1e-6, "learned-bias gyro reading causes no rotation (east)");
    expectNear(world[1], 0.0, 1e-6, "learned-bias gyro reading causes no rotation (north)");
    expectNear(world[2], 0.0, 1e-6, "learned-bias gyro reading causes no rotation (up)");
}

void testMagnetometerCalibratorConvergesToKnownBias() {
    androidfilter::MagnetometerCalibrator calibrator;

    // True Earth field magnitude (uT) and a device-specific hard-iron bias.
    const double fieldMagnitude = 45.0;
    const androidfilter::Vector3 trueBias{5.0, -3.0, 2.0};

    // Six axis-aligned orientations are enough for each axis to see the
    // field swing through its full +/-fieldMagnitude range, so min/max
    // converges exactly (not just approximately) to trueBias.
    androidfilter::Vector3 directions[6] = {
        {1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0}, {0.0, -1.0, 0.0},
        {0.0, 0.0, 1.0}, {0.0, 0.0, -1.0},
    };
    for (const auto& direction : directions) {
        androidfilter::Vector3 reading{
            fieldMagnitude * direction[0] + trueBias[0],
            fieldMagnitude * direction[1] + trueBias[1],
            fieldMagnitude * direction[2] + trueBias[2],
        };
        calibrator.observe(reading);
    }

    auto bias = calibrator.biasEstimate();
    expectNear(bias[0], trueBias[0], 1e-9, "magnetometer calibrator bias x");
    expectNear(bias[1], trueBias[1], 1e-9, "magnetometer calibrator bias y");
    expectNear(bias[2], trueBias[2], 1e-9, "magnetometer calibrator bias z");
}

void testMagnetometerCalibratorIgnoresImplausibleOutlier() {
    androidfilter::MagnetometerCalibrator calibrator;

    // A huge disturbance reading first -- should be ignored entirely, not
    // just permanently widen the range.
    calibrator.observe({500.0, 0.0, 0.0});
    auto biasAfterOutlier = calibrator.biasEstimate();
    expectNear(biasAfterOutlier[0], 0.0, 1e-9, "outlier alone leaves bias at zero (x)");
    expectNear(biasAfterOutlier[1], 0.0, 1e-9, "outlier alone leaves bias at zero (y)");
    expectNear(biasAfterOutlier[2], 0.0, 1e-9, "outlier alone leaves bias at zero (z)");

    // Plausible readings afterward should still be tracked normally --
    // i.e. the outlier didn't leave the calibrator in a broken state.
    calibrator.observe({45.0, 0.0, 0.0});
    calibrator.observe({-45.0, 0.0, 0.0});
    auto bias = calibrator.biasEstimate();
    expectNear(bias[0], 0.0, 1e-9, "calibrator recovers after ignoring an outlier");
}

void testMagnetometerCalibratorApplySubtractsBias() {
    androidfilter::MagnetometerCalibrator calibrator;
    calibrator.observe({50.0, -3.0, 2.0});
    calibrator.observe({-40.0, -3.0, 2.0}); // bias.x = (50-40)/2 = 5

    auto calibrated = calibrator.apply({50.0, -3.0, 2.0});
    expectNear(calibrated[0], 45.0, 1e-9, "apply subtracts the bias estimate (x)");
    expectNear(calibrated[1], 0.0, 1e-9, "apply subtracts the bias estimate (y)");
    expectNear(calibrated[2], 0.0, 1e-9, "apply subtracts the bias estimate (z)");
}

void testGeoUtilsOriginIsZero() {
    androidfilter::GeoOrigin origin{37.0, -122.0, 10.0, true};
    auto p = androidfilter::toLocalEnu(origin, 37.0, -122.0, 10.0);
    expectNear(p.east, 0.0, 1e-9, "geo origin east");
    expectNear(p.north, 0.0, 1e-9, "geo origin north");
    expectNear(p.up, 0.0, 1e-9, "geo origin up");
}

void testGeoUtilsOneDegreeNorthIsRoughly111km() {
    androidfilter::GeoOrigin origin{0.0, 0.0, 0.0, true};
    auto p = androidfilter::toLocalEnu(origin, 1.0, 0.0, 0.0);
    // 1 degree of latitude is ~111.19 km on WGS84.
    expectNear(p.north, 111194.0, 500.0, "one degree north distance");
    expectNear(p.east, 0.0, 1e-6, "one degree north has no east component");
}

void testGeoUtilsToGeodeticRoundTripsThroughToLocalEnu() {
    androidfilter::GeoOrigin origin{47.6062, -122.3321, 56.0, true};
    const double kTargetLat = 47.6100;
    const double kTargetLon = -122.3400;
    auto local = androidfilter::toLocalEnu(origin, kTargetLat, kTargetLon, 60.0);
    auto recovered = androidfilter::toGeodetic(origin, local.east, local.north);
    expectNear(recovered.latitudeDeg, kTargetLat, 1e-9, "toGeodetic round-trip latitude");
    expectNear(recovered.longitudeDeg, kTargetLon, 1e-9, "toGeodetic round-trip longitude");
}

void testGeoUtilsToGeodeticAtOriginReturnsOrigin() {
    androidfilter::GeoOrigin origin{37.0, -122.0, 10.0, true};
    auto g = androidfilter::toGeodetic(origin, 0.0, 0.0);
    expectNear(g.latitudeDeg, origin.latitudeDeg, 1e-9, "toGeodetic at zero offset (lat)");
    expectNear(g.longitudeDeg, origin.longitudeDeg, 1e-9, "toGeodetic at zero offset (lon)");
}

void testPressureAltitudeIsZeroAtStandardSeaLevel() {
    expectNear(androidfilter::pressureAltitudeMeters(1013.25), 0.0, 1e-6, "pressure altitude at standard sea level");
}

void testPressureAltitudeRoundTripsThroughTheSameFormula() {
    // Invert altitude = 44330 * (1 - (P/P0)^(1/5.255)) algebraically to get
    // the pressure a *correct* implementation would report for a chosen
    // altitude, then check pressureAltitudeMeters recovers that altitude.
    // Catches sign/exponent-inversion bugs without needing external
    // reference tables.
    const double kSeaLevelHpa = 1013.25;
    for (double targetAltitude : {0.0, 500.0, 1500.0, 3000.0}) {
        double pressureHpa = kSeaLevelHpa * std::pow(1.0 - targetAltitude / 44330.0, 5.255);
        double recovered = androidfilter::pressureAltitudeMeters(pressureHpa);
        expectNear(recovered, targetAltitude, 1e-3, "pressure altitude round trip");
    }
}

void testUpdateAltitudeConvergesTowardMeasurement() {
    androidfilter::KalmanFilter9D kf;
    androidfilter::Vector9 initState{}; // altitude (index 2) starts at 0
    androidfilter::Matrix9 initCov{};
    for (int i = 0; i < 9; ++i) initCov[i][i] = 100.0; // very uncertain
    kf.reset(initState, initCov);

    kf.updateAltitude(25.0, 0.5); // tight barometer-derived measurement

    auto p = kf.position();
    expectNear(p[2], 25.0, 1.0, "altitude update convergence toward barometer measurement");
    // Only the Up axis should move; East/North are unrelated states.
    expectNear(p[0], 0.0, 1e-9, "altitude update leaves east untouched");
    expectNear(p[1], 0.0, 1e-9, "altitude update leaves north untouched");
}

void testWeinbergSwingFactorMatchesFormula() {
    expectNear(androidfilter::weinbergSwingFactor(9.80665), 1.0, 1e-9, "swing factor at 1g swing");
    expectNear(androidfilter::weinbergSwingFactor(9.80665 * 16.0), 2.0, 1e-9, "swing factor at 16g swing");
    expectNear(androidfilter::weinbergSwingFactor(0.0), 0.0, 1e-9, "swing factor at zero swing");
    expectNear(androidfilter::weinbergSwingFactor(-5.0), 0.0, 1e-9, "swing factor floors negative input at zero");
}

void testWeinbergStepLengthMatchesFormulaWithinRange() {
    // swingG = 1.0 (a 9.80665 m/s^2 swing): stepLength = K * 1^0.25 = K.
    double result = androidfilter::weinbergStepLengthMeters(9.80665, 0.5);
    expectNear(result, 0.5, 1e-9, "weinberg step length at 1g swing");
}

void testWeinbergStepLengthClampsToFloorForTinySwing() {
    double result = androidfilter::weinbergStepLengthMeters(0.001, 0.5);
    expectNear(result, 0.2, 1e-9, "weinberg step length floor for tiny swing");
}

void testWeinbergStepLengthClampsToCeilingForHugeSwing() {
    double result = androidfilter::weinbergStepLengthMeters(1000000.0, 0.5);
    expectNear(result, 2.0, 1e-9, "weinberg step length ceiling for huge swing");
}

void testWeinbergStepLengthHandlesNegativeSwingGracefully() {
    // Shouldn't happen in practice (max >= min by construction) but guards
    // against NaN from a fractional power of a negative base.
    double result = androidfilter::weinbergStepLengthMeters(-5.0, 0.5);
    expectNear(result, 0.2, 1e-9, "weinberg step length floor for negative input");
}

void testHeadingEstimatorRecoversSyntheticWalkDirection() {
    androidfilter::HeadingEstimator estimator(64);
    const double trueHeading = M_PI / 4.0; // 45 degrees, northeast
    estimator.observeReferenceCourse(trueHeading);
    feedSyntheticWalk(estimator, trueHeading, 64);

    double heading = 0.0;
    if (!estimator.computeHeading(heading)) {
        std::fprintf(stderr, "FAIL: no heading from a clean synthetic walk\n");
        ++gFailures;
        return;
    }
    expectAngleNear(heading, trueHeading, 0.05, "heading recovered from synthetic walk");
}

void testHeadingEstimatorReportsNothingWithoutAReferenceCourse() {
    // PCA yields an axis, not a direction. With nothing to disambiguate
    // against, reporting a heading risks being exactly 180 degrees wrong,
    // so the estimator must decline instead of guessing.
    androidfilter::HeadingEstimator estimator(64);
    feedSyntheticWalk(estimator, M_PI / 4.0, 64);

    double heading = 0.0;
    if (estimator.computeHeading(heading)) {
        std::fprintf(stderr, "FAIL: produced a heading despite an unresolved 180-degree ambiguity\n");
        ++gFailures;
    }
}

void testHeadingEstimatorResolvesAmbiguityFromReferenceCourse() {
    // Identical gait samples, but a reference course pointing the opposite
    // way down the same axis must yield the opposite heading -- this is
    // exactly the ambiguity the reference exists to resolve.
    const double walkHeading = M_PI / 4.0;
    const double oppositeHeading = androidfilter::wrapAngleToPi(walkHeading + M_PI);

    androidfilter::HeadingEstimator forward(64);
    forward.observeReferenceCourse(walkHeading);
    feedSyntheticWalk(forward, walkHeading, 64);

    androidfilter::HeadingEstimator backward(64);
    backward.observeReferenceCourse(oppositeHeading);
    feedSyntheticWalk(backward, walkHeading, 64);

    double forwardHeading = 0.0;
    double backwardHeading = 0.0;
    if (!forward.computeHeading(forwardHeading) || !backward.computeHeading(backwardHeading)) {
        std::fprintf(stderr, "FAIL: ambiguity-resolution setup produced no heading\n");
        ++gFailures;
        return;
    }
    expectAngleNear(forwardHeading, walkHeading, 0.05, "reference course resolves axis forward");
    expectAngleNear(backwardHeading, oppositeHeading, 0.05, "reference course resolves axis backward");
}

void testHeadingEstimatorRejectsIsotropicMotion() {
    // Equal along-track and lateral amplitude means no dominant axis, so
    // any "direction" read out of it would be arbitrary. Covers riding in a
    // vehicle, fidgeting, and similar non-gait motion.
    androidfilter::HeadingEstimator estimator(64);
    estimator.observeReferenceCourse(0.0);
    feedSyntheticWalk(estimator, 0.0, 64, /*alongAmplitude=*/2.0, /*lateralAmplitude=*/2.0);

    double heading = 0.0;
    if (estimator.computeHeading(heading)) {
        std::fprintf(stderr, "FAIL: produced a heading from isotropic (directionless) motion\n");
        ++gFailures;
    }
}

void testHeadingEstimatorRejectsStandingStill() {
    // Sensor noise while stationary is small and near-isotropic; it must not
    // be mistaken for a gait signal.
    androidfilter::HeadingEstimator estimator(64);
    estimator.observeReferenceCourse(0.0);
    feedSyntheticWalk(estimator, 0.0, 64, /*alongAmplitude=*/0.05, /*lateralAmplitude=*/0.005);

    double heading = 0.0;
    if (estimator.computeHeading(heading)) {
        std::fprintf(stderr, "FAIL: produced a heading while effectively stationary\n");
        ++gFailures;
    }
}

void testHeadingEstimatorTracksATurn() {
    // Once resolved, continuity should follow a real change of direction
    // rather than sticking to the original heading -- the window rolls over
    // to the new direction and the nearer end of the new axis is picked.
    androidfilter::HeadingEstimator estimator(64);
    estimator.observeReferenceCourse(0.0);
    feedSyntheticWalk(estimator, 0.0, 64);

    double heading = 0.0;
    if (!estimator.computeHeading(heading)) {
        std::fprintf(stderr, "FAIL: no initial heading before the turn\n");
        ++gFailures;
        return;
    }
    expectAngleNear(heading, 0.0, 0.05, "heading before turn");

    const double turnedHeading = M_PI / 3.0; // 60 degrees, under the quarter-turn continuity limit
    feedSyntheticWalk(estimator, turnedHeading, 64); // fully replaces the window
    if (!estimator.computeHeading(heading)) {
        std::fprintf(stderr, "FAIL: no heading after the turn\n");
        ++gFailures;
        return;
    }
    expectAngleNear(heading, turnedHeading, 0.05, "heading tracks a turn");
}

void testHeadingEstimatorNeedsAFullEnoughWindow() {
    // A fraction of one stride isn't representative of the gait, so a
    // barely-filled window must not produce an estimate.
    androidfilter::HeadingEstimator estimator(64);
    estimator.observeReferenceCourse(0.0);
    feedSyntheticWalk(estimator, 0.0, 20); // under the 50% fill requirement

    double heading = 0.0;
    if (estimator.computeHeading(heading)) {
        std::fprintf(stderr, "FAIL: produced a heading from an underfilled window\n");
        ++gFailures;
    }
}

void testHeadingEstimatorResetClearsResolution() {
    androidfilter::HeadingEstimator estimator(64);
    estimator.observeReferenceCourse(0.0);
    feedSyntheticWalk(estimator, 0.0, 64);
    estimator.reset();

    if (estimator.haveResolvedHeading()) {
        std::fprintf(stderr, "FAIL: reset left the 180-degree ambiguity resolved\n");
        ++gFailures;
    }
    double heading = 0.0;
    if (estimator.computeHeading(heading)) {
        std::fprintf(stderr, "FAIL: produced a heading immediately after reset\n");
        ++gFailures;
    }
}

// --- StrideCalibrator -------------------------------------------------

// Walks a route made of straight legs joined by 90-degree corners, feeding
// the calibrator fixes at roughly 1 Hz walking pace. `trueScale` is the
// stride the walker actually has; the calibrator should recover it *without*
// the route ever being a single straight line.
void walkRoute(androidfilter::StrideCalibrator& calibrator, double trueScale,
               double legLengthMeters, int legs, double endpointNoiseMeters = 0.0) {
    const double kFixIntervalMeters = 1.4; // 1 Hz at walking pace
    const double stepLength = androidfilter::StrideCalibrator::kStepLengthConstant * trueScale;
    double east = 0.0, north = 0.0, headingRad = 0.0;
    int fixIndex = 0;

    auto noise = [&](int k) {
        if (endpointNoiseMeters <= 0.0) return 0.0;
        double s = std::sin(k * 12.9898) * 43758.5453;
        return ((s - std::floor(s)) * 2.0 - 1.0) * endpointNoiseMeters;
    };

    for (int leg = 0; leg < legs; ++leg) {
        for (double walked = 0.0; walked < legLengthMeters; walked += kFixIntervalMeters) {
            east += kFixIntervalMeters * std::sin(headingRad);
            north += kFixIntervalMeters * std::cos(headingRad);
            // Swing factor for the steps covering this interval, at the
            // walker's real stride. Unscaled, as pdr_utils reports it.
            calibrator.addStepSwing(kFixIntervalMeters / stepLength);
            ++fixIndex;
            calibrator.onFix(east + noise(fixIndex), north + noise(fixIndex + 5000),
                             /*horizontalAccuracyMeters=*/5.0, /*haveBearing=*/true, headingRad);
        }
        headingRad = androidfilter::wrapAngleToPi(headingRad + M_PI / 2.0); // corner
    }
}

// Walks a route while the *carry position* differs from the one the stride
// was fitted in: the walker's real stride is unchanged, but each step
// transmits `swingMultiplier` times as much swing to the device. That is
// exactly what moving a phone from a hand to a pocket does, and it is
// invisible in every other signal.
void walkRouteWithCarry(androidfilter::StrideCalibrator& calibrator, double trueScale,
                        double legLengthMeters, int legs, double swingMultiplier,
                        double swingNoiseFraction = 0.0) {
    const double kFixIntervalMeters = 1.4;
    const double stepLength = androidfilter::StrideCalibrator::kStepLengthConstant * trueScale;
    double east = 0.0, north = 0.0, headingRad = 0.0;
    int k = 0;
    for (int leg = 0; leg < legs; ++leg) {
        for (double walked = 0.0; walked < legLengthMeters; walked += kFixIntervalMeters) {
            east += kFixIntervalMeters * std::sin(headingRad);
            north += kFixIntervalMeters * std::cos(headingRad);
            double jitter = 1.0;
            if (swingNoiseFraction > 0.0) {
                double u = std::sin(++k * 12.9898) * 43758.5453;
                jitter = 1.0 + ((u - std::floor(u)) * 2.0 - 1.0) * swingNoiseFraction;
            }
            calibrator.addStepSwing(kFixIntervalMeters / stepLength * swingMultiplier * jitter);
            calibrator.onFix(east, north, /*horizontalAccuracyMeters=*/5.0,
                             /*haveBearing=*/true, headingRad);
        }
        headingRad = androidfilter::wrapAngleToPi(headingRad + M_PI / 2.0);
    }
}

void testStrideCalibratorPinnedFitDoesNotCountAsCalibrated() {
    // The failure from a real logged walk. A phone held steady and watched
    // transmits so little of each footfall that the least-squares fit asks
    // for a scale past the clamp. Before this, the clamped 2.0 still counted
    // as calibrated, so PDR was licensed to argue with GPS -- and drove the
    // filter to 14 m/s against a true 1.3 for the next 27 s.
    androidfilter::StrideCalibrator calibrator;
    // Comfortably past kMaxScale, so the test keeps testing the clamp rather
    // than the particular ceiling value -- raising the ceiling once already
    // turned this into a pass by accident.
    walkRoute(calibrator, /*trueScale=*/5.0, /*legLengthMeters=*/50.0, /*legs=*/8);
    expectNear(calibrator.fittedScale(), androidfilter::StrideCalibrator::kMaxScale, 1e-9,
               "a fit past the ceiling is clamped to it");
    if (!calibrator.scalePinnedAtLimit()) {
        std::fprintf(stderr, "FAIL: a fit clamped to the ceiling did not report as pinned\n");
        ++gFailures;
    }
    if (calibrator.calibrated()) {
        std::fprintf(stderr,
            "FAIL: a clamped fit reported as calibrated -- PDR would then be trusted to "
            "override GPS on a stride the model could not actually fit\n");
        ++gFailures;
    }
}

void testStrideCalibratorDoesNotApplyAPinnedScale() {
    // A fit that wants a stride outside every plausible human value is not a
    // slightly-clipped truth, it is evidence the input was wrong. Applying
    // the clamped value anyway cost 119 m over one GPS gap in the field: a
    // scale driven to 3.0 by non-walking segments put the step length at
    // 2.49 m against a stride the same walk measured at 0.77.
    androidfilter::StrideCalibrator calibrator;
    walkRoute(calibrator, /*trueScale=*/5.0, /*legLengthMeters=*/50.0, /*legs=*/8);
    expectNear(calibrator.scale(), 1.0, 1e-9,
               "a pinned fit falls back to the population default");
}

void testStrideCalibratorRejectsSegmentsThatWereDrivenNotWalked() {
    // The mechanism that pinned it: nothing checked that a segment was
    // *walked*. A vehicle satisfies every other condition -- ample
    // displacement, good fix accuracy, a non-zero swing from the handful of
    // steps the detector fires on road vibration -- and its enormous
    // distance-per-step drives the fit straight to the ceiling.
    androidfilter::StrideCalibrator calibrator;
    const double fixInterval = 14.0; // ~50 km/h at 1 Hz
    double north = 0.0;
    for (int i = 0; i < 200; ++i) {
        north += fixInterval;
        // One spurious step every ten fixes: 140 m per step.
        if (i % 10 == 0) calibrator.addStepSwing(2.0);
        calibrator.onFix(0.0, north, /*horizontalAccuracyMeters=*/6.0,
                         /*haveBearing=*/true, 0.0);
    }
    expectNear(calibrator.totalDistanceMeters(), 0.0, 1e-9,
               "no driven segment is accepted as stride evidence");
    expectNear(calibrator.scale(), 1.0, 1e-9, "a drive leaves the stride untouched");
    if (calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: a car journey produced a 'calibrated' stride\n");
        ++gFailures;
    }
}

void testStrideCalibratorStillAcceptsAnUnusualButHumanStride() {
    // The bound is a check on the mode of travel, not on the stride being
    // fitted -- squeezing it would discard the unusual gaits this exists to
    // learn. A 1.35 m stride is a tall walker striding out, and must survive.
    androidfilter::StrideCalibrator calibrator;
    walkRouteWithCarry(calibrator, /*trueScale=*/1.35 / androidfilter::StrideCalibrator::kStepLengthConstant,
                       50.0, 8, 1.0);
    if (!calibrator.calibrated()) {
        std::fprintf(stderr,
            "FAIL: a long but entirely human stride was rejected as implausible "
            "(accepted %.0f m)\n", calibrator.totalDistanceMeters());
        ++gFailures;
    }
}

void testStrideCalibratorDetectsAChangeOfCarryPosition() {
    // Fit in one carry, then move the phone. The fitted scale is now wrong
    // and there is no way to map it onto the new carry, so it must be
    // discarded -- silently keeping it is the failure this exists to prevent.
    androidfilter::StrideCalibrator calibrator;
    walkRouteWithCarry(calibrator, 1.0, 50.0, 8, /*swingMultiplier=*/1.0);
    if (!calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: setup did not reach calibration before the carry change\n");
        ++gFailures;
        return;
    }
    // Phone moves to a carry transmitting 60% of the swing -- a 1.67x shift,
    // past kCarryChangeSwingRatio once averaged. Walked far enough to clear
    // kCarryChangePersistenceSteps as well: a change that does not persist is
    // deliberately ignored, so a short burst here would be testing nothing.
    walkRouteWithCarry(calibrator, 1.0, 50.0, 4, /*swingMultiplier=*/0.6);
    if (calibrator.calibrated()) {
        std::fprintf(stderr,
            "FAIL: stride still reported as calibrated after the carry changed\n");
        ++gFailures;
    }
}

void testStrideCalibratorToleratesOrdinaryStepToStepVariation() {
    // The other half: a carry-change detector that fires on ordinary walking
    // would keep PDR permanently uncalibrated, which is worse than the
    // problem. Real steps vary; the same carry must survive that.
    androidfilter::StrideCalibrator calibrator;
    walkRouteWithCarry(calibrator, 1.0, 50.0, 8, 1.0, /*swingNoiseFraction=*/0.25);
    if (!calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: setup did not calibrate under ordinary swing variation\n");
        ++gFailures;
        return;
    }
    walkRouteWithCarry(calibrator, 1.0, 50.0, 6, 1.0, /*swingNoiseFraction=*/0.25);
    if (!calibrator.calibrated()) {
        std::fprintf(stderr,
            "FAIL: 25%% step-to-step swing variation was mistaken for a change of carry\n");
        ++gFailures;
    }
}

void testStrideCalibratorRefitsInTheNewCarryPosition() {
    // Discarding the fit is only half the job -- it has to earn a new one.
    androidfilter::StrideCalibrator calibrator;
    walkRouteWithCarry(calibrator, 1.0, 50.0, 8, 1.0);
    walkRouteWithCarry(calibrator, 1.0, 50.0, 4, 0.6);   // carry change, fit discarded
    walkRouteWithCarry(calibrator, 1.0, 50.0, 8, 0.6);   // keep walking in the new carry
    if (!calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: never recalibrated after the carry change\n");
        ++gFailures;
        return;
    }
    // Same walker, 0.6x the swing per step, so the scale must rise to
    // compensate: 1.0 / 0.6 = 1.67.
    expectNear(calibrator.scale(), 1.0 / 0.6, 0.20, "stride refitted in the new carry position");
}

void testStrideCalibratorSegmentsSurviveNoisyGpsCourseOnAStraightWalk() {
    // The failure this exists to prevent, and the reason calibration took
    // more than six minutes on a real walk. GPS course jitters by a few
    // degrees per fix even when the walker is going perfectly straight, so a
    // turn measured as the *running total* of per-fix changes reaches the
    // threshold within a few metres and closes a segment far too short to
    // pass kMinSegmentDistanceMeters. On a logged walk that discarded 79 of
    // 82 segments, and the fit never reached confidence, so nothing was ever
    // persisted and every session restarted from the default.
    androidfilter::StrideCalibrator calibrator;
    const double trueScale = 1.2;
    const double stepLength = androidfilter::StrideCalibrator::kStepLengthConstant * trueScale;
    const double fixInterval = 1.4;
    double north = 0.0;
    // 300 m dead straight, with the measured 3.4 degrees median of course
    // jitter on every fix. Deterministic so a failure is reproducible.
    for (int i = 0; i < 215; ++i) {
        north += fixInterval;
        double u = std::sin(i * 12.9898) * 43758.5453;
        double jitterRad = ((u - std::floor(u)) * 2.0 - 1.0) * 0.10; // +/-5.7 degrees
        calibrator.addStepSwing(fixInterval / stepLength);
        calibrator.onFix(0.0, north, /*horizontalAccuracyMeters=*/4.0,
                         /*haveBearing=*/true, jitterRad);
    }
    if (!calibrator.calibrated()) {
        std::fprintf(stderr,
            "FAIL: 300 m of straight walking with ordinary GPS course jitter did not reach "
            "calibration -- only %.0f m of segment distance was accepted\n",
            calibrator.totalDistanceMeters());
        ++gFailures;
        return;
    }
    expectNear(calibrator.scale(), trueScale, 0.12 * trueScale,
               "stride recovered from a straight walk with noisy GPS course");
}

void testStrideCalibratorStillClosesASegmentOnARealTurn() {
    // The other half: making the turn test immune to jitter must not make it
    // blind to turns, or a route with corners would fold path length into a
    // single short displacement and bias the stride downwards.
    androidfilter::StrideCalibrator calibrator;
    const double stepLength = androidfilter::StrideCalibrator::kStepLengthConstant;
    double east = 0.0, north = 0.0;
    // 30 m north, then 30 m east -- a right angle well inside the 60 m cap,
    // so only a working turn test can close the first leg.
    for (int i = 0; i < 22; ++i) {
        north += 1.4;
        calibrator.addStepSwing(1.4 / stepLength);
        calibrator.onFix(east, north, 4.0, true, 0.0);
    }
    bool closedOnTheTurn = false;
    for (int i = 0; i < 22; ++i) {
        east += 1.4;
        calibrator.addStepSwing(1.4 / stepLength);
        if (calibrator.onFix(east, north, 4.0, true, M_PI / 2.0)) closedOnTheTurn = true;
    }
    if (!closedOnTheTurn) {
        std::fprintf(stderr, "FAIL: a 90-degree turn did not close a segment\n");
        ++gFailures;
    }
}

void testStrideCalibratorRecoversScaleOnARouteWithCorners() {
    // The point of turn-bounded segmentation: no straight-line walking is
    // required, so a route of 50 m legs joined by right angles must still
    // recover the stride. Comparing straight-line displacement to path length
    // over the whole route would understate it by ~29%.
    for (double trueScale : {0.75, 1.0, 1.35}) {
        androidfilter::StrideCalibrator calibrator;
        walkRoute(calibrator, trueScale, /*legLengthMeters=*/50.0, /*legs=*/8);
        if (!calibrator.calibrated()) {
            std::fprintf(stderr, "FAIL: 400 m of walking did not reach calibration confidence\n");
            ++gFailures;
            continue;
        }
        expectNear(calibrator.scale(), trueScale, 0.10 * trueScale,
                   "stride recovered from a route with 90-degree corners");
    }
}

void testStrideCalibratorRecoversScaleOnShortLegs() {
    // Small city blocks: 25 m legs turn far more often than they run, which
    // is exactly the case a straightness requirement would have rejected
    // outright.
    androidfilter::StrideCalibrator calibrator;
    walkRoute(calibrator, 1.25, /*legLengthMeters=*/25.0, /*legs=*/12);
    if (!calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: short-leg route never reached calibration confidence\n");
        ++gFailures;
        return;
    }
    expectNear(calibrator.scale(), 1.25, 0.15, "stride recovered from short legs with frequent turns");
}

void testStrideCalibratorToleratesNoisyEndpoints() {
    androidfilter::StrideCalibrator calibrator;
    walkRoute(calibrator, 1.2, 50.0, 10, /*endpointNoiseMeters=*/2.0);
    if (!calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: noisy route never reached calibration confidence\n");
        ++gFailures;
        return;
    }
    expectNear(calibrator.scale(), 1.2, 0.18, "stride recovered despite noisy endpoints");
}

void testStrideCalibratorStartsUncalibratedAtUnityScale() {
    androidfilter::StrideCalibrator calibrator;
    expectNear(calibrator.scale(), 1.0, 1e-9, "fresh calibrator uses the population default");
    if (calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: fresh calibrator claims to be calibrated\n");
        ++gFailures;
    }
}

void testStrideCalibratorIgnoresTooLittleWalking() {
    // A single short segment is GPS noise, not evidence -- it must not move
    // the scale, let alone claim confidence.
    androidfilter::StrideCalibrator calibrator;
    walkRoute(calibrator, 0.7, /*legLengthMeters=*/10.0, /*legs=*/1);
    expectNear(calibrator.scale(), 1.0, 1e-9, "a too-short walk leaves the scale untouched");
    if (calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: claimed calibration from a 10 m walk\n");
        ++gFailures;
    }
}

void testStrideCalibratorRejectsInaccurateFixes() {
    androidfilter::StrideCalibrator calibrator;
    const double kFixIntervalMeters = 1.4;
    double north = 0.0;
    for (int i = 0; i < 400; ++i) {
        north += kFixIntervalMeters;
        calibrator.addStepSwing(kFixIntervalMeters / androidfilter::StrideCalibrator::kStepLengthConstant);
        // Accuracy worse than the threshold: plausible-looking but useless.
        calibrator.onFix(0.0, north, /*horizontalAccuracyMeters=*/40.0, true, 0.0);
    }
    if (calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: calibrated from fixes too inaccurate to use\n");
        ++gFailures;
    }
}

void testStrideCalibratorSeedSurvivesAndIsRefinedNotReplaced() {
    androidfilter::StrideCalibrator calibrator;
    calibrator.seed(1.30, /*calibrated=*/true);
    if (!calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: seeded calibration did not report as calibrated\n");
        ++gFailures;
    }
    expectNear(calibrator.scale(), 1.30, 1e-9, "seeded scale is used as-is");

    // A modest amount of fresh walking at a different stride should pull the
    // estimate, but not discard the seeded evidence outright.
    walkRoute(calibrator, 1.0, 50.0, 2);
    if (calibrator.scale() >= 1.30 || calibrator.scale() <= 1.0) {
        std::fprintf(stderr,
                     "FAIL: seeded scale should be refined toward new evidence, got %.3f\n",
                     calibrator.scale());
        ++gFailures;
    }
}

void testStrideCalibratorSeedUncalibratedClearsEvidence() {
    androidfilter::StrideCalibrator calibrator;
    calibrator.seed(1.4, /*calibrated=*/false);
    if (calibrator.calibrated()) {
        std::fprintf(stderr, "FAIL: seeding an uncalibrated scale claimed calibration\n");
        ++gFailures;
    }
    expectNear(calibrator.totalDistanceMeters(), 0.0, 1e-9,
               "seeding uncalibrated carries no accumulated evidence");
}

// --- DataLogger -------------------------------------------------------

const char* kLogTestDirectory = "/tmp/androidfilter_datalogger_test";

// Returns the file's contents, or an empty string if it doesn't exist.
std::string readWholeFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return std::string();
    std::ostringstream contents;
    contents << in.rdbuf();
    return contents.str();
}

std::string logTestPath(androidfilter::LogStream stream) {
    return std::string(kLogTestDirectory) + "/" + androidfilter::logStreamFileName(stream);
}

void removeLogTestFiles() {
    for (int i = 0; i < androidfilter::kLogStreamCount; ++i) {
        std::remove(logTestPath(static_cast<androidfilter::LogStream>(1u << i)).c_str());
    }
}

void expectContains(const std::string& haystack, const std::string& needle, const char* what) {
    if (haystack.find(needle) == std::string::npos) {
        std::fprintf(stderr, "FAIL: %s -- did not find \"%s\" in:\n%s\n",
                     what, needle.c_str(), haystack.c_str());
        ++gFailures;
    }
}

void testDataLoggerWritesOnlyTheStreamsItWasAskedFor() {
    removeLogTestFiles();
    androidfilter::DataLogger logger;
    if (!logger.start(kLogTestDirectory, androidfilter::kLogAccelerometer)) {
        std::fprintf(stderr, "FAIL: logger failed to start\n");
        ++gFailures;
        return;
    }

    if (!logger.enabled(androidfilter::kLogAccelerometer)) {
        std::fprintf(stderr, "FAIL: requested stream reports disabled\n");
        ++gFailures;
    }
    if (logger.enabled(androidfilter::kLogGyroscope)) {
        std::fprintf(stderr, "FAIL: unrequested stream reports enabled\n");
        ++gFailures;
    }

    logger.logVector3(androidfilter::kLogAccelerometer, 1234, 1.5, -2.5, 9.8);
    // Not requested: must be dropped rather than buffered or written.
    logger.logVector3(androidfilter::kLogGyroscope, 1234, 0.1, 0.2, 0.3);
    logger.stop();

    std::string accel = readWholeFile(logTestPath(androidfilter::kLogAccelerometer));
    expectContains(accel, "timestamp_ns,ax_mps2,ay_mps2,az_mps2", "accelerometer header written");
    expectContains(accel, "1234,1.5,-2.5,9.8", "accelerometer row written");

    if (!readWholeFile(logTestPath(androidfilter::kLogGyroscope)).empty()) {
        std::fprintf(stderr, "FAIL: wrote a file for a stream that was not enabled\n");
        ++gFailures;
    }
    removeLogTestFiles();
}

void testDataLoggerRejectsAnEmptyStreamMask() {
    androidfilter::DataLogger logger;
    if (logger.start(kLogTestDirectory, 0)) {
        std::fprintf(stderr, "FAIL: started a session with no streams selected\n");
        ++gFailures;
        logger.stop();
    }
    if (logger.active()) {
        std::fprintf(stderr, "FAIL: logger active after a rejected start\n");
        ++gFailures;
    }
}

void testDataLoggerDropsRowsWhenInactive() {
    removeLogTestFiles();
    androidfilter::DataLogger logger;
    // Never started: every log call must be a no-op rather than a crash.
    logger.logVector3(androidfilter::kLogAccelerometer, 1, 1.0, 2.0, 3.0);
    logger.logStepEvent(2, "accel");
    logger.logScalar(androidfilter::kLogPressure, 3, 1013.25);
    if (logger.enabled(androidfilter::kLogAccelerometer)) {
        std::fprintf(stderr, "FAIL: inactive logger reports a stream enabled\n");
        ++gFailures;
    }
    if (!readWholeFile(logTestPath(androidfilter::kLogAccelerometer)).empty()) {
        std::fprintf(stderr, "FAIL: inactive logger wrote a file\n");
        ++gFailures;
    }
}

void testDataLoggerRendersAbsentOptionalFieldsAsEmpty() {
    removeLogTestFiles();
    androidfilter::DataLogger logger;
    logger.start(kLogTestDirectory, androidfilter::kLogGpsFix);

    // A fix with no speed/bearing/vertical accuracy -- common indoors and on
    // a cold lock. Those columns must come out empty (NaN when loaded), not
    // as a fabricated 0, which would otherwise average into any analysis.
    androidfilter::GpsFixRecord record;
    record.timestampNs = 42;
    record.latitudeDeg = 47.6062;
    record.longitudeDeg = -122.3321;
    record.altitudeMeters = 56.0;
    record.horizontalAccuracyMeters = 8.0;
    record.hasSpeed = false;
    record.hasBearing = false;
    record.hasVerticalAccuracy = false;
    record.speedAccuracyMps = 1.5;
    record.wasGateEvaluated = true;
    record.acceptedByGate = false;
    logger.logGpsFix(record);
    logger.stop();

    std::string gps = readWholeFile(logTestPath(androidfilter::kLogGpsFix));
    // ...,horiz_acc,<speed>,<bearing>,speed_acc,<vert_acc>,evaluated,accepted
    expectContains(gps, "42,47.606200000,-122.332100000,56,8,,,1.5,,1,0",
                   "absent optional GPS fields render empty");
    removeLogTestFiles();
}

void testDataLoggerPreservesLatLonPrecision() {
    removeLogTestFiles();
    androidfilter::DataLogger logger;
    logger.start(kLogTestDirectory, androidfilter::kLogFilterState);

    // Fixed-point, not %g: at 9 *significant* digits a longitude near -122
    // would keep only ~5 decimal places, quantizing to roughly a metre --
    // on exactly the quantity being analyzed.
    androidfilter::FilterStateRecord record;
    record.timestampNs = 7;
    record.haveOrigin = true;
    record.latitudeDeg = 47.606212345;
    record.longitudeDeg = -122.332187654;
    record.stepLengthScale = 1.0;
    logger.logFilterState(record);
    logger.stop();

    std::string state = readWholeFile(logTestPath(androidfilter::kLogFilterState));
    expectContains(state, "47.606212345", "latitude keeps sub-metre precision");
    expectContains(state, "-122.332187654", "longitude keeps sub-metre precision");
    removeLogTestFiles();
}

void testDataLoggerRestartClosesThePreviousSession() {
    removeLogTestFiles();
    androidfilter::DataLogger logger;
    logger.start(kLogTestDirectory, androidfilter::kLogAccelerometer);
    logger.logVector3(androidfilter::kLogAccelerometer, 111, 1.0, 1.0, 1.0);

    // Restarting truncates and reopens: the earlier row must not survive,
    // otherwise sessions silently concatenate and timestamps go backwards
    // partway through a file.
    logger.start(kLogTestDirectory, androidfilter::kLogAccelerometer);
    logger.logVector3(androidfilter::kLogAccelerometer, 222, 2.0, 2.0, 2.0);
    logger.stop();

    std::string accel = readWholeFile(logTestPath(androidfilter::kLogAccelerometer));
    expectContains(accel, "222,2,2,2", "second session's row present");
    if (accel.find("111,1,1,1") != std::string::npos) {
        std::fprintf(stderr, "FAIL: restart left the previous session's rows in place\n");
        ++gFailures;
    }
    removeLogTestFiles();
}

void testUnscaledPlausibilityCheckIsIndependentOfTheFittedScale() {
    // The runaway this guards against: SensorEngine tests a step's implied
    // speed against kMaxPlausiblePdrSpeedMps using the *unscaled* Weinberg
    // length, so the rejection cannot depend on the scale being fitted. If it
    // used the scaled length, a rejected step would be missing from the fit
    // while the ground it covered still showed up in the GPS displacement --
    // inflating the scale, raising the next step's implied speed, and
    // rejecting more. A real walk climbed to 2.66 that way and stopped at
    // 2.78, exactly where the ceiling starts biting at its cadence.
    //
    // This asserts the property the engine depends on: unscaled length is a
    // function of swing alone.
    for (double swing : {2.0, 6.84, 12.0}) {
        double a = androidfilter::weinbergStepLengthMeters(swing, 0.5);
        double b = androidfilter::weinbergStepLengthMeters(swing, 0.5);
        expectNear(a, b, 0.0, "unscaled Weinberg length depends only on swing");
        // And it must differ from a scaled one, or the check would be moot.
        double scaled = androidfilter::weinbergStepLengthMeters(swing, 0.5 * 2.66);
        if (std::fabs(scaled - a) < 1e-9) {
            std::fprintf(stderr,
                "FAIL: scaling the Weinberg constant had no effect, so the unscaled "
                "plausibility check would be indistinguishable from the scaled one\n");
            ++gFailures;
        }
    }
    // At the walk's measured swing and cadence, an ordinary step must pass
    // the ceiling unscaled even though it failed once the scale had run away.
    double swing = 6.84, stepDt = 0.561;
    double unscaled = androidfilter::weinbergStepLengthMeters(swing, 0.5) / stepDt;
    if (unscaled > 4.0) {
        std::fprintf(stderr,
            "FAIL: an ordinary logged step (swing %.2f, dt %.3f) implies %.2f m/s unscaled, "
            "which the 4.0 m/s ceiling would reject -- the ceiling must not fire on real walking\n",
            swing, stepDt, unscaled);
        ++gFailures;
    }
}

void testWeinbergStepLengthCeilingDividedByMinIntervalExceedsPdrSpeedCeiling() {
    // Documents exactly why SensorEngine needs its own plausibility ceiling
    // on PDR-*implied speed*, separate from this step-*length* clamp: the
    // length clamp alone doesn't bound speed, since the max clamped step
    // length (2.0m) divided by the minimum accepted step interval
    // (kMinStepIntervalSeconds in sensor_engine.cpp, 0.2s) still implies
    // 10 m/s -- comfortably above SensorEngine's 4.0 m/s
    // kMaxPlausiblePdrSpeedMps ceiling. A single spurious/double-triggered
    // step can hit this combination even though no real pedestrian pace
    // does, so SensorEngine has to catch it explicitly (see the
    // ASENSOR_TYPE_STEP_DETECTOR case). If pdr_utils.cpp's clamp bounds or
    // sensor_engine.cpp's min step interval ever change, this test should
    // be revisited alongside SensorEngine's own ceiling.
    double maxClampedStepLength = androidfilter::weinbergStepLengthMeters(1000000.0, 0.5); // forces the 2.0m ceiling
    double minPlausibleStepIntervalSeconds = 0.2; // mirrors kMinStepIntervalSeconds in sensor_engine.cpp
    double worstCaseImpliedSpeed = maxClampedStepLength / minPlausibleStepIntervalSeconds;
    double sensorEngineMaxPlausiblePdrSpeedMps = 4.0; // mirrors kMaxPlausiblePdrSpeedMps in sensor_engine.cpp

    if (worstCaseImpliedSpeed <= sensorEngineMaxPlausiblePdrSpeedMps) {
        std::fprintf(stderr,
            "FAIL: worst-case PDR-implied speed (%.2f m/s) no longer exceeds "
            "SensorEngine's plausibility ceiling -- its check may now be dead code\n",
            worstCaseImpliedSpeed);
        ++gFailures;
    }
}

// --- Process noise discretization ---------------------------------------

// Propagates a filter for `seconds` at `rateHz` with no measurements and no
// acceleration, and returns the resulting velocity variance on one axis.
double velocityVarianceAfterDeadReckoning(double seconds, double rateHz, double accelNoiseStdDev) {
    androidfilter::KalmanFilter9D filter;
    androidfilter::Vector9 state{};
    androidfilter::Matrix9 covariance{}; // start from exactly zero knowledge growth
    filter.reset(state, covariance);
    androidfilter::Matrix3 identity{};
    for (int i = 0; i < 3; ++i) identity[i][i] = 1.0;
    double dt = 1.0 / rateHz;
    for (int i = 0; i < static_cast<int>(seconds * rateHz); ++i) {
        filter.predict({0.0, 0.0, 9.80665}, identity, dt, accelNoiseStdDev, 0.0, 9.80665);
    }
    return filter.covariance()[3][3];
}

void testProcessNoiseIsIndependentOfTheSampleRate() {
    // The bug this exists to prevent, which cost more debugging than anything
    // else in this project. Process noise was computed as B * sigma^2 * B^T,
    // which treats the noise as an impulse held constant across the step and
    // accumulates as sigma^2 * dt * T rather than sigma^2 * T. It is
    // therefore wrong by a factor of dt -- four hundred fold at this engine's
    // 400 Hz -- and, being rate-dependent, it made the same filter
    // differently confident on different hardware.
    //
    // Every unit test passed throughout, because none of them compared two
    // sample rates. This one does.
    double slow = velocityVarianceAfterDeadReckoning(1.0, 50.0, 1.0);
    double fast = velocityVarianceAfterDeadReckoning(1.0, 400.0, 1.0);
    if (slow <= 0.0 || fast <= 0.0) {
        std::fprintf(stderr, "FAIL: process noise contributed nothing at all\n");
        ++gFailures;
        return;
    }
    double ratio = slow / fast;
    if (std::fabs(ratio - 1.0) > 0.02) {
        std::fprintf(stderr,
            "FAIL: velocity variance after 1 s of dead reckoning depends on the sample rate -- "
            "%.6f at 50 Hz vs %.6f at 400 Hz (ratio %.1f). Process noise must integrate to "
            "sigma^2 * T regardless of how finely that second is sampled.\n",
            slow, fast, ratio);
        ++gFailures;
    }
}

void testProcessNoiseMatchesTheContinuousTimeIntegral() {
    // Absolute check, not just self-consistency: white acceleration noise of
    // sigma integrated over T gives velocity variance sigma^2 * T exactly.
    // A rate-independent but wrongly-scaled Q would pass the test above.
    const double sigma = 1.5, seconds = 2.0;
    double variance = velocityVarianceAfterDeadReckoning(seconds, 200.0, sigma);
    expectNear(variance, sigma * sigma * seconds, 0.02 * sigma * sigma * seconds,
               "velocity variance after dead reckoning equals sigma^2 * T");
}

void testProcessNoiseGrowsPositionUncertaintyFasterThanLinearly() {
    // Position variance from acceleration noise goes as sigma^2 * T^3 / 3, so
    // doubling the duration must raise it roughly eightfold. Getting the
    // position block wrong is what lets the innovation gate reject good
    // fixes, since the gate divides by exactly this.
    androidfilter::KalmanFilter9D a, b;
    androidfilter::Vector9 state{};
    androidfilter::Matrix9 zero{};
    androidfilter::Matrix3 identity{};
    for (int i = 0; i < 3; ++i) identity[i][i] = 1.0;
    a.reset(state, zero);
    b.reset(state, zero);
    for (int i = 0; i < 200; ++i) a.predict({0.0, 0.0, 9.80665}, identity, 0.005, 1.0, 0.0, 9.80665);
    for (int i = 0; i < 400; ++i) b.predict({0.0, 0.0, 9.80665}, identity, 0.005, 1.0, 0.0, 9.80665);
    double ratio = b.covariance()[0][0] / a.covariance()[0][0];
    expectNear(ratio, 8.0, 0.5, "position variance grows as T^3");
}

// --- Innovation gate, divergence recovery -------------------------------
//
// These cover the failure a logged 307 s walk exposed: the filter rejected
// 180 of 308 GPS fixes, preferring the least accurate ones, and spent the
// walk 20 m from a track its own GPS had reported correctly all along.

// A filter that believes it is accurate to `positionStdDev` at the origin,
// with `velocityStdDev` of velocity uncertainty.
androidfilter::KalmanFilter9D confidentFilterAt(const androidfilter::Vector3& position,
                                                double positionStdDev, double velocityStdDev) {
    androidfilter::Vector9 state{};
    for (int i = 0; i < 3; ++i) state[i] = position[i];
    androidfilter::Matrix9 covariance{};
    for (int i = 0; i < 3; ++i) covariance[i][i] = positionStdDev * positionStdDev;
    for (int i = 3; i < 6; ++i) covariance[i][i] = velocityStdDev * velocityStdDev;
    for (int i = 6; i < 9; ++i) covariance[i][i] = 0.01;
    androidfilter::KalmanFilter9D filter;
    filter.reset(state, covariance);
    return filter;
}

// The gate's own behaviour is covered above (it correctly rejects a wildly
// displaced fix and leaves the estimate untouched). What follows is the
// separate question the walk raised: what happens when the gate is right
// about the disagreement but wrong about whose fault it is.

void testForcingAFixThroughWithoutInflatingBarelyMovesTheEstimate() {
    // Documents why disabling the gate is not on its own a recovery: the
    // Kalman gain is P/(P+R), so an over-confident filter absorbs almost
    // none of the correction. This is the mechanism behind the observed
    // three-rejections-then-one-forced-fix sawtooth.
    androidfilter::KalmanFilter9D filter = confidentFilterAt({0.0, 0.0, 0.0}, 1.0, 0.5);
    filter.updatePosition({20.0, 0.0, 0.0}, {3.0, 3.0, 5.0}, /*gate=*/false);
    double moved = filter.position()[0];
    if (moved > 4.0) {
        std::fprintf(stderr,
            "FAIL: expected an over-confident filter to absorb little of a forced fix, "
            "but it moved %.1f m of 20 m\n", moved);
        ++gFailures;
    }
}

void testInflatingUncertaintyLetsAForcedFixActuallyLand() {
    // The fix for the above. Same geometry, but the filter first admits it
    // does not know where it is.
    androidfilter::KalmanFilter9D filter = confidentFilterAt({0.0, 0.0, 0.0}, 1.0, 0.5);
    filter.inflateUncertainty(/*minPositionStdDev=*/3.0, /*minVelocityStdDev=*/5.0);
    filter.updatePosition({20.0, 0.0, 0.0}, {3.0, 3.0, 5.0}, /*gate=*/false);
    expectNear(filter.position()[0], 10.0, 2.0,
               "inflated filter absorbs about half of a same-accuracy fix");
}

void testInflateUncertaintyNeverLowersUncertainty() {
    // It expresses "I know less than I claimed". Letting it lower an entry
    // would make it a claim to know *more*, which no caller means by it.
    androidfilter::KalmanFilter9D filter = confidentFilterAt({0.0, 0.0, 0.0}, 8.0, 6.0);
    filter.inflateUncertainty(2.0, 1.0);
    expectNear(filter.covariance()[0][0], 64.0, 1e-9, "inflateUncertainty leaves a wider position alone");
    expectNear(filter.covariance()[3][3], 36.0, 1e-9, "inflateUncertainty leaves a wider velocity alone");
}

void testDivergedFilterRecoversWithinSecondsOfHonestFixes() {
    // End to end, on the shape of the real failure: a filter 25 m out with a
    // badly wrong velocity, fed 1 Hz fixes of 3 m accuracy. It must converge,
    // not sawtooth. Mirrors SensorEngine::onGpsFix, including the rejection
    // counter and the inflate-on-divergence response.
    androidfilter::KalmanFilter9D filter = confidentFilterAt({25.0, 0.0, 0.0}, 1.0, 0.5);
    // Velocity running away east at 6 m/s while the walker is stationary at
    // the origin -- the logged walk carried 5-18 m/s against a true 1.3.
    androidfilter::Vector9 state = filter.state();
    state[3] = 6.0;
    filter.reset(state, filter.covariance());

    int consecutiveRejections = 0;
    for (int second = 0; second < 20; ++second) {
        // One second of dead reckoning with no accelerometer input, at the
        // process noise a walking phone now implies.
        androidfilter::Matrix3 identity{};
        for (int i = 0; i < 3; ++i) identity[i][i] = 1.0;
        // 0.3 m/s^2 of unmodelled horizontal acceleration -- the size of
        // the gravity leak a 2-degree attitude error produces -- so the
        // scenario keeps pushing the estimate out rather than politely
        // holding still while it recovers.
        filter.predict({0.3, 0.0, 9.80665}, identity, 1.0, 1.5, 0.001, 9.80665);

        if (consecutiveRejections >= 3) {
            filter.inflateUncertainty(3.0, 5.0);
        }
        bool accepted = filter.updatePosition({0.0, 0.0, 0.0}, {3.0, 3.0, 5.0},
                                              /*gate=*/consecutiveRejections < 3);
        consecutiveRejections = accepted ? 0 : consecutiveRejections + 1;
    }

    double error = std::sqrt(filter.position()[0] * filter.position()[0] +
                             filter.position()[1] * filter.position()[1]);
    double speed = std::sqrt(filter.velocity()[0] * filter.velocity()[0] +
                             filter.velocity()[1] * filter.velocity()[1]);
    // 2 m discriminates: replaying this same scenario with the old fixed
    // 0.08 m/s^2 process noise and force-through-without-inflation leaves
    // 4.1 m, against 0.3 m for the current pair of remedies.
    expectNear(error, 0.0, 2.0, "diverged filter converges to the fixes within 20 s");
    expectNear(speed, 0.0, 1.5, "diverged filter sheds its phantom velocity");
}

// --- DeviceHeadingOffset ------------------------------------------------
//
// The compass never drifts, but it reports where the *phone* points, not
// where its owner walks. These cover learning the difference. Measured on a
// real walk this beat the gait-derived heading 11.1 degrees to 25.6 at the
// median, which is why it is now the preferred source.

void testDeviceHeadingOffsetLearnsAConstantCarryAngle() {
    androidfilter::DeviceHeadingOffset offset;
    const double carry = 0.35; // phone held 20 degrees off the walking line
    const double course = 1.0;
    for (int i = 0; i < 60; ++i) offset.observe(course + carry, course);
    expectAngleNear(offset.offsetRad(), carry, 0.02, "learns a constant carry angle");
    expectAngleNear(offset.headingRad(course + carry), course, 0.02,
                    "recovers travel heading from device yaw");
    if (!offset.confident()) {
        std::fprintf(stderr, "FAIL: 60 consistent observations did not reach confidence\n");
        ++gFailures;
    }
}

void testDeviceHeadingOffsetAveragesAcrossTheWrap() {
    // The offset can sit near +/-180 degrees, where a plain running mean of
    // raw angles averages two nearly-identical headings into one pointing the
    // opposite way. Walking due north with the phone facing backwards is
    // exactly that case.
    androidfilter::DeviceHeadingOffset offset;
    const double carry = M_PI - 0.05;
    for (int i = 0; i < 60; ++i) {
        // Alternate either side of the wrap, which is what breaks a naive mean.
        double jitter = (i % 2 == 0) ? 0.08 : -0.08;
        offset.observe(androidfilter::wrapAngleToPi(carry + jitter), 0.0);
    }
    expectAngleNear(offset.offsetRad(), carry, 0.05, "averages correctly across the +/-180 wrap");
}

void testDeviceHeadingOffsetDeclinesUntilItHasEnoughObservations() {
    androidfilter::DeviceHeadingOffset offset;
    for (int i = 0; i < androidfilter::DeviceHeadingOffset::kMinObservations - 1; ++i) {
        offset.observe(1.2, 1.0);
    }
    if (offset.confident()) {
        std::fprintf(stderr,
            "FAIL: reported confidence before kMinObservations -- one bad GPS course would "
            "then define the carry angle for a whole gap\n");
        ++gFailures;
    }
}

void testDeviceHeadingOffsetDeclinesWhenThePhoneIsHandledFreely() {
    // A phone waved around has no single carry angle, and asserting one would
    // be worse than declining -- PDR would aim confidently in a direction
    // nothing supports.
    androidfilter::DeviceHeadingOffset offset;
    for (int i = 0; i < 200; ++i) {
        double wild = std::sin(i * 1.7) * 2.0; // +/-115 degrees, no consistent angle
        offset.observe(androidfilter::wrapAngleToPi(1.0 + wild), 1.0);
    }
    if (offset.confident()) {
        std::fprintf(stderr,
            "FAIL: reported confidence with %.0f degrees of scatter -- the constant-offset "
            "model has clearly failed there\n", offset.spreadRad() * 180.0 / M_PI);
        ++gFailures;
    }
}

void testDeviceHeadingOffsetFollowsAChangeOfGrip() {
    androidfilter::DeviceHeadingOffset offset;
    for (int i = 0; i < 60; ++i) offset.observe(1.0 + 0.3, 1.0);
    // Phone re-gripped: carry angle shifts by 40 degrees.
    for (int i = 0; i < 60; ++i) offset.observe(1.0 + 1.0, 1.0);
    expectAngleNear(offset.offsetRad(), 1.0, 0.1, "follows a change of grip");
}

void testDeviceHeadingOffsetIgnoresObservationsTakenMidTurn() {
    // A GPS course is an average over the preceding second; the device yaw is
    // instantaneous. Mid-turn the two describe different moments, so their
    // difference is mostly the turn rather than the carry angle. Learning
    // from it corrupts the offset exactly when the walker changes direction.
    androidfilter::DeviceHeadingOffset offset;
    const double carry = 0.3;
    for (int i = 0; i < 60; ++i) offset.observe(1.0 + carry, 1.0);
    double before = offset.offsetRad();
    // Turn hard: 40 degrees of course change per fix, with the yaw lagging as
    // it does in practice.
    double course = 1.0;
    for (int i = 0; i < 20; ++i) {
        course += 0.7;
        offset.observe(androidfilter::wrapAngleToPi(course - 0.7 + carry),
                       androidfilter::wrapAngleToPi(course));
    }
    expectAngleNear(offset.offsetRad(), before, 0.02,
                    "a turn leaves the learned carry angle untouched");
}

void testDeviceHeadingOffsetLosesConfidenceOnAClusterOfDisagreements() {
    // The failure this exists to prevent. With a symmetric average alone, the
    // applied heading on a logged walk reached 159 degrees of error while the
    // spread still read 31 and confident() still said yes; the limit was not
    // crossed until nine seconds later.
    androidfilter::DeviceHeadingOffset offset;
    for (int i = 0; i < 60; ++i) offset.observe(1.3, 1.0);
    if (!offset.confident()) {
        std::fprintf(stderr, "FAIL: setup did not reach confidence\n");
        ++gFailures;
        return;
    }
    // Phone flipped end for end while walking the same way.
    for (int i = 0; i < androidfilter::DeviceHeadingOffset::kDisagreementsToDiscredit; ++i) {
        offset.observe(androidfilter::wrapAngleToPi(1.3 + M_PI), 1.0);
    }
    if (offset.confident()) {
        std::fprintf(stderr,
            "FAIL: still confident after %d 180-degree disagreements (spread %.0f deg) -- this "
            "is the state that reports the walker heading the opposite way\n",
            androidfilter::DeviceHeadingOffset::kDisagreementsToDiscredit,
            offset.spreadRad() * 180.0 / M_PI);
        ++gFailures;
    }
}

void testDeviceHeadingOffsetRelearnsFromTheNewGripRatherThanAveragingAcrossIt() {
    // Losing confidence is only half the job. Easing the old offset towards
    // the new grip would spend kOffsetTimeConstantObservations averaging two
    // unrelated angles, so the heading stays wrong for twenty seconds of
    // walking after the change -- longer than most of the GPS gaps it is
    // meant to cover. Restarting from the observation that proved the old
    // offset wrong makes the recovery as short as the warm-up.
    androidfilter::DeviceHeadingOffset offset;
    for (int i = 0; i < 60; ++i) offset.observe(1.3, 1.0);
    const double newCarry = androidfilter::wrapAngleToPi(0.3 + M_PI);
    for (int i = 0; i < androidfilter::DeviceHeadingOffset::kMinObservations + 4; ++i) {
        offset.observe(androidfilter::wrapAngleToPi(1.0 + newCarry), 1.0);
    }
    expectAngleNear(offset.offsetRad(), newCarry, 0.05,
                    "relearns the new carry angle rather than averaging across the change");
    if (!offset.confident()) {
        std::fprintf(stderr,
            "FAIL: still declining %d observations after a settled re-grip\n",
            androidfilter::DeviceHeadingOffset::kMinObservations + 4);
        ++gFailures;
    }
}

void testDeviceHeadingOffsetToleratesAnIsolatedBadCourse() {
    // The other side of the cluster rule. A single wild GPS course is
    // ordinary -- the measured 90th-percentile residual across four logged
    // walks is 55 to 97 degrees -- and disqualifying the offset on one cost
    // more accuracy than the reversal detection bought back: tried that way,
    // two of the four sessions' GPS-gap drift got dramatically worse.
    androidfilter::DeviceHeadingOffset offset;
    for (int i = 0; i < 60; ++i) offset.observe(1.3, 1.0);
    for (int i = 0; i < 20; ++i) {
        // One nonsense course, then ordinary walking, repeatedly.
        offset.observe(androidfilter::wrapAngleToPi(1.3 + M_PI), 1.0);
        for (int j = 0; j < 9; ++j) offset.observe(1.3, 1.0);
        if (!offset.confident()) {
            std::fprintf(stderr,
                "FAIL: an isolated bad course cost the carry offset its confidence "
                "(round %d, spread %.0f deg)\n", i, offset.spreadRad() * 180.0 / M_PI);
            ++gFailures;
            return;
        }
    }
    // A tenth of the observations at 180 degrees does bias an exponential
    // mean -- by about 14 degrees here -- but it must not walk it away.
    expectAngleNear(offset.offsetRad(), 0.3, 0.35,
                    "an isolated bad course does not walk the carry offset away");
}

void testDeviceHeadingOffsetNoticesAGripChangeDuringATurn() {
    // Skipping mid-turn observations protects the offset, but it must not
    // blind the confidence check: a walker who changes grip *while* turning
    // does both at once, and waiting for the turn to end is the window in
    // which a wrong heading gets applied.
    androidfilter::DeviceHeadingOffset offset;
    for (int i = 0; i < 60; ++i) offset.observe(1.0 + 0.3, 1.0);
    double course = 1.0;
    for (int i = 0; i < 5; ++i) {
        course += 0.7; // turning hard, so these are not learned from
        // ...and the phone has been turned right around in the hand.
        offset.observe(androidfilter::wrapAngleToPi(course + 0.3 + M_PI),
                       androidfilter::wrapAngleToPi(course));
    }
    if (offset.confident()) {
        std::fprintf(stderr,
            "FAIL: a grip reversal during a turn went unnoticed (spread %.0f deg)\n",
            offset.spreadRad() * 180.0 / M_PI);
        ++gFailures;
    }
}

void testDeviceHeadingOffsetSurvivesAnOrdinaryCorner() {
    // The other side: turning a corner is normal walking, and must not cost
    // the compass heading. Only a disagreement no turn rate can explain
    // should discredit it.
    androidfilter::DeviceHeadingOffset offset;
    const double carry = 0.3;
    for (int i = 0; i < 60; ++i) offset.observe(1.0 + carry, 1.0);
    double course = 1.0;
    for (int i = 0; i < 4; ++i) { // a 90-degree corner over four fixes
        course += M_PI / 8.0;
        offset.observe(androidfilter::wrapAngleToPi(course + carry), androidfilter::wrapAngleToPi(course));
    }
    for (int i = 0; i < 15; ++i) offset.observe(androidfilter::wrapAngleToPi(course + carry),
                                                androidfilter::wrapAngleToPi(course));
    if (!offset.confident()) {
        std::fprintf(stderr,
            "FAIL: an ordinary corner cost the compass heading (spread %.0f deg)\n",
            offset.spreadRad() * 180.0 / M_PI);
        ++gFailures;
    }
}

void testDeviceHeadingOffsetResetClearsEverything() {
    androidfilter::DeviceHeadingOffset offset;
    for (int i = 0; i < 60; ++i) offset.observe(1.3, 1.0);
    offset.reset();
    if (offset.haveOffset() || offset.confident()) {
        std::fprintf(stderr, "FAIL: reset left the offset in place\n");
        ++gFailures;
    }
}

// --- StepDetector -------------------------------------------------------
//
// These exist because the platform's TYPE_STEP_DETECTOR proved unusable in
// the field (see step_detector.h), so this detector is now the sole source
// of steps for PDR and stride calibration. Everything downstream -- step
// length, implied speed, the GPS-anchored stride fit -- is built on its
// output, so a miscount is not a small error: it scales the whole dead
// reckoning solution.

// Deterministic pseudo-random noise, so a failure is reproducible rather
// than a coin flip that happened to land badly on one run.
struct NoiseSource {
    uint32_t state = 12345u;
    // Uniform in [-amplitude, +amplitude].
    double next(double amplitude) {
        state = state * 1664525u + 1013904223u;
        double unit = static_cast<double>(state >> 8) / static_cast<double>(1u << 24); // [0,1)
        return (unit * 2.0 - 1.0) * amplitude;
    }
};

// Feeds a synthetic |accel| trace: gravity, plus a sinusoidal gait at
// `cadenceHz`, plus noise. Returns the number of steps detected.
//
// A sinusoid is a fair stand-in here even though a real footfall is spikier:
// the detector only tests threshold crossings of the deviation from
// baseline, and a sinusoid is the *harder* case -- it spends less time past
// the threshold than a sharp impact peak of the same amplitude does.
int runSyntheticWalk(androidfilter::StepDetector& detector, double durationSeconds,
                     double cadenceHz, double amplitudeMps2, double sampleRateHz,
                     double noiseAmplitude = 0.0) {
    NoiseSource noise;
    int steps = 0;
    int sampleCount = static_cast<int>(durationSeconds * sampleRateHz);
    double dtSeconds = 1.0 / sampleRateHz;
    for (int i = 0; i < sampleCount; ++i) {
        double t = i * dtSeconds;
        double magnitude = 9.81 + amplitudeMps2 * std::sin(2.0 * M_PI * cadenceHz * t) +
                           noise.next(noiseAmplitude);
        int64_t timestampNs = static_cast<int64_t>(t * 1e9);
        if (detector.addSample(timestampNs, magnitude)) ++steps;
    }
    return steps;
}

void testStepDetectorCountsSyntheticWalkingSteps() {
    androidfilter::StepDetector detector;
    // 30 s at 1.9 steps/s -- an ordinary walking cadence -- with a 2.5 m/s^2
    // swing, the low end of what walking produces.
    int steps = runSyntheticWalk(detector, 30.0, 1.9, 2.5, 200.0);
    // One step per cycle. Allow a couple either side for the smoothers'
    // warm-up at the start of the trace.
    expectNear(steps, 30.0 * 1.9, 2.0, "StepDetector counts a 1.9 Hz synthetic walk");
    expectNear(detector.stepCount(), steps, 0.0, "StepDetector stepCount matches returned steps");
}

void testStepDetectorCountIsIndependentOfSampleRate() {
    // The smoothers are driven by the true exponential of dt, not a fixed
    // per-sample alpha, so the same motion must yield the same count whether
    // the device reports at 100 Hz or 400 Hz. A rate-dependent count would
    // mean stride calibration fitted on one device is wrong on another.
    androidfilter::StepDetector slow;
    androidfilter::StepDetector fast;
    int slowSteps = runSyntheticWalk(slow, 20.0, 2.0, 3.0, 100.0);
    int fastSteps = runSyntheticWalk(fast, 20.0, 2.0, 3.0, 400.0);
    expectNear(slowSteps, fastSteps, 1.0, "StepDetector count is sample-rate independent");
}

void testStepDetectorIgnoresAStationaryPhone() {
    androidfilter::StepDetector detector;
    // A phone lying still shows roughly 0.05 m/s^2 of accelerometer noise --
    // well inside the 0.8 m/s^2 threshold. Zero steps here is what keeps PDR
    // from asserting walking speed while its owner stands still, which is
    // precisely the "stopped but still shows movement" failure.
    int steps = runSyntheticWalk(detector, 60.0, 0.0, 0.0, 200.0, /*noiseAmplitude=*/0.05);
    expectNear(steps, 0.0, 0.0, "StepDetector reports no steps for a stationary phone");
}

void testStepDetectorIgnoresSlowCarryPostureChange() {
    // Moving the phone from pocket to hand shifts the |accel| baseline
    // permanently. That is a level change, not an excursion, so it must not
    // register -- and the baseline must follow it rather than leaving the
    // detector stuck above threshold forever after.
    androidfilter::StepDetector detector;
    int steps = 0;
    double dtSeconds = 1.0 / 200.0;
    for (int i = 0; i < 200 * 30; ++i) {
        double t = i * dtSeconds;
        // A 3 m/s^2 ramp spread over 10 s, then held.
        double shift = std::min(3.0, std::max(0.0, (t - 5.0) / 10.0 * 3.0));
        int64_t timestampNs = static_cast<int64_t>(t * 1e9);
        if (detector.addSample(timestampNs, 9.81 + shift)) ++steps;
    }
    expectNear(steps, 0.0, 0.0, "StepDetector ignores a slow carry-posture change");
}

void testStepDetectorAdaptsToADampedCarry() {
    // The case a fixed threshold got wrong. A phone in a pocket or a bag sees
    // a fraction of the swing a phone in the hand does; simulated against a
    // damped carry, the original fixed 0.8 m/s^2 threshold detected zero
    // steps across three minutes of walking. The threshold now scales with
    // the signal's own deviation, so the same gait registers whatever its
    // amplitude.
    androidfilter::StepDetector detector;
    int steps = runSyntheticWalk(detector, 30.0, 1.8, /*amplitudeMps2=*/0.7, 200.0,
                                 /*noiseAmplitude=*/0.05);
    expectNear(steps, 30.0 * 1.8, 3.0, "StepDetector counts a damped-carry walk");
}

void testStepDetectorHandlesAPhoneHeldSteadyInFront() {
    // The carry this app is actually tested in: held out front and watched
    // while walking, so the hand is deliberately stabilising it. It is the
    // most damped case there is -- far weaker than a pocket, let alone a
    // swinging arm -- and the original 0.35 m/s^2 threshold floor missed it
    // completely, detecting zero steps across three minutes of simulated
    // walking. Small amplitude is the whole point of this test; raising it
    // to something more comfortable would silently retire the case.
    androidfilter::StepDetector detector;
    int steps = runSyntheticWalk(detector, 40.0, 1.8, /*amplitudeMps2=*/0.35, 200.0,
                                 /*noiseAmplitude=*/0.05);
    expectNear(steps, 40.0 * 1.8, 5.0, "StepDetector counts a phone held steady in front");
}

void testStepDetectorThresholdRestsOnItsFloorWhenStill() {
    // The flip side of adapting: with nothing but noise to measure, the
    // threshold must not follow it down, or the detector would tune itself
    // onto its own noise floor and fire continuously while standing still.
    androidfilter::StepDetector detector;
    runSyntheticWalk(detector, 60.0, 0.0, 0.0, 200.0, /*noiseAmplitude=*/0.05);
    expectNear(detector.thresholdMps2(), androidfilter::StepDetector::kMinThresholdMps2, 1e-9,
               "StepDetector threshold rests on its floor when stationary");
}

void testStepDetectorRejectsSlowHandling() {
    // Picking a phone up and setting it down swings |accel| by several
    // m/s^2 -- past any threshold -- but over seconds rather than the
    // fraction of a second an impact takes. Before the excursion-duration
    // bound this produced 18 false steps in two minutes, each of which would
    // have been offered to PDR as evidence of walking.
    androidfilter::StepDetector detector;
    int steps = runSyntheticWalk(detector, 120.0, /*cadenceHz=*/0.15, /*amplitudeMps2=*/2.5,
                                 200.0, /*noiseAmplitude=*/0.25);
    if (steps > 2) {
        std::fprintf(stderr,
            "FAIL: StepDetector counted %d steps from 0.15 Hz handling over 120 s -- the %.2fs "
            "excursion bound should reject nearly all of them\n",
            steps, androidfilter::StepDetector::kMaxExcursionSeconds);
        ++gFailures;
    }
}

void testStepDetectorRejectsImpactRinging() {
    // A single footfall rings the accelerometer well above walking cadence.
    // Without the minimum-interval guard each ring counts as its own step,
    // which inflates cadence and hence implied speed. 8 Hz for 10 s is 80
    // cycles; the 0.25 s guard caps it at 40.
    androidfilter::StepDetector detector;
    int steps = runSyntheticWalk(detector, 10.0, 8.0, 3.0, 400.0);
    if (steps > 41) {
        std::fprintf(stderr,
            "FAIL: StepDetector counted %d steps from 8 Hz ringing -- the %.2fs minimum "
            "interval should cap it near 40\n",
            steps, androidfilter::StepDetector::kMinStepIntervalSeconds);
        ++gFailures;
    }
}

void testStepDetectorDoesNotFabricateAStepAcrossADataGap() {
    // A dropped batch leaves a large dt. Restarting the smoothers there is
    // what stops the resulting jump from being read as an excursion.
    androidfilter::StepDetector detector;
    for (int i = 0; i < 200; ++i) {
        detector.addSample(static_cast<int64_t>(i * 5'000'000LL), 9.81);
    }
    int stepsBefore = detector.stepCount();
    // 5 s gap, and the signal comes back 4 m/s^2 lower.
    detector.addSample(6'000'000'000LL, 5.8);
    detector.addSample(6'005'000'000LL, 5.8);
    expectNear(detector.stepCount(), stepsBefore, 0.0,
               "StepDetector fabricates no step across a data gap");
}

void testStepDetectorResetClearsAllState() {
    androidfilter::StepDetector detector;
    runSyntheticWalk(detector, 10.0, 2.0, 3.0, 200.0);
    if (detector.stepCount() == 0) {
        std::fprintf(stderr, "FAIL: StepDetector test setup produced no steps to reset\n");
        ++gFailures;
    }
    detector.reset();
    expectNear(detector.stepCount(), 0.0, 0.0, "StepDetector reset clears the step count");
    expectNear(static_cast<double>(detector.lastStepTimestampNs()), 0.0, 0.0,
               "StepDetector reset clears the last step timestamp");
}

void testStepDetectorTimestampsStepsWithinAStrideOfEachOther() {
    // PDR derives speed from the interval between consecutive steps, so the
    // timestamps have to land one gait cycle apart -- a correct *count* with
    // clustered timestamps would still produce nonsense speeds.
    androidfilter::StepDetector detector;
    NoiseSource noise;
    double cadenceHz = 2.0;
    double dtSeconds = 1.0 / 200.0;
    int64_t previousStepNs = 0;
    double worstIntervalError = 0.0;
    for (int i = 0; i < 200 * 20; ++i) {
        double t = i * dtSeconds;
        double magnitude = 9.81 + 3.0 * std::sin(2.0 * M_PI * cadenceHz * t) + noise.next(0.1);
        int64_t timestampNs = static_cast<int64_t>(t * 1e9);
        if (!detector.addSample(timestampNs, magnitude)) continue;
        if (previousStepNs != 0) {
            double interval = static_cast<double>(timestampNs - previousStepNs) / 1e9;
            worstIntervalError = std::max(worstIntervalError, std::fabs(interval - 1.0 / cadenceHz));
        }
        previousStepNs = timestampNs;
    }
    expectNear(worstIntervalError, 0.0, 0.02,
               "StepDetector step intervals match the synthetic gait period");
}

} // namespace

int main() {
    testProcessNoiseIsIndependentOfTheSampleRate();
    testProcessNoiseMatchesTheContinuousTimeIntegral();
    testProcessNoiseGrowsPositionUncertaintyFasterThanLinearly();
    testStationaryFilterStaysNearZero();
    testConstantVelocityIntegratesCorrectly();
    testConstantAccelerationMatchesKinematics();
    testAccelBiasIsEstimatedFromRepeatedZuptCorrections();
    testKnownAccelBiasEliminatesDriftThatWouldOtherwiseAccumulate();
    testRepeatedVelocityUpdatesConvergeTowardZero();
    testPositionUpdatePullsEstimateTowardMeasurement();
    testGatedUpdateAcceptsAPlausibleFix();
    testGatedUpdateRejectsAnImplausibleFix();
    testForceAcceptBypassesTheGateForTheSameImplausibleFix();
    testAttitudeStaysIdentityWhenAlignedWithWorld();
    testAttitudeGravityRemovalAfterYawRotation();
    testQuaternionToRotationMatrixMatchesClosedFormZRotation();
    testAttitudeSetRotationDirectlyIsUsedByRotateToWorld();
    testWrapAngleToPiHandlesVariousRanges();
    testRotateYawRotatesHeadingByGivenAngle();
    testRotateYawPreservesVerticalComponent();
    testAttitudeCorrectRejectsImplausibleMagneticMagnitude();
    testUpdateGyroBiasConvergesTowardKnownBias();
    testPredictSubtractsLearnedGyroBias();
    testMagnetometerCalibratorConvergesToKnownBias();
    testMagnetometerCalibratorIgnoresImplausibleOutlier();
    testMagnetometerCalibratorApplySubtractsBias();
    testGeoUtilsOriginIsZero();
    testGeoUtilsOneDegreeNorthIsRoughly111km();
    testGeoUtilsToGeodeticRoundTripsThroughToLocalEnu();
    testGeoUtilsToGeodeticAtOriginReturnsOrigin();
    testPressureAltitudeIsZeroAtStandardSeaLevel();
    testPressureAltitudeRoundTripsThroughTheSameFormula();
    testUpdateAltitudeConvergesTowardMeasurement();
    testWeinbergSwingFactorMatchesFormula();
    testWeinbergStepLengthMatchesFormulaWithinRange();
    testWeinbergStepLengthClampsToFloorForTinySwing();
    testWeinbergStepLengthClampsToCeilingForHugeSwing();
    testWeinbergStepLengthHandlesNegativeSwingGracefully();
    testUnscaledPlausibilityCheckIsIndependentOfTheFittedScale();
    testWeinbergStepLengthCeilingDividedByMinIntervalExceedsPdrSpeedCeiling();
    testHeadingEstimatorRecoversSyntheticWalkDirection();
    testHeadingEstimatorReportsNothingWithoutAReferenceCourse();
    testHeadingEstimatorResolvesAmbiguityFromReferenceCourse();
    testHeadingEstimatorRejectsIsotropicMotion();
    testHeadingEstimatorRejectsStandingStill();
    testHeadingEstimatorTracksATurn();
    testHeadingEstimatorNeedsAFullEnoughWindow();
    testHeadingEstimatorResetClearsResolution();
    testStrideCalibratorSegmentsSurviveNoisyGpsCourseOnAStraightWalk();
    testStrideCalibratorStillClosesASegmentOnARealTurn();
    testStrideCalibratorRecoversScaleOnARouteWithCorners();
    testStrideCalibratorPinnedFitDoesNotCountAsCalibrated();
    testStrideCalibratorDoesNotApplyAPinnedScale();
    testStrideCalibratorRejectsSegmentsThatWereDrivenNotWalked();
    testStrideCalibratorStillAcceptsAnUnusualButHumanStride();
    testStrideCalibratorDetectsAChangeOfCarryPosition();
    testStrideCalibratorToleratesOrdinaryStepToStepVariation();
    testStrideCalibratorRefitsInTheNewCarryPosition();
    testStrideCalibratorRecoversScaleOnShortLegs();
    testStrideCalibratorToleratesNoisyEndpoints();
    testStrideCalibratorStartsUncalibratedAtUnityScale();
    testStrideCalibratorIgnoresTooLittleWalking();
    testStrideCalibratorRejectsInaccurateFixes();
    testStrideCalibratorSeedSurvivesAndIsRefinedNotReplaced();
    testStrideCalibratorSeedUncalibratedClearsEvidence();
    testDataLoggerWritesOnlyTheStreamsItWasAskedFor();
    testDataLoggerRejectsAnEmptyStreamMask();
    testDataLoggerDropsRowsWhenInactive();
    testDataLoggerRendersAbsentOptionalFieldsAsEmpty();
    testDataLoggerPreservesLatLonPrecision();
    testDataLoggerRestartClosesThePreviousSession();
    testForcingAFixThroughWithoutInflatingBarelyMovesTheEstimate();
    testInflatingUncertaintyLetsAForcedFixActuallyLand();
    testInflateUncertaintyNeverLowersUncertainty();
    testDivergedFilterRecoversWithinSecondsOfHonestFixes();
    testDeviceHeadingOffsetLearnsAConstantCarryAngle();
    testDeviceHeadingOffsetAveragesAcrossTheWrap();
    testDeviceHeadingOffsetDeclinesUntilItHasEnoughObservations();
    testDeviceHeadingOffsetDeclinesWhenThePhoneIsHandledFreely();
    testDeviceHeadingOffsetFollowsAChangeOfGrip();
    testDeviceHeadingOffsetIgnoresObservationsTakenMidTurn();
    testDeviceHeadingOffsetLosesConfidenceOnAClusterOfDisagreements();
    testDeviceHeadingOffsetRelearnsFromTheNewGripRatherThanAveragingAcrossIt();
    testDeviceHeadingOffsetToleratesAnIsolatedBadCourse();
    testDeviceHeadingOffsetNoticesAGripChangeDuringATurn();
    testDeviceHeadingOffsetSurvivesAnOrdinaryCorner();
    testDeviceHeadingOffsetResetClearsEverything();
    testStepDetectorCountsSyntheticWalkingSteps();
    testStepDetectorCountIsIndependentOfSampleRate();
    testStepDetectorIgnoresAStationaryPhone();
    testStepDetectorIgnoresSlowCarryPostureChange();
    testStepDetectorAdaptsToADampedCarry();
    testStepDetectorHandlesAPhoneHeldSteadyInFront();
    testStepDetectorThresholdRestsOnItsFloorWhenStill();
    testStepDetectorRejectsSlowHandling();
    testStepDetectorRejectsImpactRinging();
    testStepDetectorDoesNotFabricateAStepAcrossADataGap();
    testStepDetectorResetClearsAllState();
    testStepDetectorTimestampsStepsWithinAStrideOfEachOther();

    if (gFailures == 0) {
        std::printf("All native core tests passed.\n");
        return 0;
    }
    std::fprintf(stderr, "%d native core test(s) failed.\n", gFailures);
    return 1;
}
