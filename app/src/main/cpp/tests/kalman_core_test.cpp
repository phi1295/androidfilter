// Standalone sanity test for the platform-independent filter math
// (kalman_filter, attitude_estimator, geo_utils). Has no Android/NDK/JNI
// dependency, so it builds with a plain desktop compiler -- see
// tests/README.md for the exact command. Not wired into the Android Gradle
// build; run it manually when touching the filter math.

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "../attitude_estimator.h"
#include "../geo_utils.h"
#include "../kalman_filter.h"
#include "../magnetometer_calibrator.h"
#include "../pdr_utils.h"

namespace {

int gFailures = 0;

void expectNear(double actual, double expected, double tolerance, const char* what) {
    if (std::fabs(actual - expected) > tolerance) {
        std::fprintf(stderr, "FAIL: %s -- expected %.6f, got %.6f (tolerance %.6f)\n",
                     what, expected, actual, tolerance);
        ++gFailures;
    }
}

void testStationaryFilterStaysNearZero() {
    androidfilter::KalmanFilter6D kf;
    androidfilter::Vector6 initState{};
    androidfilter::Matrix6 initCov{};
    for (int i = 0; i < 6; ++i) initCov[i][i] = 1.0;
    kf.reset(initState, initCov);

    // 5 seconds of pure sensor noise (zero mean acceleration), 100 Hz.
    for (int i = 0; i < 500; ++i) {
        kf.predict({0.0, 0.0, 0.0}, 0.01, 0.35);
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
    androidfilter::KalmanFilter6D kf;
    androidfilter::Vector6 initState{0, 0, 0, 2.0, 0.0, 0.0}; // 2 m/s east
    androidfilter::Matrix6 initCov{};
    for (int i = 0; i < 6; ++i) initCov[i][i] = 0.01;
    kf.reset(initState, initCov);

    double dt = 0.01;
    int steps = 1000; // 10 seconds
    for (int i = 0; i < steps; ++i) {
        kf.predict({0.0, 0.0, 0.0}, dt, 0.0); // zero process noise: exact integration check
    }

    auto p = kf.position();
    expectNear(p[0], 2.0 * dt * steps, 1e-6, "constant-velocity east position");
    expectNear(p[1], 0.0, 1e-9, "constant-velocity north position");
}

void testConstantAccelerationMatchesKinematics() {
    androidfilter::KalmanFilter6D kf;
    androidfilter::Vector6 initState{};
    androidfilter::Matrix6 initCov{};
    for (int i = 0; i < 6; ++i) initCov[i][i] = 0.01;
    kf.reset(initState, initCov);

    double dt = 0.001;
    int steps = 2000; // 2 seconds
    double a = 1.5; // m/s^2, north
    for (int i = 0; i < steps; ++i) {
        kf.predict({0.0, a, 0.0}, dt, 0.0);
    }

    double t = dt * steps;
    double expectedPos = 0.5 * a * t * t;
    double expectedVel = a * t;

    auto p = kf.position();
    auto v = kf.velocity();
    expectNear(p[1], expectedPos, expectedPos * 0.01, "constant-accel position (north)");
    expectNear(v[1], expectedVel, expectedVel * 0.01, "constant-accel velocity (north)");
}

void testRepeatedVelocityUpdatesConvergeTowardZero() {
    // Mirrors what SensorEngine's stationary zero-velocity update (ZUPT) does:
    // repeated {0,0,0} velocity pseudo-measurements should pull an existing
    // velocity estimate down toward zero without a single update slamming it
    // there (each individual updateVelocity() call uses a fairly tight but
    // non-zero measurement std dev, same as kZuptVelocityStdDev).
    androidfilter::KalmanFilter6D kf;
    androidfilter::Vector6 initState{0, 0, 0, 1.5, -0.8, 0.0};
    androidfilter::Matrix6 initCov{};
    for (int i = 0; i < 6; ++i) initCov[i][i] = 4.0; // fairly uncertain velocity
    kf.reset(initState, initCov);

    androidfilter::Vector3 zuptStdDev{0.08, 0.08, 0.08};
    auto vBefore = kf.velocity();

    for (int i = 0; i < 20; ++i) {
        kf.updateVelocity({0.0, 0.0, 0.0}, zuptStdDev);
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
    androidfilter::KalmanFilter6D kf;
    androidfilter::Vector6 initState{}; // at origin
    androidfilter::Matrix6 initCov{};
    for (int i = 0; i < 6; ++i) initCov[i][i] = 100.0; // very uncertain
    kf.reset(initState, initCov);

    // A tight GPS fix says we're actually 50m east.
    kf.updatePosition({50.0, 0.0, 0.0}, {2.0, 2.0, 5.0});

    auto p = kf.position();
    // With P >> R, the update should land close to the measurement.
    expectNear(p[0], 50.0, 2.0, "position update convergence toward GPS fix");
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
    androidfilter::KalmanFilter6D kf;
    androidfilter::Vector6 initState{}; // altitude (index 2) starts at 0
    androidfilter::Matrix6 initCov{};
    for (int i = 0; i < 6; ++i) initCov[i][i] = 100.0; // very uncertain
    kf.reset(initState, initCov);

    kf.updateAltitude(25.0, 0.5); // tight barometer-derived measurement

    auto p = kf.position();
    expectNear(p[2], 25.0, 1.0, "altitude update convergence toward barometer measurement");
    // Only the Up axis should move; East/North are unrelated states.
    expectNear(p[0], 0.0, 1e-9, "altitude update leaves east untouched");
    expectNear(p[1], 0.0, 1e-9, "altitude update leaves north untouched");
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

} // namespace

int main() {
    testStationaryFilterStaysNearZero();
    testConstantVelocityIntegratesCorrectly();
    testConstantAccelerationMatchesKinematics();
    testRepeatedVelocityUpdatesConvergeTowardZero();
    testPositionUpdatePullsEstimateTowardMeasurement();
    testAttitudeStaysIdentityWhenAlignedWithWorld();
    testAttitudeGravityRemovalAfterYawRotation();
    testQuaternionToRotationMatrixMatchesClosedFormZRotation();
    testAttitudeSetRotationDirectlyIsUsedByRotateToWorld();
    testWrapAngleToPiHandlesVariousRanges();
    testRotateYawRotatesHeadingByGivenAngle();
    testRotateYawPreservesVerticalComponent();
    testAttitudeCorrectRejectsImplausibleMagneticMagnitude();
    testMagnetometerCalibratorConvergesToKnownBias();
    testMagnetometerCalibratorIgnoresImplausibleOutlier();
    testMagnetometerCalibratorApplySubtractsBias();
    testGeoUtilsOriginIsZero();
    testGeoUtilsOneDegreeNorthIsRoughly111km();
    testPressureAltitudeIsZeroAtStandardSeaLevel();
    testPressureAltitudeRoundTripsThroughTheSameFormula();
    testUpdateAltitudeConvergesTowardMeasurement();
    testWeinbergStepLengthMatchesFormulaWithinRange();
    testWeinbergStepLengthClampsToFloorForTinySwing();
    testWeinbergStepLengthClampsToCeilingForHugeSwing();
    testWeinbergStepLengthHandlesNegativeSwingGracefully();

    if (gFailures == 0) {
        std::printf("All native core tests passed.\n");
        return 0;
    }
    std::fprintf(stderr, "%d native core test(s) failed.\n", gFailures);
    return 1;
}
