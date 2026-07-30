// Offline replay of a logged session through the real filter.
//
// Reads the CSVs a device recording produces (accelerometer, rotation vector,
// GPS fixes, step events) and drives the same filter_core classes the engine
// uses -- KalmanFilter9D, StrideCalibrator, DeviceHeadingOffset,
// HeadingEstimator, StepDetector, the Weinberg model and the geo
// conversions -- in the same order, so a change to any of them can be
// measured against real data instead of a synthetic signal.
//
// The orchestration here MIRRORS SensorEngine::threadMain and onGpsFix rather
// than sharing code with them: that logic is entangled with the NDK sensor
// queue and cannot be linked on a desktop. The constants are duplicated from
// sensor_engine.cpp for the same reason. That is a real caveat -- this can
// drift from the engine -- so treat a replay result as evidence about the
// filter's behaviour, not proof about the shipped app's.
//
// Build (from app/src/main/cpp):
//   g++ -std=c++17 -O2 tests/replay_session.cpp kalman_filter.cpp
//     attitude_estimator.cpp geo_utils.cpp pdr_utils.cpp heading_estimator.cpp
//     stride_calibrator.cpp step_detector.cpp device_heading_offset.cpp
//     -o /tmp/replay
//   /tmp/replay <session-directory> > track.csv

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "../attitude_estimator.h"
#include "../device_heading_offset.h"
#include "../geo_utils.h"
#include "../heading_estimator.h"
#include "../kalman_filter.h"
#include "../pdr_utils.h"
#include "../step_detector.h"
#include "../stride_calibrator.h"

using namespace androidfilter;

namespace {

// --- constants, mirrored from sensor_engine.cpp -------------------------
constexpr double kGravity = 9.80665;
constexpr double kMinAccelNoiseStdDev = 0.15;
constexpr double kMaxAccelNoiseStdDev = 1.0;
constexpr double kAccelBiasRandomWalkStdDev = 0.001;
constexpr double kInitialAccelBiasStdDev = 0.1;
constexpr double kMaxPlausibleDtSeconds = 0.5;
constexpr double kVarianceTimeConstantSeconds = 0.3;
constexpr double kStationaryVarianceThreshold = 0.35;
constexpr double kStationaryMinDurationSeconds = 0.75;
constexpr double kStationaryExitDurationSeconds = 0.4;
constexpr double kZuptIntervalSeconds = 0.2;
constexpr double kZuptVelocityStdDev = 0.08;
constexpr double kWeinbergStepLengthConstant = 0.5;
constexpr double kMinStepIntervalSeconds = 0.2;
constexpr double kMaxStepIntervalSeconds = 2.0;
constexpr double kPdrMinDirectionSpeedMps = 0.2;
constexpr double kPdrSpeedRelativeStdDev = 0.20;
constexpr double kPdrSpeedRelativeStdDevUncalibrated = 0.45;
constexpr double kPdrSpeedMinStdDev = 0.2;
constexpr double kGaitHeadingStdDevRad = 0.45;
constexpr double kMinHeadingStdDevRad = 0.15;
constexpr double kMaxPdrVelocityRescaleFactor = 2.0;
constexpr double kMaxPlausiblePdrSpeedMps = 4.0;
constexpr double kGpsAuthorityBlendGain = 0.3;
constexpr double kPdrSuppressionAfterGpsSeconds = 5.0;
constexpr double kMaxHorizontalAccuracyForPdrSuppressionMeters = 40.0;
constexpr double kMinGpsSpeedForHeadingCorrectionMps = 1.0;
constexpr int kMaxConsecutiveRejectedGpsPositionFixes = 3;
constexpr int kMinPositionFixesBeforeGating = 3;
constexpr double kDivergedVelocityStdDev = 5.0;

// --- CSV loading --------------------------------------------------------
std::vector<std::vector<std::string>> loadCsv(const std::string& path) {
    std::vector<std::vector<std::string>> rows;
    std::ifstream f(path);
    if (!f) return rows;
    std::string line;
    std::getline(f, line); // header
    while (std::getline(f, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
        std::vector<std::string> cols;
        std::stringstream ss(line);
        std::string c;
        while (std::getline(ss, c, ',')) cols.push_back(c);
        rows.push_back(std::move(cols));
    }
    return rows;
}
double toDouble(const std::string& s, double fallback = 0.0) {
    return s.empty() ? fallback : std::atof(s.c_str());
}

int gFixes = 0, gAccepted = 0, gRejected = 0, gSteps = 0, gPdrApplied = 0, gZupt = 0;

enum class EventKind { Accel, Rotation, Gps, Step };
struct Event {
    int64_t ns;
    EventKind kind;
    int index;
};

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: replay <session-directory>\n");
        return 2;
    }
    std::string dir = argv[1];
    if (dir.back() != '/') dir.push_back('/');

    auto accel = loadCsv(dir + "accelerometer.csv");
    auto rot = loadCsv(dir + "rotation_vector.csv");
    auto gps = loadCsv(dir + "gps_fix.csv");
    auto stepRows = loadCsv(dir + "step_detector.csv");
    if (accel.empty() || gps.empty()) {
        std::fprintf(stderr, "need at least accelerometer.csv and gps_fix.csv in %s\n", dir.c_str());
        return 2;
    }
    // Only the platform steps: replaying both sources would double-count, and
    // the engine prefers the platform sensor while it is delivering.
    std::vector<int> platformSteps;
    for (std::size_t i = 0; i < stepRows.size(); ++i) {
        if (stepRows[i].size() < 2 || stepRows[i][1] == "platform") platformSteps.push_back(static_cast<int>(i));
    }

    std::vector<Event> events;
    for (std::size_t i = 0; i < accel.size(); ++i)
        events.push_back({std::atoll(accel[i][0].c_str()), EventKind::Accel, static_cast<int>(i)});
    for (std::size_t i = 0; i < rot.size(); ++i)
        events.push_back({std::atoll(rot[i][0].c_str()), EventKind::Rotation, static_cast<int>(i)});
    for (std::size_t i = 0; i < gps.size(); ++i)
        events.push_back({std::atoll(gps[i][0].c_str()), EventKind::Gps, static_cast<int>(i)});
    for (int i : platformSteps)
        events.push_back({std::atoll(stepRows[i][0].c_str()), EventKind::Step, i});
    std::sort(events.begin(), events.end(), [](const Event& a, const Event& b) { return a.ns < b.ns; });

    // --- filter state, mirroring SensorEngine's members -----------------
    AttitudeEstimator attitude;
    KalmanFilter9D kalman;
    HeadingEstimator headingEstimator;
    DeviceHeadingOffset deviceHeadingOffset;
    StrideCalibrator strideCalibrator;
    GeoOrigin origin{};
    bool haveState = false;
    Vector3 reportOffset{0.0, 0.0, 0.0};
    int64_t lastAccelNs = 0, lastVarianceNs = 0, belowSinceNs = 0, aboveSinceNs = 0;
    int64_t lastZuptNs = 0, lastStepNs = 0, lastGoodGpsNs = 0;
    double accelMean = kGravity, accelMeanSq = kGravity * kGravity;
    double stepWindowMin = 0.0, stepWindowMax = 0.0;
    bool haveStepWindow = false, quiescent = false;
    int positionFixesSinceOrigin = 0, consecutiveRejected = 0;

    std::printf("t_s,lat_deg,lon_deg,east_m,north_m,speed_mps,pos_unc_m,scale,calibrated,stationary\n");
    int64_t t0 = events.front().ns;
    int64_t lastEmitNs = 0;

    for (const Event& ev : events) {
        switch (ev.kind) {
            case EventKind::Rotation: {
                const auto& r = rot[ev.index];
                Quaternion q{toDouble(r[1]), toDouble(r[2]), toDouble(r[3]), toDouble(r[4])};
                attitude.setRotationDirectly(toRotationMatrix(q));
                break;
            }
            case EventKind::Accel: {
                const auto& r = accel[ev.index];
                Vector3 a{toDouble(r[1]), toDouble(r[2]), toDouble(r[3])};
                double magnitude = norm(a);

                double varianceDt = lastVarianceNs == 0 ? 0.0
                                                        : static_cast<double>(ev.ns - lastVarianceNs) / 1e9;
                lastVarianceNs = ev.ns;
                if (varianceDt > 0.0 && varianceDt < kMaxPlausibleDtSeconds) {
                    double alpha = 1.0 - std::exp(-varianceDt / kVarianceTimeConstantSeconds);
                    accelMean += alpha * (magnitude - accelMean);
                    accelMeanSq += alpha * (magnitude * magnitude - accelMeanSq);
                }
                double variance = std::max(0.0, accelMeanSq - accelMean * accelMean);

                if (variance < kStationaryVarianceThreshold) {
                    if (belowSinceNs == 0) belowSinceNs = ev.ns;
                    aboveSinceNs = 0;
                } else {
                    if (aboveSinceNs == 0) aboveSinceNs = ev.ns;
                    if (static_cast<double>(ev.ns - aboveSinceNs) / 1e9 >= kStationaryExitDurationSeconds) {
                        belowSinceNs = 0;
                    }
                }
                quiescent = belowSinceNs != 0 &&
                            static_cast<double>(ev.ns - belowSinceNs) / 1e9 >= kStationaryMinDurationSeconds;

                if (haveState) {
                    Vector3 world = attitude.rotateToWorld(a);
                    world[2] -= kGravity;
                    headingEstimator.addSample(world[0], world[1]);
                    if (haveStepWindow) {
                        stepWindowMin = std::min(stepWindowMin, world[2]);
                        stepWindowMax = std::max(stepWindowMax, world[2]);
                    } else {
                        stepWindowMin = stepWindowMax = world[2];
                        haveStepWindow = true;
                    }

                    double dt = lastAccelNs == 0 ? 0.0 : static_cast<double>(ev.ns - lastAccelNs) / 1e9;
                    lastAccelNs = ev.ns;
                    if (dt > 0.0 && dt < kMaxPlausibleDtSeconds) {
                        double sigma = std::min(kMaxAccelNoiseStdDev,
                                                std::max(kMinAccelNoiseStdDev, std::sqrt(variance)));
                        kalman.predict(a, attitude.rotationBodyToWorld(), dt, sigma,
                                       kAccelBiasRandomWalkStdDev, kGravity);
                    }
                    bool zuptDue = lastZuptNs == 0 ||
                                   static_cast<double>(ev.ns - lastZuptNs) / 1e9 >= kZuptIntervalSeconds;
                    if (quiescent && zuptDue) {
                        kalman.updateVelocity({0.0, 0.0, 0.0},
                                              {kZuptVelocityStdDev, kZuptVelocityStdDev, kZuptVelocityStdDev},
                                              /*gate=*/false);
                        lastZuptNs = ev.ns; ++gZupt;
                    }
                } else {
                    lastAccelNs = ev.ns;
                }
                break;
            }
            case EventKind::Step: {
                double stepDt = lastStepNs == 0 ? 0.0 : static_cast<double>(ev.ns - lastStepNs) / 1e9;
                if (haveState && haveStepWindow && stepDt >= kMinStepIntervalSeconds &&
                    stepDt <= kMaxStepIntervalSeconds) {
                    double swing = stepWindowMax - stepWindowMin;
                    double swingFactor = weinbergSwingFactor(swing);
                    double stepLength = weinbergStepLengthMeters(
                        swing, kWeinbergStepLengthConstant * strideCalibrator.scale());
                    double impliedSpeed = stepLength / stepDt;
                    double unscaledImplied =
                        weinbergStepLengthMeters(swing, kWeinbergStepLengthConstant) / stepDt;

                    double gaitHeading = 0.0;
                    bool haveGait = headingEstimator.computeHeading(gaitHeading);
                    double heading = gaitHeading;
                    bool haveHeading = haveGait;
                    double headingStdDev = kGaitHeadingStdDevRad;
                    if (deviceHeadingOffset.confident()) {
                        const Matrix3& m = attitude.rotationBodyToWorld();
                        heading = deviceHeadingOffset.headingRad(std::atan2(m[0][1], m[1][1]));
                        haveHeading = true;
                        headingStdDev = std::max(deviceHeadingOffset.spreadRad(), kMinHeadingStdDevRad);
                    }

                    bool suppressed = lastGoodGpsNs != 0 &&
                                      static_cast<double>(ev.ns - lastGoodGpsNs) / 1e9 <
                                          kPdrSuppressionAfterGpsSeconds &&
                                      !strideCalibrator.calibrated();
                    if (quiescent) {
                        // step while confirmed stationary: a false positive
                    } else if (unscaledImplied > kMaxPlausiblePdrSpeedMps) {
                        // misfire
                    } else if (suppressed) {
                        strideCalibrator.addStepSwing(swingFactor);
                    } else {
                        Vector3 v = kalman.velocity();
                        double relative = strideCalibrator.calibrated() ? kPdrSpeedRelativeStdDev
                                                                       : kPdrSpeedRelativeStdDevUncalibrated;
                        if (haveHeading) {
                            Vector3 pdr{impliedSpeed * std::sin(heading), impliedSpeed * std::cos(heading), v[2]};
                            double speedStd = std::max(kPdrSpeedMinStdDev, impliedSpeed * relative);
                            double across = impliedSpeed * std::sin(headingStdDev);
                            double s = std::max(speedStd, across);
                            kalman.updateVelocity(pdr, {s, s, 50.0}, /*gate=*/false);
                        } else {
                            double horizontal = std::sqrt(v[0] * v[0] + v[1] * v[1]);
                            if (horizontal >= kPdrMinDirectionSpeedMps) {
                                double scale = std::min(impliedSpeed / horizontal, kMaxPdrVelocityRescaleFactor);
                                double applied = horizontal * scale;
                                double s = std::max(kPdrSpeedMinStdDev, applied * relative);
                                kalman.updateVelocity({v[0] * scale, v[1] * scale, v[2]}, {s, s, 50.0},
                                                      /*gate=*/false);
                            }
                        }
                        strideCalibrator.addStepSwing(swingFactor);
                        ++gPdrApplied;
                    }
                    ++gSteps;
                }
                lastStepNs = ev.ns;
                haveStepWindow = false;
                break;
            }
            case EventKind::Gps: {
                const auto& r = gps[ev.index];
                auto col = [&r](std::size_t i) -> std::string {
                    return i < r.size() ? r[i] : std::string();
                };
                double lat = toDouble(col(1)), lon = toDouble(col(2)), alt = toDouble(col(3));
                double horiz = std::max(1.0, toDouble(col(4), 10.0));
                bool hasSpeed = !col(5).empty();
                double speed = toDouble(col(5));
                bool hasBearing = !col(6).empty();
                double bearingDeg = toDouble(col(6));
                double speedAcc = toDouble(col(7), 0.5);
                double vert = !col(8).empty() ? std::max(1.0, toDouble(col(8))) : horiz * 2.5;

                if (!origin.valid) origin = GeoOrigin{lat, lon, alt, true};
                LocalPosition local = toLocalEnu(origin, lat, lon, alt);
                Vector3 position{local.east, local.north, local.up};
                Vector3 positionStdDev{horiz, horiz, vert};

                if (!haveState) {
                    Vector9 state{};
                    for (int i = 0; i < 3; ++i) state[i] = position[i];
                    Matrix9 cov{};
                    for (int i = 0; i < 3; ++i) cov[i][i] = positionStdDev[i] * positionStdDev[i];
                    for (int i = 3; i < 6; ++i) cov[i][i] = 25.0;
                    for (int i = 6; i < 9; ++i) cov[i][i] = kInitialAccelBiasStdDev * kInitialAccelBiasStdDev;
                    kalman.reset(state, cov);
                    haveState = true;
                    positionFixesSinceOrigin = 1;
                    reportOffset = Vector3{0.0, 0.0, 0.0};
                } else {
                    ++positionFixesSinceOrigin;
                    bool warmingUp = positionFixesSinceOrigin <= kMinPositionFixesBeforeGating;
                    bool diverged = consecutiveRejected >= kMaxConsecutiveRejectedGpsPositionFixes;
                    if (diverged) kalman.inflateUncertainty(horiz, kDivergedVelocityStdDev);
                    bool accepted =
                        kalman.updatePosition(position, positionStdDev, /*gate=*/!(warmingUp || diverged));
                    consecutiveRejected = accepted ? 0 : consecutiveRejected + 1;
                    ++gFixes; if (accepted) ++gAccepted; else ++gRejected;
                    if (accepted && horiz <= kMaxHorizontalAccuracyForPdrSuppressionMeters) {
                        lastGoodGpsNs = ev.ns;
                        Vector3 desired = position - kalman.position();
                        reportOffset = reportOffset + kGpsAuthorityBlendGain * (desired - reportOffset);
                        strideCalibrator.onFix(kalman.position()[0], kalman.position()[1], horiz,
                                               hasBearing && hasSpeed &&
                                                   speed >= kMinGpsSpeedForHeadingCorrectionMps,
                                               bearingDeg * M_PI / 180.0);
                    }
                }

                if (hasSpeed && hasBearing) {
                    double bearingRad = bearingDeg * M_PI / 180.0;
                    if (speed >= kMinGpsSpeedForHeadingCorrectionMps) {
                        headingEstimator.observeReferenceCourse(bearingRad);
                        const Matrix3& m = attitude.rotationBodyToWorld();
                        deviceHeadingOffset.observe(std::atan2(m[0][1], m[1][1]), bearingRad);
                    }
                    double speedStd = std::max(0.3, speedAcc);
                    kalman.updateVelocity({speed * std::sin(bearingRad), speed * std::cos(bearingRad), 0.0},
                                          {speedStd, speedStd, speedStd * 4.0}, /*gate=*/false);
                }
                break;
            }
        }

        // Emit the reported track at 20 Hz, matching the device's log rate.
        if (haveState && (lastEmitNs == 0 || ev.ns - lastEmitNs >= 50'000'000LL)) {
            lastEmitNs = ev.ns;
            Vector3 p = kalman.position() + reportOffset;
            GeoPosition geo = toGeodetic(origin, p[0], p[1]);
            Vector3 v = kalman.velocity();
            const Matrix9& P = kalman.covariance();
            std::printf("%.3f,%.9f,%.9f,%.3f,%.3f,%.4f,%.3f,%.4f,%d,%d\n",
                        static_cast<double>(ev.ns - t0) / 1e9, geo.latitudeDeg, geo.longitudeDeg,
                        p[0], p[1], std::sqrt(v[0] * v[0] + v[1] * v[1]),
                        std::sqrt(std::max(0.0, P[0][0] + P[1][1] + P[2][2])),
                        strideCalibrator.scale(), strideCalibrator.calibrated() ? 1 : 0,
                        quiescent ? 1 : 0);
        }
    }
    std::fprintf(stderr,
                 "fixes %d (accepted %d, rejected %d) | steps considered %d, PDR applied %d | ZUPTs %d\n",
                 gFixes, gAccepted, gRejected, gSteps, gPdrApplied, gZupt);
    return 0;
}
