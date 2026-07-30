#include <jni.h>

#include <android/log.h>

#include <memory>
#include <mutex>
#include <string>

#include "geo_utils.h"
#include "sensor_engine.h"

#define LOG_TAG "AndroidFilter"
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

namespace {

// Single shared engine instance: this app runs one dead-reckoning session
// per process, owned by DeadReckoningService. A real multi-session app would
// thread an opaque handle back to Kotlin instead of relying on a
// process-wide global.
std::mutex gEngineMutex;
std::unique_ptr<androidfilter::SensorEngine> gEngine;

} // namespace

// attitudeSource: 0 = kComplementaryFilter, 1 = kPlatformRotationVector.
// Any other value falls back to kComplementaryFilter -- see NativeEngine.AttitudeSource.
extern "C" JNIEXPORT jboolean JNICALL
Java_com_androidfilter_app_NativeEngine_nativeStart(
    JNIEnv* env, jobject /*thiz*/, jstring packageName, jint attitudeSource) {
    const char* pkgChars = env->GetStringUTFChars(packageName, nullptr);
    std::string pkg(pkgChars ? pkgChars : "");
    env->ReleaseStringUTFChars(packageName, pkgChars);

    androidfilter::AttitudeSource source = attitudeSource == 1
        ? androidfilter::AttitudeSource::kPlatformRotationVector
        : androidfilter::AttitudeSource::kComplementaryFilter;

    std::lock_guard<std::mutex> lock(gEngineMutex);
    if (!gEngine) {
        gEngine = std::make_unique<androidfilter::SensorEngine>();
    }
    bool started = gEngine->start(pkg, source);
    if (!started) {
        LOGE("SensorEngine failed to start");
    }
    return started ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT void JNICALL
Java_com_androidfilter_app_NativeEngine_nativeStop(JNIEnv* /*env*/, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(gEngineMutex);
    if (gEngine) {
        gEngine->stop();
        gEngine.reset();
    }
}

extern "C" JNIEXPORT void JNICALL
Java_com_androidfilter_app_NativeEngine_nativeOnGpsFix(
    JNIEnv* /*env*/, jobject /*thiz*/,
    jdouble latitudeDeg, jdouble longitudeDeg, jdouble altitudeMeters,
    jfloat horizontalAccuracyMeters,
    jboolean hasSpeed, jfloat speedMetersPerSecond,
    jboolean hasBearing, jfloat bearingDeg,
    jfloat speedAccuracyMetersPerSecond,
    jboolean hasVerticalAccuracy, jfloat verticalAccuracyMeters) {
    std::lock_guard<std::mutex> lock(gEngineMutex);
    if (!gEngine) return;
    gEngine->onGpsFix(latitudeDeg, longitudeDeg, altitudeMeters, horizontalAccuracyMeters,
                       hasSpeed == JNI_TRUE, speedMetersPerSecond,
                       hasBearing == JNI_TRUE, bearingDeg, speedAccuracyMetersPerSecond,
                       hasVerticalAccuracy == JNI_TRUE, verticalAccuracyMeters);
}

// Returns internal diagnostic state as
// [accelVariance, stationaryVarianceThreshold, stationary(0/1),
//  secondsSinceZupt, secondsSinceStep, lastGpsSpeedMps, pdrSuppressed(0/1),
//  accelSampleIntervalSeconds, lastGpsAccuracyMeters, secondsSinceGoodGpsFix,
//  stepCount, platformStepSensorPresent(0/1), platformStepCount].
// Deliberately not part of PositionUpdate: this is for diagnosing this app,
// not for the cross-process API other apps consume.
extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_androidfilter_app_NativeEngine_nativeGetDiagnostics(JNIEnv* env, jobject /*thiz*/) {
    androidfilter::EngineDiagnostics d;
    {
        std::lock_guard<std::mutex> lock(gEngineMutex);
        if (gEngine) d = gEngine->diagnostics();
    }
    double values[13] = {
        d.accelVariance,
        d.stationaryVarianceThreshold,
        d.stationary ? 1.0 : 0.0,
        d.secondsSinceZupt,
        d.secondsSinceStep,
        d.lastGpsSpeedMps,
        d.pdrSuppressed ? 1.0 : 0.0,
        d.accelSampleIntervalSeconds,
        d.lastGpsAccuracyMeters,
        d.secondsSinceGoodGpsFix,
        static_cast<double>(d.stepCount),
        d.platformStepSensorPresent ? 1.0 : 0.0,
        static_cast<double>(d.platformStepCount),
    };
    jdoubleArray result = env->NewDoubleArray(13);
    env->SetDoubleArrayRegion(result, 0, 13, values);
    return result;
}

// Seeds the stride calibration learned in a previous session, so PDR doesn't
// re-pay the uncalibrated penalty every time the process restarts. Safe to
// call before or after the engine starts; a no-op if it isn't running.
extern "C" JNIEXPORT void JNICALL
Java_com_androidfilter_app_NativeEngine_nativeSeedStepLengthCalibration(
    JNIEnv* /*env*/, jobject /*thiz*/, jdouble scale, jboolean calibrated) {
    std::lock_guard<std::mutex> lock(gEngineMutex);
    if (gEngine) gEngine->seedStepLengthCalibration(scale, calibrated == JNI_TRUE);
}

// Returns [stepLengthScale, calibrated(0/1)] so the Kotlin layer can persist
// both in one call rather than racing two separate reads.
extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_androidfilter_app_NativeEngine_nativeGetStepLengthCalibration(
    JNIEnv* env, jobject /*thiz*/) {
    double values[3] = {1.0, 0.0, 0.0};
    {
        std::lock_guard<std::mutex> lock(gEngineMutex);
        if (gEngine) {
            values[0] = gEngine->stepLengthScale();
            values[1] = gEngine->haveStepLengthCalibration() ? 1.0 : 0.0;
            values[2] = gEngine->stepLengthScalePinned() ? 1.0 : 0.0;
        }
    }
    jdoubleArray result = env->NewDoubleArray(3);
    env->SetDoubleArrayRegion(result, 0, 3, values);
    return result;
}

// Starts a logging session writing one CSV per selected stream into
// `sessionDirectory`. `streamMask` is a bitmask of androidfilter::LogStream
// values -- see NativeEngine.LogStream on the Kotlin side, which must stay
// in sync. Returns false if no engine is running, no stream was selected, or
// the files couldn't be opened.
extern "C" JNIEXPORT jboolean JNICALL
Java_com_androidfilter_app_NativeEngine_nativeStartLogging(
    JNIEnv* env, jobject /*thiz*/, jstring sessionDirectory, jint streamMask) {
    const char* dirChars = env->GetStringUTFChars(sessionDirectory, nullptr);
    std::string dir(dirChars ? dirChars : "");
    env->ReleaseStringUTFChars(sessionDirectory, dirChars);

    std::lock_guard<std::mutex> lock(gEngineMutex);
    if (!gEngine) {
        LOGE("Cannot start logging: engine is not running");
        return JNI_FALSE;
    }
    bool started = gEngine->startLogging(dir, static_cast<uint32_t>(streamMask));
    if (!started) {
        LOGE("Failed to start logging session in %s", dir.c_str());
    }
    return started ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT void JNICALL
Java_com_androidfilter_app_NativeEngine_nativeStopLogging(JNIEnv* /*env*/, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(gEngineMutex);
    if (gEngine) gEngine->stopLogging();
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_androidfilter_app_NativeEngine_nativeIsLoggingActive(JNIEnv* /*env*/, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(gEngineMutex);
    return (gEngine && gEngine->loggingActive()) ? JNI_TRUE : JNI_FALSE;
}

// Returns [valid, px, py, pz, vx, vy, vz, positionUncertaintyMeters,
//          originValid, originLat, originLon, originAlt, baroActive,
//          currentLat, currentLon]
// (0/1 for booleans). currentLat/currentLon are the absolute WGS84
// coordinates of the current position -- origin_ (lat/lon) plus the local
// ENU offset (px, py), inverted via geo_utils::toGeodetic -- so consumers
// that just want a point to plot on a map don't have to reimplement that
// conversion themselves. Only meaningful when originValid; 0.0 otherwise.
extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_androidfilter_app_NativeEngine_nativeGetState(JNIEnv* env, jobject /*thiz*/) {
    androidfilter::EngineSnapshot snap;
    {
        std::lock_guard<std::mutex> lock(gEngineMutex);
        if (gEngine) snap = gEngine->snapshot();
    }

    double currentLat = 0.0;
    double currentLon = 0.0;
    if (snap.originValid) {
        androidfilter::GeoOrigin origin{
            snap.originLatitudeDeg, snap.originLongitudeDeg, snap.originAltitudeMeters, true};
        androidfilter::GeoPosition current =
            androidfilter::toGeodetic(origin, snap.position[0], snap.position[1]);
        currentLat = current.latitudeDeg;
        currentLon = current.longitudeDeg;
    }

    jdoubleArray result = env->NewDoubleArray(15);
    double values[15] = {
        snap.valid ? 1.0 : 0.0,
        snap.position[0], snap.position[1], snap.position[2],
        snap.velocity[0], snap.velocity[1], snap.velocity[2],
        snap.positionUncertaintyMeters,
        snap.originValid ? 1.0 : 0.0,
        snap.originLatitudeDeg, snap.originLongitudeDeg, snap.originAltitudeMeters,
        snap.baroActive ? 1.0 : 0.0,
        currentLat, currentLon
    };
    env->SetDoubleArrayRegion(result, 0, 15, values);
    return result;
}
