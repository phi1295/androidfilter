package com.androidfilter.app

/**
 * Thin JNI facade over the native (C++) sensor-fusion engine implemented in
 * app/src/main/cpp. All actual filter math and sensor reading happens in
 * native code on a dedicated thread; nothing here touches the sensor data
 * itself, so this object incurs no per-sample JNI or GC overhead.
 */
object NativeEngine {
    init {
        System.loadLibrary("androidfilter")
    }

    /**
     * Where the world-frame attitude estimate comes from -- see
     * androidfilter::AttitudeSource in sensor_engine.h for the full
     * tradeoff. [nativeValue] must stay in sync with the `attitudeSource`
     * values Java_..._nativeStart understands in jni_bridge.cpp.
     */
    enum class AttitudeSource(val nativeValue: Int) {
        /** This app's own gyro+accel+mag DCM complementary filter (attitude_estimator.cpp). */
        COMPLEMENTARY_FILTER(0),
        /** Android's own sensor fusion, via ASENSOR_TYPE_ROTATION_VECTOR. */
        PLATFORM_ROTATION_VECTOR(1),
    }

    /**
     * Starts the native sensor thread. Returns false if required sensors are
     * missing (the accelerometer always; the gyroscope only if
     * [attitudeSource] is [AttitudeSource.COMPLEMENTARY_FILTER] and the
     * device also lacks a rotation vector sensor to fall back to).
     */
    external fun nativeStart(packageName: String, attitudeSource: Int): Boolean

    /** Stops and joins the native sensor thread. */
    external fun nativeStop()

    /**
     * Feeds a GPS/location fix into the filter's measurement update. When a
     * barometer is present and this fix's vertical accuracy is good enough,
     * it also re-anchors the barometer's altitude offset (see
     * SensorEngine::onGpsFix in the native code).
     */
    external fun nativeOnGpsFix(
        latitudeDeg: Double,
        longitudeDeg: Double,
        altitudeMeters: Double,
        horizontalAccuracyMeters: Float,
        hasSpeed: Boolean,
        speedMetersPerSecond: Float,
        hasBearing: Boolean,
        bearingDeg: Float,
        speedAccuracyMetersPerSecond: Float,
        hasVerticalAccuracy: Boolean,
        verticalAccuracyMeters: Float,
    )

    /**
     * Returns the latest filter state as
     * [valid(0/1), px, py, pz, vx, vy, vz, positionUncertaintyMeters,
     *  originValid(0/1), originLat, originLon, originAlt, baroActive(0/1),
     *  currentLat, currentLon].
     * currentLat/currentLon are only meaningful when originValid is set;
     * they're the absolute WGS84 coordinates of the current local-frame
     * position, computed natively (see geo_utils::toGeodetic) so callers
     * never have to redo that conversion themselves.
     */
    external fun nativeGetState(): DoubleArray
}
