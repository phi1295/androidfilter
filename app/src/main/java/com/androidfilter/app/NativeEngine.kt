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

    /** Starts the native sensor thread. Returns false if required sensors are missing. */
    external fun nativeStart(packageName: String): Boolean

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
     *  originValid(0/1), originLat, originLon, originAlt, baroActive(0/1)].
     */
    external fun nativeGetState(): DoubleArray
}
