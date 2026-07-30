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
     * Internal state for diagnosis, as
     * [accelVariance, stationaryVarianceThreshold, stationary(0/1),
     *  secondsSinceZupt, secondsSinceStep, lastGpsSpeedMps,
     *  pdrSuppressed(0/1), accelSampleIntervalSeconds,
     *  lastGpsAccuracyMeters, secondsSinceGoodGpsFix,
     *  stepCount, platformStepSensorPresent(0/1), platformStepCount].
     *
     * The last three exist because a zero step count is ambiguous on its
     * own: the platform's TYPE_STEP_DETECTOR can be absent, or present and
     * silent, and those look identical from outside. `stepCount` is our
     * accelerometer detector's count and the `platform` entries are the
     * platform sensor's; both always run, and whichever is producing steps
     * drives PDR, with the platform preferred while both are.
     *
     * Deliberately outside [PositionUpdate] and the AIDL surface: this exists
     * to explain *this* app's behaviour, not to be consumed by other apps.
     * Symptoms like "it shows velocity while I'm standing still" are
     * otherwise unattributable -- whether stationarity was never detected,
     * or was detected and ZUPT still didn't hold, look identical from
     * outside.
     */
    external fun nativeGetDiagnostics(): DoubleArray

    /**
     * Seeds the stride calibration learned in a previous session. Fitting it
     * requires GPS-confirmed walking, so without this every session restarts
     * from the population-average stride -- the dominant GPS-free error term
     * (a 30%-off stride costs roughly 100 m over a four-minute gap, versus
     * about 2 m calibrated).
     *
     * [calibrated] must reflect whether the scale was genuinely fitted, not
     * merely stored: it also decides how much uncertainty PDR advertises.
     */
    external fun nativeSeedStepLengthCalibration(scale: Double, calibrated: Boolean)

    /**
     * Returns [stepLengthScale, calibrated(0/1), pinnedAtLimit(0/1)] -- the
     * first two for persisting across sessions.
     *
     * "Pinned" means the least-squares fit wants a scale outside the clamp:
     * the step-length model failing for the current carry position rather
     * than a calibration. Such a fit reports as *not* calibrated, so PDR
     * yields to GPS, and it is worth distinguishing from "still learning"
     * because more walking will not fix it.
     */
    external fun nativeGetStepLengthCalibration(): DoubleArray

    /**
     * A recordable data stream. [bit] must stay in sync with
     * androidfilter::LogStream in data_logger.h; the mask passed to
     * [nativeStartLogging] is the bitwise-or of the selected streams' bits.
     *
     * The IMU streams ([ACCELEROMETER], [GYROSCOPE], [MAGNETOMETER],
     * [ROTATION_VECTOR]) each produce hundreds of rows per second, so a long
     * session with all of them on generates substantial files; [GPS_FIX],
     * [STEP_DETECTOR], and [FILTER_STATE] are comparatively tiny.
     */
    enum class LogStream(val bit: Int) {
        ACCELEROMETER(1 shl 0),
        GYROSCOPE(1 shl 1),
        MAGNETOMETER(1 shl 2),
        ROTATION_VECTOR(1 shl 3),
        PRESSURE(1 shl 4),
        STEP_DETECTOR(1 shl 5),
        GPS_FIX(1 shl 6),
        /** Fused output: position/velocity/bias, computed lat/lon, headings. */
        FILTER_STATE(1 shl 7),
    }

    /**
     * Starts writing one CSV per selected stream into [sessionDirectory],
     * which is created if it doesn't exist. Returns false if the engine
     * isn't running, [streamMask] selects nothing, or the files can't be
     * opened.
     *
     * Logging is independent of the filter: it can be started and stopped
     * freely mid-session, and nothing is recorded by default. Writes happen
     * on a dedicated thread so the sensor thread is never blocked on file
     * I/O -- see data_logger.h.
     */
    external fun nativeStartLogging(sessionDirectory: String, streamMask: Int): Boolean

    /** Flushes and closes the current logging session; safe if not logging. */
    external fun nativeStopLogging()

    external fun nativeIsLoggingActive(): Boolean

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
