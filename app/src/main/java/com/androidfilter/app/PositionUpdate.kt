package com.androidfilter.app

import android.os.Parcelable
import kotlinx.parcelize.Parcelize
import kotlin.math.sqrt

/**
 * A single snapshot of the fusion filter's output, in a local East-North-Up
 * frame anchored to wherever the current tracking session got its first GPS
 * fix (see [originValid]/[originLatitudeDeg]/etc. to recover absolute
 * coordinates). This is the type pushed to every bound client -- in-process
 * (MainActivity) and cross-process (any other app bound via
 * IDeadReckoningService/IPositionUpdateListener) alike -- so it must stay a
 * simple Parcelable with no references back into this process.
 */
@Parcelize
data class PositionUpdate(
    val valid: Boolean,
    val timestampElapsedRealtimeNanos: Long,
    val eastMeters: Double,
    val northMeters: Double,
    val upMeters: Double,
    val velocityEastMps: Double,
    val velocityNorthMps: Double,
    val velocityUpMps: Double,
    val positionUncertaintyMeters: Double,
    val originValid: Boolean,
    val originLatitudeDeg: Double,
    val originLongitudeDeg: Double,
    val originAltitudeMeters: Double,
    // Whether upMeters currently includes barometer-assisted altitude
    // correction (only possible once a barometer reading has been anchored
    // against a good-accuracy GPS fix -- see SensorEngine::onGpsFix). False
    // means the Up axis is GPS/IMU only, which is typically noisier.
    val baroActive: Boolean,
    // Absolute WGS84 coordinates of this fix -- origin lat/lon plus the
    // local ENU offset, inverted natively (see geo_utils::toGeodetic).
    // Only meaningful when [originValid]; both are 0.0 otherwise, same as
    // [originLatitudeDeg]/[originLongitudeDeg]. This is what a map view
    // should plot; eastMeters/northMeters are only meaningful relative to
    // the (arbitrary, per-session) origin.
    val currentLatitudeDeg: Double,
    val currentLongitudeDeg: Double,
    // GNSS acquisition status, so a consumer can distinguish "the receiver
    // is working on it" from "nothing is happening" during the cold-start
    // wait -- no location callback arrives at all until the first fix, so
    // without these the gap is indistinguishable from a failure.
    val satellitesVisible: Int,
    /** Satellites contributing to a fix; roughly 4+ are needed for one. */
    val satellitesUsedInFix: Int,
    /** Live fixes received this session. Zero means none has arrived yet. */
    val fixCount: Int,
    /** Seconds since the last live fix, or -1.0 if none has arrived yet. */
    val secondsSinceLastFix: Double,
    /** Time to first fix in seconds, or 0.0 if not yet fixed. */
    val timeToFirstFixSeconds: Double,
    /**
     * Whether the system GPS provider is enabled. False means Location is
     * switched off, which otherwise looks identical to a receiver that is
     * simply still acquiring.
     */
    val gpsProviderEnabled: Boolean,
) : Parcelable {
    /** True once at least one live GPS fix has arrived this session. */
    val hasEverHadFix: Boolean get() = fixCount > 0

    val horizontalSpeedMps: Double
        get() = sqrt(velocityEastMps * velocityEastMps + velocityNorthMps * velocityNorthMps)

    companion object {
        val INVALID = PositionUpdate(
            valid = false,
            timestampElapsedRealtimeNanos = 0L,
            eastMeters = 0.0, northMeters = 0.0, upMeters = 0.0,
            velocityEastMps = 0.0, velocityNorthMps = 0.0, velocityUpMps = 0.0,
            positionUncertaintyMeters = 0.0,
            originValid = false,
            originLatitudeDeg = 0.0, originLongitudeDeg = 0.0, originAltitudeMeters = 0.0,
            baroActive = false,
            currentLatitudeDeg = 0.0, currentLongitudeDeg = 0.0,
            satellitesVisible = 0, satellitesUsedInFix = 0,
            fixCount = 0, secondsSinceLastFix = -1.0, timeToFirstFixSeconds = 0.0,
            gpsProviderEnabled = false,
        )

        /**
         * Unpacks the raw array returned by [NativeEngine.nativeGetState]:
         * [valid, px, py, pz, vx, vy, vz, positionUncertaintyMeters,
         *  originValid, originLat, originLon, originAlt, baroActive,
         *  currentLat, currentLon].
         */
        fun fromNative(
            values: DoubleArray,
            timestampElapsedRealtimeNanos: Long,
            satellitesVisible: Int = 0,
            satellitesUsedInFix: Int = 0,
            fixCount: Int = 0,
            secondsSinceLastFix: Double = -1.0,
            timeToFirstFixSeconds: Double = 0.0,
            gpsProviderEnabled: Boolean = false,
        ): PositionUpdate {
            if (values.size < 15) return INVALID
            return PositionUpdate(
                valid = values[0] != 0.0,
                timestampElapsedRealtimeNanos = timestampElapsedRealtimeNanos,
                eastMeters = values[1],
                northMeters = values[2],
                upMeters = values[3],
                velocityEastMps = values[4],
                velocityNorthMps = values[5],
                velocityUpMps = values[6],
                positionUncertaintyMeters = values[7],
                originValid = values[8] != 0.0,
                originLatitudeDeg = values[9],
                originLongitudeDeg = values[10],
                originAltitudeMeters = values[11],
                baroActive = values[12] != 0.0,
                currentLatitudeDeg = values[13],
                currentLongitudeDeg = values[14],
                satellitesVisible = satellitesVisible,
                satellitesUsedInFix = satellitesUsedInFix,
                fixCount = fixCount,
                secondsSinceLastFix = secondsSinceLastFix,
                timeToFirstFixSeconds = timeToFirstFixSeconds,
                gpsProviderEnabled = gpsProviderEnabled,
            )
        }
    }
}
