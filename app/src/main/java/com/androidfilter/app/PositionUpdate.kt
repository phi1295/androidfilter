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
) : Parcelable {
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
        )

        /**
         * Unpacks the raw array returned by [NativeEngine.nativeGetState]:
         * [valid, px, py, pz, vx, vy, vz, positionUncertaintyMeters,
         *  originValid, originLat, originLon, originAlt, baroActive].
         */
        fun fromNative(values: DoubleArray, timestampElapsedRealtimeNanos: Long): PositionUpdate {
            if (values.size < 13) return INVALID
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
            )
        }
    }
}
