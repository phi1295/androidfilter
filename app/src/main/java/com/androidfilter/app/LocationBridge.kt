package com.androidfilter.app

import android.annotation.SuppressLint
import android.content.Context
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Bundle
import android.os.Looper
import android.os.SystemClock

/**
 * Wraps the platform LocationManager (deliberately not Play Services'
 * FusedLocationProviderClient, to keep this demo dependency-light) and
 * forwards fixes into the native filter via [NativeEngine].
 *
 * GPS is the only absolute reference the filter gets; without at least one
 * fix the native engine has no anchor and won't start integrating (see
 * SensorEngine::onGpsFix in the native code). To avoid making every session
 * wait for a fresh live fix, [start] first seeds the filter from whatever
 * last-known location the platform already has cached, if one isn't too
 * stale to be a reasonable starting guess.
 */
class LocationBridge(private val context: Context) {

    private var locationManager: LocationManager? = null
    private var listener: LocationListener? = null

    @SuppressLint("MissingPermission") // caller is required to have checked permissions first
    fun start() {
        val manager = context.getSystemService(Context.LOCATION_SERVICE) as LocationManager
        locationManager = manager

        seedFromLastKnownLocation(manager)

        val newListener = object : LocationListener {
            override fun onLocationChanged(location: Location) = forward(location)

            @Deprecated("Deprecated in Java", ReplaceWith(""))
            override fun onStatusChanged(provider: String?, status: Int, extras: Bundle?) = Unit
            override fun onProviderEnabled(provider: String) = Unit
            override fun onProviderDisabled(provider: String) = Unit
        }
        listener = newListener

        if (manager.isProviderEnabled(LocationManager.GPS_PROVIDER)) {
            manager.requestLocationUpdates(
                LocationManager.GPS_PROVIDER,
                MIN_UPDATE_INTERVAL_MS,
                MIN_UPDATE_DISTANCE_METERS,
                newListener,
                Looper.getMainLooper(),
            )
        }
    }

    fun stop() {
        listener?.let { locationManager?.removeUpdates(it) }
        listener = null
        locationManager = null
    }

    /**
     * Seeds the filter from the freshest last-known fix across GPS/network
     * providers, if one exists and isn't too old to trust. This only ever
     * affects the *first* fix the native engine sees -- SensorEngine::onGpsFix
     * treats whichever fix arrives first as the one that anchors the local
     * ENU origin and seeds initial state, live or not.
     */
    @SuppressLint("MissingPermission")
    private fun seedFromLastKnownLocation(manager: LocationManager) {
        val best = listOf(LocationManager.GPS_PROVIDER, LocationManager.NETWORK_PROVIDER)
            .filter { manager.allProviders.contains(it) }
            .mapNotNull { provider -> runCatching { manager.getLastKnownLocation(provider) }.getOrNull() }
            .maxByOrNull { it.elapsedRealtimeNanos }
            ?: return

        val ageMs = (SystemClock.elapsedRealtimeNanos() - best.elapsedRealtimeNanos) / 1_000_000
        if (ageMs > MAX_LAST_KNOWN_AGE_MS) return // too stale to be a useful starting guess

        // A stale fix might not reflect where the device is *now*. Inflate its
        // position uncertainty by how far the device could plausibly have
        // moved since, so the filter doesn't overtrust this seed -- the first
        // live fix (or, once moving, the Kalman update itself) will correct it
        // quickly precisely because this seed's covariance is left wide open.
        val extraUncertaintyMeters = (ageMs / 1000.0 * MAX_PLAUSIBLE_SPEED_MPS).toFloat()
        forward(best, extraUncertaintyMeters)
    }

    private fun forward(location: Location, extraUncertaintyMeters: Float = 0f) {
        val horizontalAccuracy =
            (if (location.hasAccuracy()) location.accuracy else DEFAULT_HORIZONTAL_ACCURACY_METERS) +
                extraUncertaintyMeters
        NativeEngine.nativeOnGpsFix(
            location.latitude,
            location.longitude,
            if (location.hasAltitude()) location.altitude else 0.0,
            horizontalAccuracy,
            location.hasSpeed(),
            location.speed,
            location.hasBearing(),
            location.bearing,
            if (location.hasSpeedAccuracy()) location.speedAccuracyMetersPerSecond else DEFAULT_SPEED_ACCURACY_MPS,
            location.hasVerticalAccuracy(),
            location.verticalAccuracyMeters + extraUncertaintyMeters,
        )
    }

    companion object {
        private const val MIN_UPDATE_INTERVAL_MS = 1000L
        private const val MIN_UPDATE_DISTANCE_METERS = 0f
        private const val DEFAULT_HORIZONTAL_ACCURACY_METERS = 15f
        private const val DEFAULT_SPEED_ACCURACY_MPS = 1.5f

        private const val MAX_LAST_KNOWN_AGE_MS = 15 * 60 * 1000L // 15 minutes
        // Conservative upper bound on how fast the device could realistically
        // be moving (brisk run/cycling), used only to size the seed's
        // uncertainty growth with age -- not a claim about actual speed.
        private const val MAX_PLAUSIBLE_SPEED_MPS = 12.0
    }
}
