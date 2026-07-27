package com.androidfilter.app

import android.annotation.SuppressLint
import android.content.Context
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Bundle
import android.os.Looper

/**
 * Wraps the platform LocationManager (deliberately not Play Services'
 * FusedLocationProviderClient, to keep this demo dependency-light) and
 * forwards every fix straight into the native filter via [NativeEngine].
 *
 * GPS is the only absolute reference the filter gets; without it the native
 * engine has no anchor and simply won't start integrating (see
 * SensorEngine::onGpsFix in the native code).
 */
class LocationBridge(private val context: Context) {

    private var locationManager: LocationManager? = null
    private var listener: LocationListener? = null

    @SuppressLint("MissingPermission") // caller is required to have checked permissions first
    fun start() {
        val manager = context.getSystemService(Context.LOCATION_SERVICE) as LocationManager
        locationManager = manager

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

    private fun forward(location: Location) {
        NativeEngine.nativeOnGpsFix(
            location.latitude,
            location.longitude,
            if (location.hasAltitude()) location.altitude else 0.0,
            if (location.hasAccuracy()) location.accuracy else DEFAULT_HORIZONTAL_ACCURACY_METERS,
            location.hasSpeed(),
            location.speed,
            location.hasBearing(),
            location.bearing,
            if (location.hasSpeedAccuracy()) location.speedAccuracyMetersPerSecond else DEFAULT_SPEED_ACCURACY_MPS,
        )
    }

    companion object {
        private const val MIN_UPDATE_INTERVAL_MS = 1000L
        private const val MIN_UPDATE_DISTANCE_METERS = 0f
        private const val DEFAULT_HORIZONTAL_ACCURACY_METERS = 15f
        private const val DEFAULT_SPEED_ACCURACY_MPS = 1.5f
    }
}
