package com.androidfilter.app

import android.annotation.SuppressLint
import android.content.Context
import android.location.GnssStatus
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Bundle
import android.os.Handler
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
    private var gnssCallback: GnssStatus.Callback? = null

    /**
     * GNSS acquisition status, for telling "the receiver is working on it"
     * apart from "nothing is happening" during the cold-start wait before the
     * first fix -- which is otherwise invisible, since no location callback
     * arrives at all until a fix exists.
     *
     * All of these are written from GNSS/location callbacks and read when
     * building a [PositionUpdate]. Both happen on the main looper (see the
     * Handler passed to registerGnssStatusCallback and requestLocationUpdates),
     * so the @Volatile markers are belt-and-braces rather than load-bearing.
     */
    @Volatile
    var satellitesVisible: Int = 0
        private set

    /** Satellites actually contributing to a fix; roughly 4+ are needed for one. */
    @Volatile
    var satellitesUsedInFix: Int = 0
        private set

    @Volatile
    var fixCount: Int = 0
        private set

    /** [SystemClock.elapsedRealtimeNanos] of the last fix, or 0 if none yet. */
    @Volatile
    var lastFixElapsedRealtimeNanos: Long = 0L
        private set

    /** Time to first fix as the GNSS engine reported it, or 0 if not yet fixed. */
    @Volatile
    var timeToFirstFixSeconds: Double = 0.0
        private set

    /**
     * Whether the system GPS provider is currently enabled. Distinguishes
     * "Location is switched off" from "the receiver is still acquiring" --
     * both otherwise present as no fixes and no satellites, which is
     * especially confusing when the toggle is being used deliberately to
     * test GPS-free behaviour.
     */
    @Volatile
    var gpsProviderEnabled: Boolean = false
        private set

    @SuppressLint("MissingPermission") // caller is required to have checked permissions first
    fun start() {
        val manager = context.getSystemService(Context.LOCATION_SERVICE) as LocationManager
        locationManager = manager

        registerGnssStatus(manager)
        seedFromLastKnownLocation(manager)

        val newListener = object : LocationListener {
            override fun onLocationChanged(location: Location) {
                // Counted here rather than in forward(), which is also the
                // path a cached last-known seed takes -- that isn't a live
                // fix and shouldn't read as one in the acquisition status.
                fixCount++
                lastFixElapsedRealtimeNanos = SystemClock.elapsedRealtimeNanos()
                forward(location)
            }

            @Deprecated("Deprecated in Java", ReplaceWith(""))
            override fun onStatusChanged(provider: String?, status: Int, extras: Bundle?) = Unit

            override fun onProviderEnabled(provider: String) {
                if (provider == LocationManager.GPS_PROVIDER) gpsProviderEnabled = true
            }

            override fun onProviderDisabled(provider: String) {
                if (provider != LocationManager.GPS_PROVIDER) return
                gpsProviderEnabled = false
                // No further satellite callbacks will arrive; leaving the
                // last counts up would misreport a disabled receiver as one
                // still tracking satellites.
                satellitesVisible = 0
                satellitesUsedInFix = 0
            }
        }
        listener = newListener

        gpsProviderEnabled = manager.isProviderEnabled(LocationManager.GPS_PROVIDER)
        if (gpsProviderEnabled) {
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
        gnssCallback?.let { locationManager?.unregisterGnssStatusCallback(it) }
        listener = null
        gnssCallback = null
        locationManager = null
        satellitesVisible = 0
        satellitesUsedInFix = 0
    }

    /**
     * Subscribes to GNSS satellite status. Unlike location updates, these
     * callbacks arrive continuously *while acquiring*, which is exactly the
     * window the user otherwise has no visibility into: a receiver that can
     * see ten satellites but hasn't locked yet looks identical to one that
     * isn't running at all.
     */
    @SuppressLint("MissingPermission")
    private fun registerGnssStatus(manager: LocationManager) {
        val callback = object : GnssStatus.Callback() {
            override fun onSatelliteStatusChanged(status: GnssStatus) {
                satellitesVisible = status.satelliteCount
                var used = 0
                for (i in 0 until status.satelliteCount) {
                    if (status.usedInFix(i)) used++
                }
                satellitesUsedInFix = used
            }

            override fun onFirstFix(ttffMillis: Int) {
                timeToFirstFixSeconds = ttffMillis / 1000.0
            }

            override fun onStopped() {
                satellitesVisible = 0
                satellitesUsedInFix = 0
            }
        }
        gnssCallback = callback
        manager.registerGnssStatusCallback(callback, Handler(Looper.getMainLooper()))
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
