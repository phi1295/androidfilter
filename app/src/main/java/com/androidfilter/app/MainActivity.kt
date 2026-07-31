package com.androidfilter.app

import android.Manifest
import android.content.ComponentName
import android.content.Context
import android.content.Intent
import android.content.ServiceConnection
import android.content.pm.PackageManager
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.IBinder
import android.os.Looper
import android.os.PowerManager
import android.os.RemoteException
import android.os.SystemClock
import android.provider.Settings
import android.widget.Button
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat

/**
 * Minimal UI: start/stop the dead-reckoning foreground service, and offer a
 * shortcut to exempt the app from battery optimization (Doze/App Standby),
 * which is the other half -- alongside the foreground service itself -- of
 * keeping Android from throttling this app in the background.
 *
 * Deliberately consumes the filter's output the same way any third-party
 * app would: by binding to [DeadReckoningService] and registering an
 * [IPositionUpdateListener] over the [IDeadReckoningService] AIDL
 * interface, rather than through any in-process shortcut. That keeps this
 * screen an honest demonstration of the external API.
 */
class MainActivity : AppCompatActivity() {

    private lateinit var statusText: TextView
    private lateinit var positionText: TextView

    private var service: IDeadReckoningService? = null
    private var bound = false

    /** Whether tracking has been asked for, regardless of whether it's working yet. */
    private var trackingRequested = false
    /** Set when the location permission request comes back denied. */
    private var permissionDenied = false

    /**
     * The newest update received, and when. Both are needed to distinguish
     * "no update has ever arrived" (service never started, or bind failed)
     * from "updates were arriving and have stopped" -- previously the screen
     * simply kept displaying whatever it last rendered, so both looked
     * identical to a working app that happened to be waiting on GPS.
     */
    private var latestUpdate: PositionUpdate? = null
    private var latestUpdateAtElapsedRealtime = 0L

    private val uiHandler = Handler(Looper.getMainLooper())

    /**
     * Re-renders on a timer rather than only on incoming updates, so the
     * screen still reports the truth when *no* updates are arriving -- which
     * is exactly the case that previously left stale layout defaults on
     * screen with no way to tell the app apart from a hung one.
     */
    private val uiRefreshRunnable = object : Runnable {
        override fun run() {
            renderUiState()
            uiHandler.postDelayed(this, UI_REFRESH_INTERVAL_MS)
        }
    }

    private val positionListener = object : IPositionUpdateListener.Stub() {
        override fun onPositionUpdate(update: PositionUpdate) {
            // AIDL callbacks land on a Binder thread, not the main thread.
            uiHandler.post {
                latestUpdate = update
                latestUpdateAtElapsedRealtime = SystemClock.elapsedRealtime()
                renderUiState()
            }
        }
    }

    private val connection = object : ServiceConnection {
        override fun onServiceConnected(name: ComponentName?, binder: IBinder?) {
            val svc = IDeadReckoningService.Stub.asInterface(binder)
            service = svc
            bound = true
            try {
                svc.registerListener(positionListener)
            } catch (_: RemoteException) {
                // Service died between bind and register; onServiceDisconnected will follow.
            }
        }

        override fun onServiceDisconnected(name: ComponentName?) {
            service = null
            bound = false
            renderUiState()
        }
    }

    private val permissionLauncher =
        registerForActivityResult(androidx.activity.result.contract.ActivityResultContracts.RequestMultiplePermissions()) { _ ->
            // Re-check the real permission state instead of reading the
            // result map. The map only contains permissions that were
            // actually *requested*, and requestPermissionsAndStart only
            // requests the missing ones -- so on Android 13+ with location
            // already granted and POST_NOTIFICATIONS missing, the map has no
            // location entry at all. Keying off it treated that as a denial
            // and silently refused to start tracking, with the UI left
            // reading "Stopped".
            //
            // POST_NOTIFICATIONS is deliberately not required: denying it
            // only hides the foreground-service notification, it does not
            // stop the service from running.
            if (hasLocationPermission()) {
                permissionDenied = false
                startTracking()
            } else {
                // Recorded rather than only toasted: a toast is gone in
                // seconds, and this is the state most likely to look like
                // the app is simply stuck.
                permissionDenied = true
                trackingRequested = false
                Toast.makeText(this, R.string.location_permission_required, Toast.LENGTH_LONG).show()
                renderUiState()
            }
        }

    private fun hasLocationPermission(): Boolean =
        ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION) ==
            PackageManager.PERMISSION_GRANTED

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        statusText = findViewById(R.id.statusText)
        positionText = findViewById(R.id.positionText)

        findViewById<Button>(R.id.startButton).setOnClickListener { requestPermissionsAndStart() }
        findViewById<Button>(R.id.stopButton).setOnClickListener { stopTracking() }
        findViewById<Button>(R.id.batterySettingsButton).setOnClickListener { openBatteryOptimizationSettings() }
        findViewById<Button>(R.id.viewOnMapButton).setOnClickListener {
            startActivity(Intent(this, MapActivity::class.java))
        }
        findViewById<Button>(R.id.dataLoggingButton).setOnClickListener {
            startActivity(Intent(this, LoggingActivity::class.java))
        }

        applySustainedPerformanceMode()

        // Tracking is meant to be always-on, so a fresh launch starts it
        // unconditionally rather than deferring to TrackingPreferences.
        // Honouring that flag here meant a single Stop press persisted
        // across every future launch, leaving the app sitting on "Not
        // tracking" indefinitely -- the flag's job is to tell BootReceiver
        // whether to come up after a reboot, not to gate the app's own
        // startup.
        //
        // Idempotent when the service is already running (e.g. BootReceiver
        // started it): startTracking just binds to it. The savedInstanceState
        // guard keeps a configuration change -- rotation, theme switch --
        // from restarting tracking the user deliberately stopped a moment
        // ago, since that isn't a fresh launch.
        if (savedInstanceState == null) {
            requestPermissionsAndStart()
        }
    }

    override fun onResume() {
        super.onResume()
        // Permission may have been granted from system settings while we were
        // away, which nothing else would notice.
        if (permissionDenied && hasLocationPermission()) permissionDenied = false
        renderUiState()
        uiHandler.post(uiRefreshRunnable)
    }

    override fun onPause() {
        uiHandler.removeCallbacks(uiRefreshRunnable)
        super.onPause()
    }

    override fun onDestroy() {
        uiHandler.removeCallbacks(uiRefreshRunnable)
        unbindIfNeeded()
        super.onDestroy()
    }

    private fun requestPermissionsAndStart() {
        val missing = mutableListOf<String>()
        if (!hasLocationPermission()) missing += Manifest.permission.ACCESS_FINE_LOCATION
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU &&
            ContextCompat.checkSelfPermission(this, Manifest.permission.POST_NOTIFICATIONS) !=
            PackageManager.PERMISSION_GRANTED
        ) {
            missing += Manifest.permission.POST_NOTIFICATIONS
        }
        // Android 10+ gates TYPE_STEP_DETECTOR behind this. PDR no longer
        // depends on that sensor -- steps come from the accelerometer now
        // (see step_detector.h) -- so denying this costs nothing functional.
        // It is still requested because the platform sensor is kept enabled
        // purely as a comparison against our own detector, and without the
        // permission that comparison silently reads as zero, which is the
        // exact ambiguity it exists to resolve.
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q &&
            ContextCompat.checkSelfPermission(this, Manifest.permission.ACTIVITY_RECOGNITION) !=
            PackageManager.PERMISSION_GRANTED
        ) {
            missing += Manifest.permission.ACTIVITY_RECOGNITION
        }

        // Location is the only permission tracking actually depends on, so
        // start the moment it's held. POST_NOTIFICATIONS only controls
        // whether the foreground-service notification is visible; blocking
        // the start on its dialog would stall tracking for no functional
        // reason (and, before the launcher callback was fixed, silently
        // prevented it entirely).
        if (hasLocationPermission()) startTracking()
        if (missing.isNotEmpty()) permissionLauncher.launch(missing.toTypedArray())
    }

    private fun startTracking() {
        // Idempotent: requestPermissionsAndStart may start tracking and then
        // have its permission callback arrive and try again.
        if (trackingRequested) {
            renderUiState()
            return
        }
        val intent = Intent(this, DeadReckoningService::class.java)
        ContextCompat.startForegroundService(this, intent)
        bindService(intent, connection, Context.BIND_AUTO_CREATE)
        trackingRequested = true
        TrackingPreferences.setEnabled(this, true)
        renderUiState()
    }

    private fun stopTracking() {
        unbindIfNeeded()
        stopService(Intent(this, DeadReckoningService::class.java))
        trackingRequested = false
        latestUpdate = null
        latestUpdateAtElapsedRealtime = 0L
        TrackingPreferences.setEnabled(this, false)
        renderUiState()
    }

    private fun unbindIfNeeded() {
        if (!bound) return
        try {
            service?.unregisterListener(positionListener)
        } catch (_: RemoteException) {
            // Service already gone; nothing to unregister.
        }
        unbindService(connection)
        bound = false
        service = null
    }

    /**
     * Renders whatever is actually true right now, in priority order, so no
     * state is ever silent. Every branch here was previously reachable while
     * the screen showed nothing but its layout defaults ("Stopped" plus a
     * GPS-waiting message), which made a permission problem, a failed
     * service start, and a genuine cold-start GPS wait all look identical.
     */
    private fun renderUiState() {
        val update = latestUpdate

        // 1. Permission missing: nothing else can proceed, and this is the
        //    one state the user has to leave the app to resolve.
        if (permissionDenied || !hasLocationPermission()) {
            statusText.setText(R.string.status_permission_required)
            positionText.setText(R.string.position_permission_required)
            return
        }

        // 2. Not tracking. Say so plainly rather than implying a GPS wait.
        if (!trackingRequested) {
            statusText.setText(R.string.status_stopped)
            positionText.setText(R.string.position_not_tracking)
            return
        }

        // 3. Tracking requested, but no update has ever arrived: the service
        //    is still starting, or failed to. Distinguished by how long it
        //    has been -- a healthy service pushes every ~75ms.
        if (update == null) {
            statusText.setText(R.string.status_starting)
            positionText.setText(
                if (bound) R.string.position_waiting_for_first_update
                else R.string.position_connecting_to_service
            )
            return
        }

        // 4. Updates arrived but have gone stale: the service died or was
        //    stopped from elsewhere. Previously this just froze the last
        //    reading on screen indefinitely.
        val ageMs = SystemClock.elapsedRealtime() - latestUpdateAtElapsedRealtime
        if (ageMs > STALE_UPDATE_THRESHOLD_MS) {
            statusText.setText(R.string.status_stalled)
            positionText.text = getString(R.string.position_updates_stopped, ageMs / 1000.0)
            return
        }

        // 5. Running normally.
        statusText.setText(R.string.status_tracking)
        positionText.text = if (update.valid) {
            getString(
                R.string.position_format,
                update.eastMeters,
                update.northMeters,
                update.upMeters,
                update.horizontalSpeedMps,
                update.positionUncertaintyMeters,
                getString(if (update.baroActive) R.string.altitude_source_baro else R.string.altitude_source_gps),
            ) + "\n" + gnssStatusLine(this, update) + "\n" + strideCalibrationLine() +
                "\n" + diagnosticsLine()
        } else {
            // Before the first fix there is nothing to report but the
            // acquisition status -- which is the whole point of showing it,
            // since a cold start can otherwise sit here for minutes looking
            // indistinguishable from a hang.
            getString(R.string.waiting_for_gps_fix) + "\n" + gnssStatusLine(this, update)
        }
    }

    /**
     * Shows the stationary-detection and PDR-suppression chains directly,
     * because both are unattributable from the outside. "It says I'm moving
     * while standing still" could be stationarity never detected, or detected
     * with ZUPT still failing to hold velocity -- `var` against `thr`
     * answers the first, `zupt` (seconds since it last fired) the second.
     * "PDR active while stride is still learning" (the combination that
     * actively hurts accuracy) could mean GPS genuinely isn't accurate enough
     * to count as "good" (`gpsAcc` against the 40 m suppression threshold),
     * or that no good fix has landed recently (`goodFix`), or -- if neither
     * explains it -- a bug in the suppression condition itself.
     */
    private fun diagnosticsLine(): String {
        val d = NativeEngine.nativeGetDiagnostics()
        if (d.size < 13) return ""
        val stationary = if (d[2] != 0.0) "STILL" else "moving"
        val zupt = if (d[3] < 0) "never" else String.format("%.1fs", d[3])
        val step = if (d[4] < 0) "never" else String.format("%.1fs", d[4])
        val gpsSpeed = if (d[5] < 0) "n/a" else String.format("%.2f", d[5])
        val pdr = if (d[6] != 0.0) "suppressed" else "active"
        val gpsAcc = if (d[8] < 0) "n/a" else String.format("%.0fm", d[8])
        val goodFix = if (d[9] < 0) "never" else String.format("%.1fs", d[9])
        // Shown as "steps N (plat M)" -- or "(plat absent)" when the device
        // has no TYPE_STEP_DETECTOR at all. The comparison is here rather
        // than buried in a log because a silent platform sensor cost several
        // field sessions to distinguish from a missing one, and PDR being
        // offline invalidates every conclusion a session would otherwise
        // support. N is what drives PDR; M is recorded only for contrast.
        val platform = if (d[11] == 0.0) "plat absent" else "plat %.0f".format(d[12])
        return ("var %.3f/%.2f %s  zupt %s  step %s  steps %.0f (%s)  gpsSpd %s  " +
            "pdr %s  gpsAcc %s  goodFix %s  imu %.0fHz").format(
            d[0], d[1], stationary, zupt, step, d[10], platform, gpsSpeed, pdr, gpsAcc, goodFix,
            if (d[7] > 0) 1.0 / d[7] else 0.0,
        )
    }

    /**
     * Reports whether PDR's stride has been fitted to this user yet. Worth
     * showing prominently because it's the dominant GPS-free error term:
     * walking into a GPS gap uncalibrated costs roughly 100 m over four
     * minutes, versus a couple of metres calibrated. Reads through JNI rather
     * than from [PositionUpdate] so it stays out of the cross-process API,
     * which external consumers have no use for.
     */
    private fun strideCalibrationLine(): String {
        val calibration = NativeEngine.nativeGetStepLengthCalibration()
        if (calibration.size < 3) return ""
        return when {
            calibration[1] != 0.0 -> getString(R.string.stride_calibrated_format, calibration[0])
            // Distinct from "still learning": more walking will not fix this
            // one. The fit wants a scale outside every plausible human
            // stride, which means the evidence behind it was not walking --
            // most often a stretch of driving folded into the fit. The
            // clamped value is not applied either, so this deliberately
            // quotes no number.
            calibration[2] != 0.0 -> getString(R.string.stride_pinned)
            else -> getString(R.string.stride_uncalibrated)
        }
    }

    private fun openBatteryOptimizationSettings() {
        val powerManager = getSystemService(Context.POWER_SERVICE) as PowerManager
        if (powerManager.isIgnoringBatteryOptimizations(packageName)) {
            Toast.makeText(this, R.string.battery_optimization_already_disabled, Toast.LENGTH_SHORT).show()
            return
        }
        val intent = Intent(Settings.ACTION_REQUEST_IGNORE_BATTERY_OPTIMIZATIONS).apply {
            data = Uri.parse("package:$packageName")
        }
        startActivity(intent)
    }

    /**
     * Asks the OS to avoid throttling the app's render/graphics-adjacent
     * threads for thermal reasons during sustained work. This does not
     * cover the native sensor thread directly (that's realtime_thread.cpp's
     * job) -- it's a complementary, coarser-grained request at the process
     * level, and is honored only on devices that advertise the feature.
     */
    private fun applySustainedPerformanceMode() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.N) return
        val powerManager = getSystemService(Context.POWER_SERVICE) as PowerManager
        if (!powerManager.isSustainedPerformanceModeSupported) return
        window.setSustainedPerformanceMode(true)
    }

    companion object {
        /** Fast enough to feel live, far slower than the service's ~13 Hz push. */
        private const val UI_REFRESH_INTERVAL_MS = 500L

        // Several multiples of the service's 75 ms push interval, so ordinary
        // scheduling jitter never trips the "updates stopped" state.
        private const val STALE_UPDATE_THRESHOLD_MS = 3000L
    }
}
