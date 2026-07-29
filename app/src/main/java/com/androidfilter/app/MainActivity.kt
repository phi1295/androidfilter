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

    private val uiHandler = Handler(Looper.getMainLooper())

    private val positionListener = object : IPositionUpdateListener.Stub() {
        override fun onPositionUpdate(update: PositionUpdate) {
            // AIDL callbacks land on a Binder thread, not the main thread.
            uiHandler.post { renderState(update) }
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
        }
    }

    private val permissionLauncher =
        registerForActivityResult(androidx.activity.result.contract.ActivityResultContracts.RequestMultiplePermissions()) { grants ->
            if (grants[Manifest.permission.ACCESS_FINE_LOCATION] == true) {
                startTracking()
            } else {
                Toast.makeText(this, R.string.location_permission_required, Toast.LENGTH_LONG).show()
            }
        }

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

        // Reflects the persisted on/off intent (see TrackingPreferences) --
        // covers both "BootReceiver already started it, just bind and show
        // it as running" and "somehow it's not actually running, start it"
        // with the same idempotent path requestPermissionsAndStart already
        // uses for the Start button.
        if (TrackingPreferences.isEnabled(this)) {
            requestPermissionsAndStart()
        }
    }

    override fun onDestroy() {
        unbindIfNeeded()
        super.onDestroy()
    }

    private fun requestPermissionsAndStart() {
        val required = mutableListOf(Manifest.permission.ACCESS_FINE_LOCATION)
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            required += Manifest.permission.POST_NOTIFICATIONS
        }
        val missing = required.filter {
            ContextCompat.checkSelfPermission(this, it) != PackageManager.PERMISSION_GRANTED
        }
        if (missing.isEmpty()) {
            startTracking()
        } else {
            permissionLauncher.launch(missing.toTypedArray())
        }
    }

    private fun startTracking() {
        val intent = Intent(this, DeadReckoningService::class.java)
        ContextCompat.startForegroundService(this, intent)
        bindService(intent, connection, Context.BIND_AUTO_CREATE)
        statusText.setText(R.string.status_tracking)
        TrackingPreferences.setEnabled(this, true)
    }

    private fun stopTracking() {
        unbindIfNeeded()
        stopService(Intent(this, DeadReckoningService::class.java))
        statusText.setText(R.string.status_stopped)
        positionText.text = ""
        TrackingPreferences.setEnabled(this, false)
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

    private fun renderState(update: PositionUpdate) {
        positionText.text = if (update.valid) {
            getString(
                R.string.position_format,
                update.eastMeters,
                update.northMeters,
                update.upMeters,
                update.horizontalSpeedMps,
                update.positionUncertaintyMeters,
                getString(if (update.baroActive) R.string.altitude_source_baro else R.string.altitude_source_gps),
            ) + "\n" + gnssStatusLine(this, update)
        } else {
            // Before the first fix there is nothing to report but the
            // acquisition status -- which is the whole point of showing it,
            // since a cold start can otherwise sit here for minutes looking
            // indistinguishable from a hang.
            getString(R.string.waiting_for_gps_fix) + "\n" + gnssStatusLine(this, update)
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
}
