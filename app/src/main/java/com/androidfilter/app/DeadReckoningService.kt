package com.androidfilter.app

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.Service
import android.content.Intent
import android.content.pm.ServiceInfo
import android.os.Build
import android.os.Handler
import android.os.IBinder
import android.os.Looper
import android.os.RemoteCallbackList
import android.os.RemoteException
import android.os.SystemClock
import androidx.core.app.NotificationCompat

/**
 * Foreground service that owns the native filter's lifecycle and exposes
 * its output to any bound client -- this app's own MainActivity and any
 * third-party app alike -- via the [IDeadReckoningService] AIDL interface.
 *
 * Running as a foreground service is the primary defense against Android
 * throttling the filter: it keeps the process in the FOREGROUND importance
 * class, which is what the ActivityManager and Doze/App Standby otherwise
 * use to decide when to suspend a background app's CPU/network access.
 * Without it, the native thread's elevated scheduling priority (see
 * realtime_thread.cpp) would be moot, since the whole process could be
 * frozen or killed regardless of what priority its threads asked for.
 *
 * Only one process on the device needs to run this service; every other
 * consumer just binds to it instead of running its own copy of the fusion
 * engine.
 */
class DeadReckoningService : Service() {

    private val listeners = RemoteCallbackList<IPositionUpdateListener>()
    private lateinit var locationBridge: LocationBridge
    private var running = false

    private val pushHandler = Handler(Looper.getMainLooper())
    private val pushRunnable = object : Runnable {
        override fun run() {
            broadcastCurrentPosition()
            pushHandler.postDelayed(this, PUSH_INTERVAL_MS)
        }
    }

    private val strideSaveRunnable = object : Runnable {
        override fun run() {
            persistStrideCalibration()
            pushHandler.postDelayed(this, STRIDE_SAVE_INTERVAL_MS)
        }
    }

    private val binder = object : IDeadReckoningService.Stub() {
        override fun registerListener(listener: IPositionUpdateListener) {
            listeners.register(listener)
        }

        override fun unregisterListener(listener: IPositionUpdateListener) {
            listeners.unregister(listener)
        }

        override fun getLastPosition(): PositionUpdate = currentPosition()
    }

    override fun onCreate() {
        super.onCreate()
        locationBridge = LocationBridge(this)
        createNotificationChannel()
    }

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        startForegroundInternal()
        if (!running) {
            val attitudeSource = resolveAttitudeSource(intent)
            val started = NativeEngine.nativeStart(packageName, attitudeSource.nativeValue)
            if (started) {
                // Carry forward the stride fitted in an earlier session
                // before any stepping happens, so PDR is trustworthy from
                // the first stride rather than after the next 50 m of
                // GPS-confirmed walking (see StrideCalibration).
                NativeEngine.nativeSeedStepLengthCalibration(
                    StrideCalibration.scale(this),
                    StrideCalibration.isCalibrated(this),
                )
                locationBridge.start()
                running = true
                pushHandler.post(pushRunnable)
                pushHandler.postDelayed(strideSaveRunnable, STRIDE_SAVE_INTERVAL_MS)
            } else {
                stopSelf()
            }
        }
        return START_STICKY
    }

    override fun onBind(intent: Intent?): IBinder = binder

    override fun onDestroy() {
        pushHandler.removeCallbacks(pushRunnable)
        pushHandler.removeCallbacks(strideSaveRunnable)
        listeners.kill()
        if (running) {
            // Save before nativeStop tears the engine down, or a stride
            // fitted during this session is lost.
            persistStrideCalibration()
            locationBridge.stop()
            NativeEngine.nativeStop()
            running = false
        }
        super.onDestroy()
    }

    /**
     * Copies the engine's current stride calibration into persistent storage.
     * Also called periodically rather than only at shutdown, since a
     * foreground service is routinely killed outright (memory pressure, force
     * stop, battery) without onDestroy ever running -- and losing a stride
     * that took 50 m of GPS walking to fit is exactly what persistence is
     * meant to prevent.
     */
    private fun persistStrideCalibration() {
        val calibration = NativeEngine.nativeGetStepLengthCalibration()
        if (calibration.size < 2) return
        StrideCalibration.save(this, calibration[0], calibration[1] != 0.0)
    }

    /**
     * Picks the attitude source for this session: an explicit
     * [EXTRA_ATTITUDE_SOURCE] intent extra if the caller supplied one,
     * otherwise [DEFAULT_ATTITUDE_SOURCE] -- flip that constant to change
     * the app's default without touching any caller. Only takes effect on
     * the first onStartCommand while stopped; a running session keeps
     * whatever source it started with.
     */
    private fun resolveAttitudeSource(intent: Intent?): NativeEngine.AttitudeSource {
        val requested = intent?.getIntExtra(EXTRA_ATTITUDE_SOURCE, DEFAULT_ATTITUDE_SOURCE.nativeValue)
            ?: DEFAULT_ATTITUDE_SOURCE.nativeValue
        return NativeEngine.AttitudeSource.values().firstOrNull { it.nativeValue == requested }
            ?: DEFAULT_ATTITUDE_SOURCE
    }

    /**
     * Combines the native filter state with [LocationBridge]'s GNSS
     * acquisition status -- the two live on opposite sides of the JNI
     * boundary (the filter has no idea how many satellites are visible;
     * Android's location stack has no idea what the filter is doing), and
     * consumers want them as one snapshot.
     */
    private fun currentPosition(): PositionUpdate {
        val nowNanos = SystemClock.elapsedRealtimeNanos()
        val lastFixNanos = locationBridge.lastFixElapsedRealtimeNanos
        val secondsSinceLastFix =
            if (lastFixNanos == 0L) -1.0 else (nowNanos - lastFixNanos) / 1_000_000_000.0
        return PositionUpdate.fromNative(
            NativeEngine.nativeGetState(),
            nowNanos,
            satellitesVisible = locationBridge.satellitesVisible,
            satellitesUsedInFix = locationBridge.satellitesUsedInFix,
            fixCount = locationBridge.fixCount,
            secondsSinceLastFix = secondsSinceLastFix,
            timeToFirstFixSeconds = locationBridge.timeToFirstFixSeconds,
            gpsProviderEnabled = locationBridge.gpsProviderEnabled,
        )
    }

    private fun broadcastCurrentPosition() {
        val update = currentPosition()
        val count = listeners.beginBroadcast()
        for (i in 0 until count) {
            try {
                listeners.getBroadcastItem(i).onPositionUpdate(update)
            } catch (_: RemoteException) {
                // Dead client; RemoteCallbackList prunes it once finishBroadcast() runs.
            }
        }
        listeners.finishBroadcast()
    }

    private fun startForegroundInternal() {
        val notification = buildNotification()
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            startForeground(NOTIFICATION_ID, notification, ServiceInfo.FOREGROUND_SERVICE_TYPE_LOCATION)
        } else {
            startForeground(NOTIFICATION_ID, notification)
        }
    }

    private fun buildNotification(): Notification =
        NotificationCompat.Builder(this, CHANNEL_ID)
            .setContentTitle(getString(R.string.notification_title))
            .setContentText(getString(R.string.notification_text))
            .setSmallIcon(R.drawable.ic_notification)
            .setOngoing(true)
            .setPriority(NotificationCompat.PRIORITY_LOW)
            .build()

    private fun createNotificationChannel() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.O) return
        val manager = getSystemService(NotificationManager::class.java)
        val channel = NotificationChannel(
            CHANNEL_ID,
            getString(R.string.notification_channel_name),
            NotificationManager.IMPORTANCE_LOW,
        )
        manager.createNotificationChannel(channel)
    }

    companion object {
        private const val CHANNEL_ID = "dead_reckoning"
        private const val NOTIFICATION_ID = 1

        // ~13 Hz: comfortably smooth for a walking/running pace display and
        // cheap over binder IPC, well above the ~1 Hz rate GPS actually
        // corrects the filter at.
        private const val PUSH_INTERVAL_MS = 75L

        // Stride calibration changes at most once per qualifying ~50 m
        // window, so saving every 30 s is far more often than it can change
        // while still bounding what a sudden process kill can lose.
        private const val STRIDE_SAVE_INTERVAL_MS = 30_000L

        /** Optional int extra (an [NativeEngine.AttitudeSource.nativeValue]) on the start Intent. */
        const val EXTRA_ATTITUDE_SOURCE = "com.androidfilter.app.extra.ATTITUDE_SOURCE"

        // The app's default when no EXTRA_ATTITUDE_SOURCE is supplied.
        // PLATFORM_ROTATION_VECTOR's calibration persists across the phone's
        // whole usage history rather than needing this session's motion to
        // converge, which matters for a device held steady -- see the
        // attitude-source section in README.md. Flip to COMPLEMENTARY_FILTER
        // to test the hand-rolled filter instead.
        private val DEFAULT_ATTITUDE_SOURCE = NativeEngine.AttitudeSource.PLATFORM_ROTATION_VECTOR
    }
}
