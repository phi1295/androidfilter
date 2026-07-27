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
            val started = NativeEngine.nativeStart(packageName)
            if (started) {
                locationBridge.start()
                running = true
                pushHandler.post(pushRunnable)
            } else {
                stopSelf()
            }
        }
        return START_STICKY
    }

    override fun onBind(intent: Intent?): IBinder = binder

    override fun onDestroy() {
        pushHandler.removeCallbacks(pushRunnable)
        listeners.kill()
        if (running) {
            locationBridge.stop()
            NativeEngine.nativeStop()
            running = false
        }
        super.onDestroy()
    }

    private fun currentPosition(): PositionUpdate =
        PositionUpdate.fromNative(NativeEngine.nativeGetState(), SystemClock.elapsedRealtimeNanos())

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
    }
}
