package com.androidfilter.app

import android.content.Context

/**
 * Persists whether tracking should come back on its own after a reboot.
 * [BootReceiver] is the only reader: [MainActivity] writes this whenever the
 * user taps Start/Stop, so an explicit Stop survives a restart of the device.
 *
 * Deliberately *not* consulted by [MainActivity] on launch. Tracking is
 * meant to be always-on, so opening the app starts it unconditionally;
 * gating that on this flag meant one Stop press persisted across every
 * future launch, leaving the app parked on "Not tracking" until the user
 * pressed Start again. Startup and reboot are different questions, and this
 * flag only answers the second.
 *
 * Defaults to *on* (see [isEnabled]) so a device that reboots before the app
 * has ever been opened still comes up tracking.
 *
 * Deliberately not tied to whether the service is currently alive: that's
 * runtime state that resets on every process death, while this is the
 * user's actual intent, which should not.
 */
object TrackingPreferences {
    private const val PREFS_NAME = "tracking_preferences"
    private const val KEY_ENABLED = "tracking_enabled"

    fun isEnabled(context: Context): Boolean =
        context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
            .getBoolean(KEY_ENABLED, true)

    fun setEnabled(context: Context, enabled: Boolean) {
        context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
            .edit()
            .putBoolean(KEY_ENABLED, enabled)
            .apply()
    }
}
