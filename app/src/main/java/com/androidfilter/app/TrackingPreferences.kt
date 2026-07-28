package com.androidfilter.app

import android.content.Context

/**
 * Persists whether the user wants tracking running -- the "on/off switch"
 * that survives reboots and process death, independent of whether
 * [DeadReckoningService] happens to be running right now. [BootReceiver]
 * reads this to decide whether to auto-start after a reboot; [MainActivity]
 * writes it whenever the user taps Start/Stop, and also reads it on launch
 * to auto-start immediately rather than waiting for a Start tap.
 *
 * Defaults to *on* (see [isEnabled]) so a fresh install starts tracking the
 * first time the app is opened (once the permission prompt that triggers is
 * granted) without any button press -- Start/Stop become a way to pause and
 * resume that default-on state, not a gate the user has to open every time.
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
