package com.androidfilter.app

import android.content.Context

/**
 * Persists which data streams [LoggingActivity] should record, so a stream
 * selection survives leaving the screen, stopping the app, and rebooting --
 * a field test usually means picking the streams once and then running the
 * same configuration repeatedly.
 *
 * Deliberately stores only the selection, not whether logging is currently
 * running: an in-progress recording is runtime state tied to a specific
 * session directory, and silently resuming one after a restart would append
 * to a session whose earlier context is gone.
 */
object LoggingPreferences {
    private const val PREFS_NAME = "logging_preferences"
    private const val KEY_STREAM_MASK = "stream_mask"

    /**
     * The low-rate streams that explain filter *behaviour* -- fixes, steps,
     * and fused output -- without the volume of the raw IMU streams. A
     * reasonable starting point for a long walk; add the IMU streams when
     * the question needs raw sensor data.
     */
    val DEFAULT_MASK: Int =
        NativeEngine.LogStream.GPS_FIX.bit or
            NativeEngine.LogStream.STEP_DETECTOR.bit or
            NativeEngine.LogStream.FILTER_STATE.bit

    fun streamMask(context: Context): Int =
        context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
            .getInt(KEY_STREAM_MASK, DEFAULT_MASK)

    fun setStreamMask(context: Context, mask: Int) {
        context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
            .edit()
            .putInt(KEY_STREAM_MASK, mask)
            .apply()
    }
}
