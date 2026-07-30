package com.androidfilter.app

import android.content.Context

/**
 * Persists the GPS-fitted stride scale across sessions.
 *
 * Fitting it requires a stretch of GPS-confirmed walking, so a scale that
 * only lives in memory is re-derived from scratch on every service restart --
 * meaning every session re-pays the uncalibrated penalty. That penalty is the
 * dominant GPS-free error term: measured against this filter over a
 * four-minute GPS gap, a correctly calibrated stride ends about 2 m out while
 * a 30%-off stride ends about 100 m out. Carrying the fitted value forward is
 * worth more than any tuning constant in the engine.
 *
 * [calibrated] is stored alongside the scale because the two answer different
 * questions: the scale is what to use, while `calibrated` is whether it was
 * genuinely fitted or is still the population-average default -- which also
 * decides how much uncertainty PDR is entitled to claim.
 */
object StrideCalibration {
    private const val PREFS_NAME = "stride_calibration"
    private const val KEY_SCALE = "step_length_scale"
    private const val KEY_CALIBRATED = "calibrated"

    /**
     * Must match kMinScale/kMaxScale in stride_calibrator.h. Clamping here to
     * a narrower range than the native side silently truncates a legitimate
     * fit on the way to disk and again on the way back -- which is what a
     * stale 2.0 did once the native ceiling moved to 3.0.
     */
    private const val MIN_SCALE = 0.5
    private const val MAX_SCALE = 3.0

    fun scale(context: Context): Double =
        prefs(context).getFloat(KEY_SCALE, 1.0f).toDouble().coerceIn(MIN_SCALE, MAX_SCALE)

    fun isCalibrated(context: Context): Boolean =
        prefs(context).getBoolean(KEY_CALIBRATED, false)

    /**
     * Stores a scale only once it is genuinely calibrated. Persisting an
     * uncalibrated value would just write back the default it started from,
     * and worse, a partially-converged scale from a session that never
     * completed enough windows would masquerade as a fitted one next time.
     */
    fun save(context: Context, scale: Double, calibrated: Boolean) {
        if (!calibrated) return
        prefs(context).edit()
            .putFloat(KEY_SCALE, scale.coerceIn(MIN_SCALE, MAX_SCALE).toFloat())
            .putBoolean(KEY_CALIBRATED, true)
            .apply()
    }

    /** Forgets the fitted stride, so the next session re-derives it. */
    fun clear(context: Context) {
        prefs(context).edit().clear().apply()
    }

    private fun prefs(context: Context) =
        context.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
}
