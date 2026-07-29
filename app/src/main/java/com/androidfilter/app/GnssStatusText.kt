package com.androidfilter.app

import android.content.Context

/**
 * Formats [PositionUpdate]'s GNSS acquisition fields into one human-readable
 * line, shared by every screen that needs to show it.
 *
 * The cold-start wait before a first fix is the case this exists for: no
 * location callback arrives at all until GPS locks, so without satellite
 * counts a receiver patiently working through a cold almanac looks exactly
 * like one that is broken or disabled. "Used in fix" is the number worth
 * watching -- roughly four are needed before a fix is possible, so seeing it
 * climb means the wait is progressing.
 */
fun gnssStatusLine(context: Context, update: PositionUpdate): String {
    // Checked first: with Location switched off there are no satellites to
    // report and no fix coming, so any count would just read as a stall.
    if (!update.gpsProviderEnabled) return context.getString(R.string.gnss_provider_disabled)

    val satellites = context.getString(
        R.string.gnss_satellites_format,
        update.satellitesUsedInFix,
        update.satellitesVisible,
    )
    val timing = when {
        !update.hasEverHadFix -> context.getString(R.string.gnss_no_fix_yet)
        // Show time-to-first-fix while it's still the interesting number;
        // once fixes are flowing, "how stale is the current one" matters more.
        update.timeToFirstFixSeconds > 0.0 && update.fixCount <= 1 ->
            context.getString(R.string.gnss_first_fix_format, update.timeToFirstFixSeconds)
        else -> context.getString(
            R.string.gnss_last_fix_format,
            update.secondsSinceLastFix,
            update.fixCount,
        )
    }
    return "$satellites  $timing"
}
