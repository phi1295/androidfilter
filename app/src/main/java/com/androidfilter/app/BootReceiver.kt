package com.androidfilter.app

import android.Manifest
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.pm.PackageManager
import androidx.core.content.ContextCompat

/**
 * Makes [DeadReckoningService] behave like a persistent system service
 * rather than something tied to an activity being on screen: if the user
 * last left tracking on (see [TrackingPreferences]), this restarts it after
 * a reboot or an app update, with no need to ever open [MainActivity].
 *
 * Starting a foreground service from a manifest-registered broadcast
 * receiver is otherwise restricted on Android 8+, but BOOT_COMPLETED and
 * MY_PACKAGE_REPLACED are both explicit exemptions to that restriction.
 *
 * Silently does nothing if location permission isn't currently granted --
 * [LocationBridge.start] assumes the caller already checked that, and a
 * permission the user has revoked since should not be re-requested from a
 * background receiver with no UI to prompt from. The user has to open the
 * app and tap Start again in that case, same as a first install.
 */
class BootReceiver : BroadcastReceiver() {
    override fun onReceive(context: Context, intent: Intent) {
        if (intent.action != Intent.ACTION_BOOT_COMPLETED &&
            intent.action != Intent.ACTION_MY_PACKAGE_REPLACED
        ) {
            return
        }
        if (!TrackingPreferences.isEnabled(context)) return
        if (ContextCompat.checkSelfPermission(context, Manifest.permission.ACCESS_FINE_LOCATION) !=
            PackageManager.PERMISSION_GRANTED
        ) {
            return
        }

        ContextCompat.startForegroundService(context, Intent(context, DeadReckoningService::class.java))
    }
}
