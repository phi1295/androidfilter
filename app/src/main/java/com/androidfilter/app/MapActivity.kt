package com.androidfilter.app

import android.content.ComponentName
import android.content.Context
import android.content.Intent
import android.content.ServiceConnection
import android.os.Bundle
import android.os.Handler
import android.os.IBinder
import android.os.Looper
import android.os.RemoteException
import android.widget.Button
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import org.osmdroid.config.Configuration
import org.osmdroid.tileprovider.tilesource.TileSourceFactory
import org.osmdroid.util.GeoPoint
import org.osmdroid.views.MapView
import org.osmdroid.views.overlay.Marker

/**
 * Testing/visualization screen: plots the dead-reckoning filter's live
 * output on a real OSMDroid map, so its output can be sanity-checked
 * against actual terrain/streets while walking around with the device
 * instead of only reading raw East/North/Up numbers.
 *
 * Consumes [DeadReckoningService] the same way [MainActivity] does -- by
 * binding over the [IDeadReckoningService] AIDL interface -- rather than
 * through any shortcut, since this screen exists specifically to exercise
 * that same external-facing API a real map/navigation app would use.
 */
class MapActivity : AppCompatActivity() {

    private lateinit var mapView: MapView
    private lateinit var coordinateText: TextView
    private lateinit var marker: Marker

    private var service: IDeadReckoningService? = null
    private var bound = false
    private var hasCenteredOnFirstFix = false
    private var lastKnownPoint: GeoPoint? = null

    private val uiHandler = Handler(Looper.getMainLooper())

    private val positionListener = object : IPositionUpdateListener.Stub() {
        override fun onPositionUpdate(update: PositionUpdate) {
            uiHandler.post { renderUpdate(update) }
        }
    }

    private val connection = object : ServiceConnection {
        override fun onServiceConnected(name: ComponentName?, binder: IBinder?) {
            val svc = IDeadReckoningService.Stub.asInterface(binder)
            service = svc
            bound = true
            try {
                svc.registerListener(positionListener)
                renderUpdate(svc.lastPosition)
            } catch (_: RemoteException) {
                // Service died between bind and register; onServiceDisconnected will follow.
            }
        }

        override fun onServiceDisconnected(name: ComponentName?) {
            service = null
            bound = false
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        // Must run before any MapView is inflated/used: sets the tile cache
        // location (app cache dir, so no storage permission is needed) and
        // a distinct user agent, which OpenStreetMap's tile servers require
        // to avoid being treated as anonymous/abusive traffic.
        Configuration.getInstance().load(
            applicationContext,
            applicationContext.getSharedPreferences("osmdroid", Context.MODE_PRIVATE),
        )
        Configuration.getInstance().userAgentValue = packageName
        Configuration.getInstance().osmdroidBasePath = applicationContext.cacheDir
        Configuration.getInstance().osmdroidTileCache = applicationContext.cacheDir

        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_map)

        coordinateText = findViewById(R.id.mapCoordinateText)
        mapView = findViewById(R.id.mapView)
        mapView.setTileSource(TileSourceFactory.MAPNIK)
        mapView.setMultiTouchControls(true)
        mapView.controller.setZoom(19.0)

        marker = Marker(mapView).apply {
            setAnchor(Marker.ANCHOR_CENTER, Marker.ANCHOR_BOTTOM)
            title = getString(R.string.map_activity_title)
        }
        mapView.overlays.add(marker)

        findViewById<Button>(R.id.mapRecenterButton).setOnClickListener {
            lastKnownPoint?.let { mapView.controller.animateTo(it) }
        }

        val intent = Intent(this, DeadReckoningService::class.java)
        bindService(intent, connection, Context.BIND_AUTO_CREATE)
    }

    override fun onResume() {
        super.onResume()
        mapView.onResume()
    }

    override fun onPause() {
        mapView.onPause()
        super.onPause()
    }

    override fun onDestroy() {
        if (bound) {
            try {
                service?.unregisterListener(positionListener)
            } catch (_: RemoteException) {
                // Service already gone; nothing to unregister.
            }
            unbindService(connection)
            bound = false
            service = null
        }
        super.onDestroy()
    }

    private fun renderUpdate(update: PositionUpdate) {
        if (!update.valid || !update.originValid) {
            // Same acquisition status as the main screen: while waiting for a
            // cold start there's nothing to plot, so this is the only signal
            // that anything is happening at all.
            coordinateText.text =
                getString(R.string.map_waiting_for_fix) + "\n" + gnssStatusLine(this, update)
            return
        }

        val point = GeoPoint(update.currentLatitudeDeg, update.currentLongitudeDeg)
        lastKnownPoint = point
        marker.position = point
        mapView.invalidate()

        if (!hasCenteredOnFirstFix) {
            mapView.controller.setCenter(point)
            hasCenteredOnFirstFix = true
        }

        coordinateText.text = getString(
            R.string.map_coordinate_format,
            update.currentLatitudeDeg,
            update.currentLongitudeDeg,
            update.positionUncertaintyMeters,
        ) + "\n" + gnssStatusLine(this, update)
    }
}
